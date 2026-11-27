// SPDX-License-Identifier: BSD-3-Clause
//! TE (Measurement Specialties) MS5837-30BA pressure sensor over I2C.
//!
//! Written from the datasheet MS5837-30BA and PX4's `ms5837` driver
//! (BSD-3-Clause, read for facts only: commands, the version field, the
//! CRC's place). No code was taken (clean room; reading log in
//! `docs/temiz-oda-politikasi.md`). A water-pressure sensor (0 to 30 bar)
//! used on submarines; in air it reads like any barometer, with coarser
//! resolution.
//!
//! The chip has commands, not registers, the same as the MS5611: reset,
//! PROM read, start a conversion, read the ADC.
//!
//! - **Identity** is the PROM: its 4-bit CRC sits in the top nibble of
//!   word 0 and covers words 0..6 (the CRC nibble taken as zero, a zero
//!   word 7 appended), and word 0's bits 11..5 hold the version, 0x1A for
//!   the 30BA. A PROM that fails either check is refused. The 02BA (2 bar)
//!   has other formulas and is not this driver.
//! - **Reset**: needed once after power-on so the PROM is loaded, and the
//!   chip needs about 10 ms after it, which an I2C transaction cannot
//!   wait. As for the MS5611, `init` reads the PROM first and only sends
//!   the reset when it does not check out; `init` then fails and is called
//!   again later.
//! - **Conversions**: OSR 4096 (at most 9.04 ms) for pressure (D1) and
//!   temperature (D2). Every `read` takes the result of the conversion
//!   started by the previous call and starts the next: one temperature,
//!   then seven pressures. A result of 0 means the conversion had not
//!   finished: it is started again and nothing is returned.
//! - **Compensation**: the datasheet's integer formulas, first and second
//!   order (the second order differs below and above 20 °C). The divisions
//!   by powers of two are arithmetic shifts, which is what reproduces the
//!   datasheet's worked example (TEMP 1981, P 39998). Pressure comes out
//!   in 0.1 mbar, which is 10 Pa.
//!
//! Address 0x76 (fixed).

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps};

/// 7-bit address.
pub const ADDRESS: u8 = 0x76;
/// Reset command.
pub const RESET: u8 = 0x1E;
/// PROM read of word 0; word `i` is at `PROM_READ + 2 i`.
pub const PROM_READ: u8 = 0xA0;
/// Start a pressure (D1) conversion, OSR 4096.
pub const CONVERT_D1_4096: u8 = 0x48;
/// Start a temperature (D2) conversion, OSR 4096.
pub const CONVERT_D2_4096: u8 = 0x58;
/// Read the 24-bit result of the last conversion.
pub const ADC_READ: u8 = 0x00;
/// Version field of the 30BA (PROM word 0, bits 11..5).
pub const VERSION_30BA: u8 = 0x1A;
/// Longest conversion at OSR 4096, s.
pub const CONVERSION_MAX_S: f32 = 9.04e-3;
/// Pressure conversions per temperature conversion.
const PRESSURES_PER_TEMPERATURE: u8 = 7;

/// CRC-4 of the PROM as the datasheet defines it: x^4 + x + 1 over the 16
/// bytes of words 0..7, with word 0's top nibble and all of word 7 taken
/// as zero.
#[must_use]
pub fn prom_crc(prom: &[u16; 7]) -> u8 {
    // A 16-bit shift register: each byte enters at the bottom, the top bit
    // that leaves feeds the polynomial back (x^4 + x + 1 placed at bits
    // 15..12, the x^4 term being the bit shifted out).
    let mut reg: u16 = 0;
    let mut i = 0;
    while i < 16 {
        let word = match i / 2 {
            0 => prom[0] & 0x0FFF,
            w if w < 7 => prom[w],
            _ => 0,
        };
        let byte = if i % 2 == 0 { word >> 8 } else { word & 0xFF };
        reg ^= byte;
        let mut bit = 0;
        while bit < 8 {
            let out = reg & 0x8000 != 0;
            reg <<= 1;
            if out {
                reg ^= 0x3000;
            }
            bit += 1;
        }
        i += 1;
    }
    // The CRC is the top nibble; it fits a u8.
    u8::try_from(reg >> 12).unwrap_or(0)
}

/// The six calibration words `C1..C6` (PROM words 1..6).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Calibration {
    /// `C1..C6`, index 0 = `C1`.
    pub c: [u16; 6],
}

impl Calibration {
    /// `(pressure_pa, temp_c)` from raw D1 (pressure) and D2
    /// (temperature), with the datasheet's first- and second-order
    /// formulas.
    #[must_use]
    pub fn compensate(&self, d1: u32, d2: u32) -> (f32, f32) {
        let c = |i: usize| i64::from(self.c[i]);
        let dt = i64::from(d2) - (c(4) << 8);
        let temp = 2000 + ((dt * c(5)) >> 23);
        let off = (c(1) << 16) + ((c(3) * dt) >> 7);
        let sens = (c(0) << 15) + ((c(2) * dt) >> 8);
        let cold = temp < 2000;
        let d20 = (temp - 2000) * (temp - 2000);
        let (ti, mut offi, mut sensi) = if cold {
            ((3 * dt * dt) >> 33, (3 * d20) >> 1, (5 * d20) >> 3)
        } else {
            ((2 * dt * dt) >> 37, d20 >> 4, 0)
        };
        if temp < -1500 {
            let d15 = (temp + 1500) * (temp + 1500);
            offi += 7 * d15;
            sensi += 4 * d15;
        }
        let temp2 = temp - ti;
        let off2 = off - offi;
        let sens2 = sens - sensi;
        let p_dmbar = (((i64::from(d1) * sens2) >> 21) - off2) >> 13;
        #[allow(
            clippy::cast_precision_loss,
            reason = "pressure in 10 Pa and temperature in 0.01 C fit f32 exactly enough"
        )]
        (p_dmbar as f32 * 10.0, temp2 as f32 / 100.0)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Pending {
    Temperature,
    Pressure,
}

/// MS5837-30BA driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    cal: Option<Calibration>,
    pending: Pending,
    d2: Option<u32>,
    pressures: u8,
}

impl<B: I2c> Driver<B> {
    /// Creates the driver for the chip at `address`; does not touch the
    /// bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            cal: None,
            pending: Pending::Temperature,
            d2: None,
            pressures: 0,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    fn command(&mut self, cmd: u8) -> Result<(), DriverError> {
        self.bus
            .write(self.address, &[cmd])
            .map_err(DriverError::i2c)
    }

    fn start(&mut self, what: Pending) -> Result<(), DriverError> {
        self.command(match what {
            Pending::Temperature => CONVERT_D2_4096,
            Pending::Pressure => CONVERT_D1_4096,
        })?;
        self.pending = what;
        Ok(())
    }
}

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.cal = None;
        self.d2 = None;
        self.pressures = 0;
        let mut prom = [0u16; 7];
        for (i, word) in (0u8..).zip(prom.iter_mut()) {
            let mut b = [0u8; 2];
            self.bus
                .write_read(self.address, &[PROM_READ + 2 * i], &mut b)
                .map_err(DriverError::i2c)?;
            *word = u16::from_be_bytes(b);
        }
        let stored = u8::try_from(prom[0] >> 12).unwrap_or(0);
        let crc = prom_crc(&prom);
        let blank = prom.iter().all(|&w| w == 0) || prom.iter().all(|&w| w == 0xFFFF);
        if blank || crc != stored {
            // Not loaded (no reset since power-on) or not this chip.
            self.command(RESET)?;
            return Err(DriverError::WhoAmI {
                expected: stored,
                got: crc,
            });
        }
        let version = u8::try_from((prom[0] >> 5) & 0x7F).unwrap_or(0);
        if version != VERSION_30BA {
            return Err(DriverError::WhoAmI {
                expected: VERSION_30BA,
                got: version,
            });
        }
        let mut c = [0u16; 6];
        c.copy_from_slice(&prom[1..7]);
        self.start(Pending::Temperature)?;
        self.cal = Some(Calibration { c });
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        let Some(cal) = self.cal else {
            return Err(DriverError::NotInitialized);
        };
        let mut b = [0u8; 3];
        self.bus
            .write_read(self.address, &[ADC_READ], &mut b)
            .map_err(DriverError::i2c)?;
        let raw = (u32::from(b[0]) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
        if raw == 0 {
            self.start(self.pending)?;
            return Err(DriverError::DataNotReady);
        }
        if self.pending == Pending::Temperature {
            self.d2 = Some(raw);
            self.pressures = 0;
            self.start(Pending::Pressure)?;
            return Err(DriverError::DataNotReady);
        }
        self.pressures += 1;
        let next = if self.pressures >= PRESSURES_PER_TEMPERATURE {
            Pending::Temperature
        } else {
            Pending::Pressure
        };
        self.start(next)?;
        let Some(d2) = self.d2 else {
            return Err(DriverError::DataNotReady);
        };
        let (pressure_pa, temp_c) = cal.compensate(raw, d2);
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa,
            temp_c,
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: 1.0 / CONVERSION_MAX_S * 7.0 / 8.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    /// The datasheet's example coefficients C1..C6.
    const C: [u16; 6] = [34982, 36352, 20328, 22354, 26646, 26146];
    /// Datasheet example conversions.
    const D1: u32 = 4_958_179;
    const D2: u32 = 6_815_414;

    /// Word 0 with the 30BA version and the right CRC nibble.
    fn prom() -> [u16; 7] {
        let mut p = [
            u16::from(VERSION_30BA) << 5,
            C[0],
            C[1],
            C[2],
            C[3],
            C[4],
            C[5],
        ];
        p[0] |= u16::from(prom_crc(&p)) << 12;
        p
    }

    fn prom_trace(p: &[u16; 7]) -> String {
        let mut s = String::new();
        for (i, w) in p.iter().enumerate() {
            let [hi, lo] = w.to_be_bytes();
            s.push_str(&format!(
                "> R 0x{:02X} -> 0x{hi:02X} 0x{lo:02X}\n",
                0xA0 + 2 * i
            ));
        }
        s
    }

    /// Plain long division by x^4 + x + 1 of words 0..6 (CRC nibble
    /// cleared) followed by the 12 zero bits of word 7 that come before
    /// its CRC-sized tail: another way to the same CRC.
    fn crc_by_division(p: &[u16; 7]) -> u8 {
        let mut m: u128 = 0;
        for (i, &w) in p.iter().enumerate() {
            m = (m << 16) | u128::from(if i == 0 { w & 0x0FFF } else { w });
        }
        m <<= 12;
        for bit in (4..124).rev() {
            if m >> bit & 1 != 0 {
                m ^= 0x13 << (bit - 4);
            }
        }
        u8::try_from(m & 0xF).unwrap()
    }

    #[test]
    fn the_prom_crc_matches_a_plain_polynomial_division() {
        let mut p = prom();
        assert_eq!(prom_crc(&p), crc_by_division(&p));
        for k in 0..50u16 {
            p[usize::from(k % 7)] = p[usize::from(k % 7)].wrapping_mul(31).wrapping_add(k);
            assert_eq!(prom_crc(&p), crc_by_division(&p), "{p:?}");
        }
    }

    #[test]
    fn the_datasheet_example_compensates_to_its_numbers() {
        // Datasheet: TEMP 1981 (19.81 °C), P 39998 (3999.8 mbar).
        let (p, t) = Calibration { c: C }.compensate(D1, D2);
        assert!((t - 19.81).abs() < 1e-4, "{t}");
        assert!((p - 399_980.0).abs() < 1e-3, "{p}");
    }

    #[test]
    fn cold_readings_get_the_second_order_correction() {
        // dT of -400 000 puts TEMP near 7.5 °C: the cold terms apply.
        let cal = Calibration { c: C };
        let d2 = (u32::from(C[4]) << 8) - 400_000;
        let (_, t) = cal.compensate(D1, d2);
        assert!(t < 20.0);
        let dt = -400_000i64;
        let first = 2000 + ((dt * i64::from(C[5])) >> 23);
        let ti = (3 * dt * dt) >> 33;
        #[allow(clippy::cast_precision_loss)]
        let expected = (first - ti) as f32 / 100.0;
        assert!((t - expected).abs() < 1e-4, "{t} {expected}");
    }

    #[test]
    fn temperature_then_pressure_gives_the_datasheet_sample() {
        let trace = format!(
            "{}> W 0x58\n> R 0x00 -> 0x67 0xFE 0xB6\n> W 0x48\n> R 0x00 -> 0x4B 0xA7 0xE3\n> W 0x48\n",
            prom_trace(&prom())
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(5));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        let s = d.read(Timestamp::from_micros(20_000)).unwrap();
        assert!((s.pressure_pa - 399_980.0).abs() < 1e-3);
        assert!((s.temp_c - 19.81).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(5), Timestamp::from_micros(20_000)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_prom_with_a_wrong_crc_is_refused_and_the_chip_is_reset() {
        let mut p = prom();
        p[3] ^= 1;
        let trace = format!("{}> W 0x1E\n", prom_trace(&p));
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        assert!(matches!(d.init(), Err(DriverError::WhoAmI { .. })));
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn another_version_is_not_a_30ba() {
        // A valid PROM of version 0x15 (an 02BA): refused, no reset.
        let mut p = prom();
        p[0] = 0x15 << 5;
        p[0] |= u16::from(prom_crc(&p)) << 12;
        let trace = prom_trace(&p);
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: VERSION_30BA,
                got: 0x15
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_unfinished_conversion_is_started_again_not_used() {
        let trace = format!(
            "{}> W 0x58\n> R 0x00 -> 0x00 0x00 0x00\n> W 0x58\n",
            prom_trace(&prom())
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
