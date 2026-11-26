// SPDX-License-Identifier: BSD-3-Clause
//! TE (Measurement Specialties) MS5611-01BA barometer over I2C.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the datasheet MS5611-01BA03 (06/2017); no vendor or
//! third-party driver code was used (clean room). The chip has commands,
//! not registers: reset, PROM read, start a conversion, read the ADC.
//!
//! - **Identity** is the PROM's 4-bit CRC (the chip has no id register):
//!   a PROM that is blank or whose CRC does not match is refused. The
//!   CRC is CRC-4 with x^4 + x + 1, MSB first, over the first 15 PROM
//!   bytes (word 7's low byte holds the CRC nibble and is left out). The
//!   datasheet points at application note AN520 for it, which could not
//!   be fetched; the bit layout was checked against Betaflight and
//!   ArduPilot (reading log) and the formulation here is our own.
//! - **Reset**: the datasheet asks for one reset after power-on so the
//!   PROM is loaded, and the chip needs 2.8 ms after it, which an I2C
//!   transaction cannot wait. So `init` reads the PROM first; only when
//!   it does not check out is the reset sent, and `init` fails. The
//!   firmware's barometer task calls `init` again 100 ms later.
//! - **Conversions**: OSR 4096 for pressure (D1) and temperature (D2),
//!   at most 9.04 ms each. Every `read` takes the result of the
//!   conversion started by the previous call and starts the next: one
//!   temperature, then seven pressures. A read of 0 means the conversion
//!   had not finished; it is started again and nothing is returned.
//! - **Compensation**: the datasheet's integer formulas, first and second
//!   order (below 20 °C and below -15 °C). Pressure comes out in 0.01
//!   mbar, which is Pa.
//!
//! Address 0x77 with CSB low, 0x76 with CSB high (`111011C`, C = not CSB).

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps};

/// 7-bit addresses: CSB low, CSB high.
pub const ADDRESSES: [u8; 2] = [0x77, 0x76];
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
/// Longest conversion at OSR 4096, s.
pub const CONVERSION_MAX_S: f32 = 9.04e-3;
/// Pressure conversions per temperature conversion.
const PRESSURES_PER_TEMPERATURE: u8 = 7;

/// The six calibration words `C1..C6` (PROM words 1..6).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Calibration {
    /// `C1..C6`, index 0 = `C1`.
    pub c: [u16; 6],
}

/// CRC-4 (x^4 + x + 1, MSB first, initial 0) over PROM bytes 0..15.
#[must_use]
pub fn prom_crc(prom: &[u16; 8]) -> u8 {
    let mut r: u8 = 0;
    let mut i = 0;
    while i < 15 {
        let w = prom[i / 2];
        let byte = if i % 2 == 0 { w >> 8 } else { w & 0xFF };
        let mut bit = 8;
        while bit > 0 {
            bit -= 1;
            let feedback = ((r >> 3) & 1) ^ u8::from((byte >> bit) & 1 != 0);
            r = (r << 1) & 0x0F;
            if feedback != 0 {
                r ^= 0x03;
            }
        }
        i += 1;
    }
    r
}

impl Calibration {
    /// `(pressure_pa, temp_c)` from raw D1 (pressure) and D2
    /// (temperature), with the datasheet's first- and second-order
    /// formulas.
    #[must_use]
    pub fn compensate(&self, d1: u32, d2: u32) -> (f32, f32) {
        let c = |i: usize| i64::from(self.c[i]);
        let dt = i64::from(d2) - c(4) * (1 << 8);
        let mut temp = 2000 + dt * c(5) / (1 << 23);
        let mut off = c(1) * (1 << 16) + c(3) * dt / (1 << 7);
        let mut sens = c(0) * (1 << 15) + c(2) * dt / (1 << 8);
        if temp < 2000 {
            let low = (temp - 2000) * (temp - 2000);
            let t2 = dt * dt / (1 << 31);
            let mut off2 = 5 * low / 2;
            let mut sens2 = 5 * low / 4;
            if temp < -1500 {
                let very_low = (temp + 1500) * (temp + 1500);
                off2 += 7 * very_low;
                sens2 += 11 * very_low / 2;
            }
            temp -= t2;
            off -= off2;
            sens -= sens2;
        }
        let p = (i64::from(d1) * sens / (1 << 21) - off) / (1 << 15);
        #[allow(
            clippy::cast_precision_loss,
            reason = "pressure in Pa and temperature in 0.01 C fit f32 exactly enough"
        )]
        (p as f32, temp as f32 / 100.0)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Pending {
    Temperature,
    Pressure,
}

/// MS5611 driver.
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

    fn query(&mut self, cmd: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .write_read(self.address, &[cmd], buf)
            .map_err(DriverError::i2c)
    }

    fn start(&mut self, what: Pending) -> Result<(), DriverError> {
        // `pending` follows the chip: a command that did not reach it
        // leaves the previous conversion's result in the ADC register,
        // and the next read must take it for what it is.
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
        let mut prom = [0u16; 8];
        let mut i: u8 = 0;
        while i < 8 {
            let mut b = [0u8; 2];
            self.query(PROM_READ + 2 * i, &mut b)?;
            prom[usize::from(i)] = u16::from_be_bytes(b);
            i += 1;
        }
        let stored = prom[7].to_be_bytes()[1] & 0x0F;
        let blank = prom.iter().all(|&w| w == 0) || prom.iter().all(|&w| w == 0xFFFF);
        let crc = prom_crc(&prom);
        if blank || crc != stored {
            // Not loaded (no reset since power-on) or not an MS5611:
            // reset, and the next `init` reads it again.
            self.command(RESET)?;
            return Err(DriverError::WhoAmI {
                expected: stored,
                got: crc,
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
        self.query(ADC_READ, &mut b)?;
        let raw = (u32::from(b[0]) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
        if raw == 0 {
            // The conversion had not finished: start it again.
            self.start(self.pending)?;
            return Err(DriverError::DataNotReady);
        }
        match self.pending {
            Pending::Temperature => {
                self.d2 = Some(raw);
                self.pressures = 0;
                self.start(Pending::Pressure)?;
                Err(DriverError::DataNotReady)
            }
            Pending::Pressure => {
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
        }
    }

    fn caps(&self) -> BaroCaps {
        // One conversion per `read`; the upper bound when `read` is called
        // as fast as the conversions finish.
        BaroCaps {
            sample_rate_hz: 1.0 / CONVERSION_MAX_S * 7.0 / 8.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use oxi_hal::i2c::ErrorKind;

    use super::*;
    use crate::trace::TraceI2c;

    /// The datasheet's example calibration (C1..C6); word 0 = 0, word 7 =
    /// 0x1230 with the CRC nibble (3) filled in.
    const PROM: [u16; 8] = [0, 40127, 36924, 23317, 23282, 33464, 28312, 0x1233];

    fn prom_trace(prom: &[u16; 8]) -> String {
        let mut s = String::new();
        for (i, w) in prom.iter().enumerate() {
            let [hi, lo] = w.to_be_bytes();
            s.push_str(&format!(
                "> R {:#04x} -> {hi:#04x} {lo:#04x}\n",
                0xA0 + 2 * i
            ));
        }
        s
    }

    fn boot() -> String {
        format!("{}> W 0x58\n", prom_trace(&PROM))
    }

    /// A plain polynomial-division CRC-4 as a cross-check of the driver's.
    fn crc_by_division(prom: &[u16; 8]) -> u8 {
        let mut bits: u128 = 0;
        for w in prom {
            bits = (bits << 16) | u128::from(*w);
        }
        // First 120 bits, times x^4, modulo x^4 + x + 1 (0b1_0011).
        let mut m = (bits >> 8) << 4;
        for k in (4..124).rev() {
            if m >> k & 1 == 1 {
                m ^= 0b1_0011 << (k - 4);
            }
        }
        #[allow(clippy::cast_possible_truncation)]
        let r = m as u8;
        r
    }

    #[test]
    fn the_prom_crc_matches_a_plain_polynomial_division() {
        assert_eq!(prom_crc(&PROM), 3);
        let mut p = PROM;
        for k in 0..64u16 {
            p[k as usize % 7] = p[k as usize % 7].wrapping_mul(31).wrapping_add(k);
            assert_eq!(prom_crc(&p), crc_by_division(&p), "{p:?}");
        }
    }

    #[test]
    fn the_datasheet_example_compensates_to_its_numbers() {
        // D1 9085466, D2 8569150 -> 20.07 C, 1000.09 mbar (datasheet
        // figure 2).
        let cal = Calibration {
            c: [40127, 36924, 23317, 23282, 33464, 28312],
        };
        let (p, t) = cal.compensate(9_085_466, 8_569_150);
        assert_eq!(p, 100_009.0);
        assert!((t - 20.07).abs() < 1e-4);
    }

    #[test]
    fn cold_readings_get_the_second_order_correction() {
        // D2 8000000: dT = -566784, first-order TEMP = 2000 - 1912 = 88
        // (0.88 C); T2 = dT^2 / 2^31 = 149, so TEMP = -61 (-0.61 C).
        let cal = Calibration {
            c: [40127, 36924, 23317, 23282, 33464, 28312],
        };
        let (p, t) = cal.compensate(9_085_466, 8_000_000);
        assert!((t - -0.61).abs() < 1e-4, "{t}");
        assert!(p.is_finite() && p > 0.0);
    }

    #[test]
    fn boot_reads_the_prom_and_starts_a_temperature_conversion() {
        let trace = boot();
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_prom_with_a_wrong_crc_is_refused_and_the_chip_is_reset() {
        let mut bad = PROM;
        bad[7] = 0x1235;
        let trace = format!("{}> W 0x1E\n", prom_trace(&bad));
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 5,
                got: 3
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_blank_prom_is_not_a_chip() {
        let trace = format!("{}> W 0x1E\n", prom_trace(&[0; 8]));
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        assert!(matches!(d.init(), Err(DriverError::WhoAmI { .. })));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn temperature_then_pressure_gives_the_datasheet_sample() {
        // 8569150 = 0x82C13E, 9085466 = 0x8AA21A.
        let trace = format!(
            "{}> R 0x00 -> 0x82 0xC1 0x3E\n> W 0x48\n> R 0x00 -> 0x8A 0xA2 0x1A\n> W 0x48\n",
            boot()
        );
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(4));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        let s = d.read(Timestamp::from_micros(31_000)).unwrap();
        assert_eq!(s.pressure_pa, 100_009.0);
        assert!((s.temp_c - 20.07).abs() < 1e-4);
        assert_eq!((s.id, s.t), (SensorId(4), Timestamp::from_micros(31_000)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn an_unfinished_conversion_is_started_again_not_used() {
        let trace = format!("{}> R 0x00 -> 0 0 0\n> W 0x58\n", boot());
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_lost_convert_command_does_not_turn_a_temperature_into_a_pressure() {
        // The pressure conversion's command is not acknowledged: the ADC
        // register still holds the temperature, which the next read takes
        // as the temperature again; the sample after it is the datasheet's.
        let trace = format!(
            "{}> R 0x00 -> 0x82 0xC1 0x3E
> N
> R 0x00 -> 0x82 0xC1 0x3E
> W 0x48
             > R 0x00 -> 0x8A 0xA2 0x1A
> W 0x48
",
            boot()
        );
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        d.init().unwrap();
        assert_eq!(
            d.read(Timestamp::ZERO),
            Err(DriverError::I2c(ErrorKind::Other))
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        let s = d.read(Timestamp::ZERO).unwrap();
        assert_eq!(s.pressure_pa, 100_009.0);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_missing_chip_is_a_bus_error() {
        let mut d = Driver::new(TraceI2c::new("> N\n", 0x77), 0x77, SensorId(0));
        assert_eq!(d.init(), Err(DriverError::I2c(ErrorKind::Other)));
    }
}
