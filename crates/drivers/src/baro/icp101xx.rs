// SPDX-License-Identifier: BSD-3-Clause
//! TDK InvenSense ICP-10100 / ICP-10101 / ICP-10111 / ICP-10125
//! barometers over I2C.
//!
//! Written from the TDK datasheet (ICP-101xx DS-000186) and PX4's
//! `invensense/icp101xx` driver (BSD-3-Clause, read for facts only:
//! commands, the OTP address, the conversion constants and times). No
//! code was taken (clean room; reading log in
//! `docs/temiz-oda-politikasi.md`).
//!
//! The chip has 16-bit commands, not registers, and every 16-bit word it
//! returns is followed by a CRC-8 (polynomial 0x31, initial 0xFF).
//!
//! - **Identity**: the read-id command returns a word whose bits 5..0
//!   are the product id 0x08.
//! - **Calibration**: four OTP words, read after pointing the OTP address
//!   at 0x0066 (the set-address command with `00 66 9C`, the last byte
//!   being that address's CRC).
//! - **Measurement**: one command starts one conversion and the result is
//!   read with a plain read. The chip does not say when it is done; it
//!   does not acknowledge a read before then. So `read` uses its
//!   timestamp: it starts a conversion, and a later call that comes at
//!   least the conversion time after the start takes the result and
//!   starts the next. Low-noise mode, temperature first: at most 23.8 ms.
//!   Nothing waits.
//! - **Compensation**: the datasheet's conversion: temperature is
//!   -45 °C + 175 °C x raw / 2^16; pressure solves `p = A + B / (C +
//!   raw)` through the three calibration points (45, 80 and 105 kPa)
//!   whose look-up values are built from the OTP words and the
//!   temperature, evaluated in `f32`.
//!
//! Address 0x63 (fixed).

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps};

/// 7-bit address.
pub const ADDRESS: u8 = 0x63;
/// Read the id word.
pub const READ_ID: [u8; 2] = [0xEF, 0xC8];
/// Set the OTP address (followed by three parameter bytes).
pub const SET_ADDRESS: [u8; 2] = [0xC5, 0x95];
/// OTP address 0x0066 and its CRC.
pub const OTP_ADDRESS: [u8; 3] = [0x00, 0x66, 0x9C];
/// Read the next OTP word.
pub const READ_OTP: [u8; 2] = [0xC7, 0xF7];
/// Measure, low-noise mode, temperature first.
pub const MEASURE_LN_T_FIRST: [u8; 2] = [0x70, 0xDF];
/// Product id (bits 5..0 of the id word).
pub const PRODUCT_ID: u8 = 0x08;
/// Longest conversion in low-noise mode, µs.
pub const CONVERSION_US: u64 = 23_800;

/// CRC-8 of a returned word: polynomial 0x31, initial 0xFF, MSB first.
#[must_use]
pub fn crc8(bytes: &[u8]) -> u8 {
    let mut r: u8 = 0xFF;
    for &b in bytes {
        r ^= b;
        for _ in 0..8 {
            r = if r & 0x80 != 0 {
                (r << 1) ^ 0x31
            } else {
                r << 1
            };
        }
    }
    r
}

/// The four OTP words.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Calibration {
    /// OTP words 0..3.
    pub otp: [i16; 4],
}

impl Calibration {
    /// `(pressure_pa, temp_c)` from the raw temperature (16 bit) and
    /// pressure (24 bit); `None` if the result is not a finite positive
    /// pressure.
    #[must_use]
    pub fn compensate(&self, raw_t: u16, raw_p: u32) -> Option<(f32, f32)> {
        // Calibration points, Pa, and the look-up bounds.
        const P: [f32; 3] = [45_000.0, 80_000.0, 105_000.0];
        const LOWER: f32 = 3.5 * 1_048_576.0;
        const UPPER: f32 = 11.5 * 1_048_576.0;
        const QUADRATIC: f32 = 1.0 / 16_777_216.0;
        const OFFSET: f32 = 2048.0;
        let temp_c = -45.0 + 175.0 / 65_536.0 * f32::from(raw_t);
        let dt = f32::from(raw_t) - 32_768.0;
        let q = dt * dt * QUADRATIC;
        let w = |i: usize| f32::from(self.otp[i]);
        let l0 = LOWER + w(0) * q;
        let l1 = OFFSET * w(3) + w(1) * q;
        let l2 = UPPER + w(2) * q;
        // C from the three points; then A and B.
        let num = l0 * l1 * (P[0] - P[1]) + l1 * l2 * (P[1] - P[2]) + l2 * l0 * (P[2] - P[0]);
        let den = l2 * (P[0] - P[1]) + l0 * (P[1] - P[2]) + l1 * (P[2] - P[0]);
        let c = num / den;
        let a = (P[0] * l0 - P[1] * l1 - (P[1] - P[0]) * c) / (l0 - l1);
        let b = (P[0] - a) * (l0 + c);
        #[allow(clippy::cast_precision_loss, reason = "24-bit raw value, exact in f32")]
        let p = a + b / (c + raw_p as f32);
        (p.is_finite() && p > 0.0).then_some((p, temp_c))
    }
}

/// ICP-101xx driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    cal: Option<Calibration>,
    /// When the running conversion was started.
    started: Option<Timestamp>,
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
            started: None,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    /// Reads `N` words with their CRCs, after sending `cmd` (`None`: a
    /// plain read, the result of a conversion); a CRC that does not match
    /// is a refused frame.
    fn query<const N: usize>(&mut self, cmd: Option<[u8; 2]>) -> Result<[u16; N], DriverError> {
        let mut raw = [0u8; 9];
        let len = (3 * N).min(raw.len());
        match cmd {
            Some(cmd) => self.bus.write_read(self.address, &cmd, &mut raw[..len]),
            None => self.bus.read(self.address, &mut raw[..len]),
        }
        .map_err(DriverError::i2c)?;
        let mut words = [0u16; N];
        for (i, word) in words.iter_mut().enumerate() {
            let f = raw.get(3 * i..3 * i + 3).ok_or(DriverError::DataNotReady)?;
            if crc8(&f[..2]) != f[2] {
                return Err(DriverError::DataNotReady);
            }
            *word = u16::from_be_bytes([f[0], f[1]]);
        }
        Ok(words)
    }

    fn start(&mut self, t: Timestamp) -> Result<(), DriverError> {
        self.started = None;
        self.bus
            .write(self.address, &MEASURE_LN_T_FIRST)
            .map_err(DriverError::i2c)?;
        self.started = Some(t);
        Ok(())
    }
}

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.cal = None;
        self.started = None;
        let [id] = self.query::<1>(Some(READ_ID))?;
        let product = u8::try_from(id & 0x3F).unwrap_or(0);
        if product != PRODUCT_ID {
            return Err(DriverError::WhoAmI {
                expected: PRODUCT_ID,
                got: product,
            });
        }
        let mut set = [0u8; 5];
        set[..2].copy_from_slice(&SET_ADDRESS);
        set[2..].copy_from_slice(&OTP_ADDRESS);
        self.bus
            .write(self.address, &set)
            .map_err(DriverError::i2c)?;
        let mut otp = [0i16; 4];
        for v in &mut otp {
            let [w] = self.query::<1>(Some(READ_OTP))?;
            *v = i16::from_be_bytes(w.to_be_bytes());
        }
        self.cal = Some(Calibration { otp });
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        let Some(cal) = self.cal else {
            return Err(DriverError::NotInitialized);
        };
        let Some(started) = self.started else {
            self.start(t)?;
            return Err(DriverError::DataNotReady);
        };
        if t.as_micros().saturating_sub(started.as_micros()) < CONVERSION_US {
            return Err(DriverError::DataNotReady);
        }
        // Temperature word, then the pressure's two words (high 16 bits,
        // then the low byte in the top of the third).
        let result = self.query::<3>(None);
        let started_again = self.start(t);
        let [raw_t, p_hi, p_lo] = result?;
        started_again?;
        let raw_p = (u32::from(p_hi) << 8) | u32::from(p_lo >> 8);
        let (pressure_pa, temp_c) = cal
            .compensate(raw_t, raw_p)
            .ok_or(DriverError::DataNotReady)?;
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa,
            temp_c,
        })
    }

    fn caps(&self) -> BaroCaps {
        #[allow(clippy::cast_precision_loss, reason = "a small constant")]
        let period_s = CONVERSION_US as f32 * 1e-6;
        BaroCaps {
            sample_rate_hz: 1.0 / period_s,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    /// Test OTP words. The datasheet gives the conversion but no worked
    /// example; the expected results are its formulas evaluated in double
    /// precision outside the crate (Python, 2026-11-27): raw T 26000, raw
    /// P 10500000 give 24.427490 °C and 96211.8646 Pa; raw T 30000, raw P
    /// 6000000 give 35.108643 °C and 66121.4476 Pa.
    const OTP: [i16; 4] = [1832, 29290, 26806, 3825];

    fn word(w: u16) -> String {
        let [hi, lo] = w.to_be_bytes();
        format!(" 0x{hi:02X} 0x{lo:02X} 0x{:02X}", crc8(&[hi, lo]))
    }

    fn boot(id: u16) -> String {
        let mut s = format!(
            "> R 0xEF 0xC8 ->{}\n> W 0xC5 0x95 0x00 0x66 0x9C\n",
            word(id)
        );
        for w in OTP {
            s.push_str(&format!("> R 0xC7 0xF7 ->{}\n", word(w.cast_unsigned())));
        }
        s
    }

    /// The result of raw T 26000, raw P 10500000 (0xA037A0).
    fn result() -> String {
        format!("{}{}{}", word(26000), word(0xA037), word(0xA000))
    }

    #[test]
    fn the_crc_is_the_datasheet_one() {
        // The datasheet's check value: 0xBEEF gives 0x92.
        assert_eq!(crc8(&[0xBE, 0xEF]), 0x92);
    }

    #[test]
    fn compensation_matches_the_double_precision_reference() {
        let c = Calibration { otp: OTP };
        let (p, t) = c.compensate(26_000, 10_500_000).unwrap();
        assert!((t - 24.427_49).abs() < 1e-3, "{t}");
        assert!((p - 96_211.86).abs() < 2.0, "{p}");
        let (p, t) = c.compensate(30_000, 6_000_000).unwrap();
        assert!((t - 35.108_643).abs() < 1e-3, "{t}");
        assert!((p - 66_121.448).abs() < 2.0, "{p}");
    }

    #[test]
    fn a_conversion_is_read_only_after_its_time() {
        let trace = format!(
            "{}> W 0x70 0xDF\n> R ->{}\n> W 0x70 0xDF\n",
            boot(0x0848),
            result()
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(2));
        d.init().unwrap();
        // First read starts the conversion; one 10 ms later is too early.
        assert_eq!(
            d.read(Timestamp::from_micros(1_000)),
            Err(DriverError::DataNotReady)
        );
        assert_eq!(
            d.read(Timestamp::from_micros(11_000)),
            Err(DriverError::DataNotReady)
        );
        let s = d.read(Timestamp::from_micros(25_000)).unwrap();
        assert!(
            (s.pressure_pa - 96_211.86).abs() < 2.0,
            "{}",
            s.pressure_pa
        );
        assert!((s.temp_c - 24.427_49).abs() < 1e-3);
        assert_eq!((s.id, s.t), (SensorId(2), Timestamp::from_micros(25_000)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_result_with_a_bad_crc_is_not_a_sample() {
        let mut bad = result();
        bad.replace_range(bad.len() - 4.., "0x00");
        let trace = format!(
            "{}> W 0x70 0xDF\n> R ->{bad}\n> W 0x70 0xDF\n",
            boot(0x0848)
        );
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(
            d.read(Timestamp::from_micros(30_000)),
            Err(DriverError::DataNotReady)
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_product_id_is_refused_and_nothing_is_read() {
        let trace = format!("> R 0xEF 0xC8 ->{}\n", word(0x0849));
        let mut d = Driver::new(TraceI2c::new(&trace, ADDRESS), ADDRESS, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: PRODUCT_ID,
                got: 0x09
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
