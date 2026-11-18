// SPDX-License-Identifier: GPL-3.0-or-later
//! Bosch BMP388 (and the register-compatible BMP390) barometer over I2C.
//!
//! Written from the public datasheets (BST-BMP388-DS001-07 rev 1.7,
//! BST-BMP390-DS002-07); no vendor or third-party driver code was used
//! (clean room). Compensation follows the datasheet's floating-point
//! formulas (appendix "Computation formulae reference implementation"),
//! evaluated in `f32`.
//!
//! The Crazyflie 2.1 carries a BMP388 at 0x77; the schematic of the 2.1
//! Brushless shows a BMP390 (ADR-0024). Both are accepted: chip id 0x50
//! (BMP388) or 0x60 (BMP390), same registers and formulas.
//!
//! Configuration: the datasheet's recommendation for drones: normal mode,
//! pressure x8 and temperature x1 oversampling, IIR filter setting 2
//! (coefficient 3), 50 Hz output data rate (one conversion takes about
//! 19 ms at these settings, inside the 20 ms period). Typical RMS noise
//! 11 cm (datasheet table "recommended filter settings").
//!
//! No soft reset: the I2C bus trait has no delay to wait for the chip
//! after it; every register used is written explicitly instead. A read
//! takes status and the six data bytes in one burst: no new pressure (the
//! status bit `drdy_press` clear) is not a sample.

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps};

/// `CHIP_ID`.
pub const CHIP_ID: u8 = 0x00;
/// Expected `CHIP_ID` of the BMP388.
pub const CHIP_ID_BMP388: u8 = 0x50;
/// Expected `CHIP_ID` of the BMP390.
pub const CHIP_ID_BMP390: u8 = 0x60;
/// `STATUS`, followed by `DATA_0..5` (pressure then temperature, LSB first).
pub const STATUS: u8 = 0x03;
/// `PWR_CTRL`: mode [5:4], temp_en [1], press_en [0].
pub const PWR_CTRL: u8 = 0x1B;
/// `OSR`: osr_t [5:3], osr_p [2:0].
pub const OSR: u8 = 0x1C;
/// `ODR`: odr_sel [4:0].
pub const ODR: u8 = 0x1D;
/// `CONFIG`: iir_filter [3:1].
pub const CONFIG: u8 = 0x1F;
/// First of 21 calibration bytes (`NVM_PAR_T1` .. `NVM_PAR_P11`).
pub const CALIB: u8 = 0x31;
/// Number of calibration bytes.
pub const CALIB_LEN: usize = 21;

/// osr_t x1 (000), osr_p x8 (011).
const OSR_P8_T1: u8 = 0x03;
/// 200 Hz / 4 = 50 Hz.
const ODR_50HZ: u8 = 0x02;
/// iir_filter 010 (coefficient 3), bits 3..1.
const CONFIG_IIR3: u8 = 0x02 << 1;
/// Normal mode (11), temperature and pressure on.
const PWR_NORMAL_BOTH: u8 = 0x33;
/// `STATUS.drdy_press`.
const DRDY_PRESS: u8 = 0x20;

/// Calibration coefficients, already converted to floating point as the
/// datasheet prescribes (`par_*` in its appendix).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[allow(missing_docs, reason = "datasheet names")]
pub struct Calibration {
    pub t1: f32,
    pub t2: f32,
    pub t3: f32,
    pub p1: f32,
    pub p2: f32,
    pub p3: f32,
    pub p4: f32,
    pub p5: f32,
    pub p6: f32,
    pub p7: f32,
    pub p8: f32,
    pub p9: f32,
    pub p10: f32,
    pub p11: f32,
}

/// `2^n` as `f32`, exact, built from the exponent bits (`n` is -8..=65
/// here; outside the normal range it saturates instead of wrapping).
fn pow2(n: i32) -> f32 {
    let biased = u32::try_from(n.clamp(-126, 127) + 127).unwrap_or(127);
    f32::from_bits(biased << 23)
}

impl Calibration {
    /// Unpacks the 21 calibration bytes (little endian; T1, T2, P5, P6
    /// unsigned 16 bit; P1, P2, P9 signed 16 bit; the rest signed 8 bit)
    /// and applies the datasheet's scale factors.
    #[must_use]
    pub fn from_bytes(b: &[u8; CALIB_LEN]) -> Self {
        let u16_at = |i: usize| f32::from(u16::from_le_bytes([b[i], b[i + 1]]));
        let i16_at = |i: usize| f32::from(i16::from_le_bytes([b[i], b[i + 1]]));
        let i8_at = |i: usize| f32::from(i8::from_le_bytes([b[i]]));
        let k14 = pow2(14);
        Self {
            t1: u16_at(0) / pow2(-8),
            t2: u16_at(2) / pow2(30),
            t3: i8_at(4) / pow2(48),
            p1: (i16_at(5) - k14) / pow2(20),
            p2: (i16_at(7) - k14) / pow2(29),
            p3: i8_at(9) / pow2(32),
            p4: i8_at(10) / pow2(37),
            p5: u16_at(11) / pow2(-3),
            p6: u16_at(13) / pow2(6),
            p7: i8_at(15) / pow2(8),
            p8: i8_at(16) / pow2(15),
            p9: i16_at(17) / pow2(48),
            p10: i8_at(19) / pow2(48),
            p11: i8_at(20) / pow2(65),
        }
    }

    /// Compensated temperature (°C), the datasheet's `t_lin`.
    #[must_use]
    pub fn temperature_c(&self, raw_t: u32) -> f32 {
        #[allow(clippy::cast_precision_loss, reason = "24-bit raw value, exact in f32")]
        let d1 = raw_t as f32 - self.t1;
        let d2 = d1 * self.t2;
        d2 + d1 * d1 * self.t3
    }

    /// Compensated `(pressure_pa, temp_c)`; `None` if the result is not a
    /// finite positive pressure (invalid calibration or raw data).
    #[must_use]
    pub fn compensate(&self, raw_p: u32, raw_t: u32) -> Option<(f32, f32)> {
        let t = self.temperature_c(raw_t);
        let t2 = t * t;
        let t3 = t2 * t;
        let out1 = self.p5 + self.p6 * t + self.p7 * t2 + self.p8 * t3;
        #[allow(clippy::cast_precision_loss, reason = "24-bit raw value, exact in f32")]
        let up = raw_p as f32;
        let out2 = up * (self.p1 + self.p2 * t + self.p3 * t2 + self.p4 * t3);
        let up2 = up * up;
        let d4 = up2 * (self.p9 + self.p10 * t) + up2 * up * self.p11;
        let p = out1 + out2 + d4;
        (p.is_finite() && p > 0.0 && t.is_finite()).then_some((p, t))
    }
}

/// BMP388 / BMP390 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    calib: Option<Calibration>,
}

impl<B: I2c> Driver<B> {
    /// Creates the driver for the chip at `address` (0x76 or 0x77); does
    /// not touch the bus.
    pub fn new(bus: B, address: u8, sensor: SensorId) -> Self {
        Self {
            bus,
            address,
            sensor,
            calib: None,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .write_read(self.address, &[reg], buf)
            .map_err(DriverError::i2c)
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .write(self.address, &[reg, value])
            .map_err(DriverError::i2c)
    }
}

fn u24(b: &[u8]) -> u32 {
    u32::from(b[0]) | (u32::from(b[1]) << 8) | (u32::from(b[2]) << 16)
}

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.calib = None;
        let mut id = [0u8];
        self.read_regs(CHIP_ID, &mut id)?;
        if id[0] != CHIP_ID_BMP388 && id[0] != CHIP_ID_BMP390 {
            return Err(DriverError::WhoAmI {
                expected: CHIP_ID_BMP388,
                got: id[0],
            });
        }
        let mut raw = [0u8; CALIB_LEN];
        self.read_regs(CALIB, &mut raw)?;
        self.write_reg(OSR, OSR_P8_T1)?;
        self.write_reg(ODR, ODR_50HZ)?;
        self.write_reg(CONFIG, CONFIG_IIR3)?;
        self.write_reg(PWR_CTRL, PWR_NORMAL_BOTH)?;
        self.calib = Some(Calibration::from_bytes(&raw));
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        let Some(calib) = self.calib else {
            return Err(DriverError::NotInitialized);
        };
        let mut b = [0u8; 7];
        self.read_regs(STATUS, &mut b)?;
        if b[0] & DRDY_PRESS == 0 {
            return Err(DriverError::DataNotReady);
        }
        let (pressure_pa, temp_c) = calib
            .compensate(u24(&b[1..4]), u24(&b[4..7]))
            .ok_or(DriverError::DataNotReady)?;
        Ok(BaroSample {
            t,
            id: self.sensor,
            pressure_pa,
            temp_c,
        })
    }

    fn caps(&self) -> BaroCaps {
        BaroCaps {
            sample_rate_hz: 50.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    /// The datasheet gives the formulas but no worked example. Test
    /// trimming values, within each register's type: T1 27153, T2 19306,
    /// T3 -10, P1 32000, P2 -5404, P3 35, P4 1, P5 600, P6 30540, P7 3,
    /// P8 -6, P9 15837, P10 10, P11 -60. The expected results are the
    /// datasheet formulas evaluated in double precision outside the crate
    /// (Python, 2026-11-18): raw T 8453120, raw P 6000000 give 26.925123 °C
    /// and 102197.4280 Pa; raw T 8100000, raw P 6100000 give 20.609241 °C
    /// and 102153.7890 Pa.
    fn trim_bytes() -> [u8; CALIB_LEN] {
        let mut b = [0u8; CALIB_LEN];
        b[0..2].copy_from_slice(&27153u16.to_le_bytes());
        b[2..4].copy_from_slice(&19306u16.to_le_bytes());
        b[4] = (-10i8).to_le_bytes()[0];
        b[5..7].copy_from_slice(&32000i16.to_le_bytes());
        b[7..9].copy_from_slice(&(-5404i16).to_le_bytes());
        b[9] = 35;
        b[10] = 1;
        b[11..13].copy_from_slice(&600u16.to_le_bytes());
        b[13..15].copy_from_slice(&30540u16.to_le_bytes());
        b[15] = 3;
        b[16] = (-6i8).to_le_bytes()[0];
        b[17..19].copy_from_slice(&15837i16.to_le_bytes());
        b[19] = 10;
        b[20] = (-60i8).to_le_bytes()[0];
        b
    }

    #[test]
    fn calibration_bytes_are_unpacked_with_the_datasheet_scales() {
        let c = Calibration::from_bytes(&trim_bytes());
        assert_eq!(c.t1, 27153.0 * 256.0);
        assert_eq!(c.p5, 600.0 * 8.0);
        assert_eq!(c.p6, 30540.0 / 64.0);
        assert_eq!(c.p7, 3.0 / 256.0);
        assert_eq!(c.p1, (32000.0 - 16384.0) / 1_048_576.0);
        assert!(c.t3 < 0.0 && c.p8 < 0.0 && c.p11 < 0.0, "signed bytes");
        assert!(c.p2 < 0.0, "signed 16 bit");
    }

    #[test]
    fn compensation_matches_the_double_precision_reference() {
        let c = Calibration::from_bytes(&trim_bytes());
        let (p, t) = c.compensate(6_000_000, 8_453_120).unwrap();
        assert!((t - 26.925_123).abs() < 1e-3, "{t}");
        assert!((p - 102_197.43).abs() < 0.5, "{p}");
        let (p, t) = c.compensate(6_100_000, 8_100_000).unwrap();
        assert!((t - 20.609_241).abs() < 1e-3, "{t}");
        assert!((p - 102_153.79).abs() < 0.5, "{p}");
    }

    #[test]
    fn zero_calibration_gives_no_pressure() {
        assert_eq!(
            Calibration::default().compensate(6_000_000, 8_453_120),
            None
        );
    }

    fn boot(id: u8) -> String {
        let mut s = format!("> R 0x00 -> 0x{id:02X}\n> R 0x31 ->");
        for b in trim_bytes() {
            s.push_str(&format!(" 0x{b:02X}"));
        }
        s.push_str("\n> W 0x1C 0x03\n> W 0x1D 0x02\n> W 0x1F 0x04\n> W 0x1B 0x33\n");
        s
    }

    /// Status with `drdy_press`, raw P 6000000 (0x5B8D80), raw T 8453120 (0x80FC00).
    const DATA: &str = "> R 0x03 -> 0x30 0x80 0x8D 0x5B 0x00 0xFC 0x80\n";

    #[test]
    fn boot_and_read_give_the_reference_values() {
        let trace = format!("{}{DATA}", boot(0x50));
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(1));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(4)).unwrap();
        assert!(
            (s.pressure_pa - 102_197.43).abs() < 0.5,
            "{}",
            s.pressure_pa
        );
        assert!((s.temp_c - 26.925).abs() < 1e-3);
        assert_eq!((s.id, s.t), (SensorId(1), Timestamp::from_micros(4)));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn bmp390_is_accepted() {
        let trace = boot(0x60);
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn other_chip_is_not_configured() {
        let trace = "> R 0x00 -> 0x58\n";
        let mut d = Driver::new(TraceI2c::new(trace, 0x77), 0x77, SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: CHIP_ID_BMP388,
                got: 0x58
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_new_pressure_is_not_a_sample() {
        let trace = format!(
            "{}> R 0x03 -> 0x10 0x80 0x8D 0x5B 0x00 0xFC 0x80\n",
            boot(0x50)
        );
        let mut d = Driver::new(TraceI2c::new(&trace, 0x77), 0x77, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
