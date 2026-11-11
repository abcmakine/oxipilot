// SPDX-License-Identifier: GPL-3.0-or-later
//! Bosch BMP280 barometer over I2C.
//!
//! Written from the public datasheet (BST-BMP280-DS001); no vendor or
//! third-party driver code was used (clean room). Compensation follows the
//! datasheet's floating-point formulas, evaluated in `f32`.
//!
//! Configuration: normal mode, pressure 16x and temperature 2x
//! oversampling, 0.5 ms standby, IIR filter coefficient 16 ("ultra high
//! resolution", ~26 Hz). No soft reset: it needs a 2 ms wait that an I2C
//! transaction cannot express, and `config` is written while the chip is
//! still in sleep mode.

use core_types::{BaroSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;
use crate::baro::{Baro, BaroCaps};

/// `id`.
pub const CHIP_ID: u8 = 0xD0;
/// Expected `id`.
pub const CHIP_ID_VALUE: u8 = 0x58;
/// First of 24 calibration bytes (`dig_T1`..`dig_P9`, little endian).
pub const CALIB: u8 = 0x88;
/// `ctrl_meas`: osrs_t [7:5], osrs_p [4:2], mode [1:0].
pub const CTRL_MEAS: u8 = 0xF4;
/// `config`: t_sb [7:5], filter [4:2].
pub const CONFIG: u8 = 0xF5;
/// `press_msb`, first of 6 data bytes (pressure then temperature).
pub const PRESS_MSB: u8 = 0xF7;

/// t_sb 0.5 ms (000) | filter 16 (100).
const CONFIG_FILTER16: u8 = 0x10;
/// osrs_t 2x (010) | osrs_p 16x (101) | normal (11).
const CTRL_NORMAL_P16_T2: u8 = 0x57;
/// Raw value the chip reports while a channel is skipped or not yet ready.
const ADC_SKIPPED: i32 = 0x80000;

/// Calibration trimming values (datasheet names).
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
}

impl Calibration {
    /// Unpacks the 24 calibration bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; 24]) -> Self {
        let u = |i: usize| f32::from(u16::from_le_bytes([b[i], b[i + 1]]));
        let s = |i: usize| f32::from(i16::from_le_bytes([b[i], b[i + 1]]));
        Self {
            t1: u(0),
            t2: s(2),
            t3: s(4),
            p1: u(6),
            p2: s(8),
            p3: s(10),
            p4: s(12),
            p5: s(14),
            p6: s(16),
            p7: s(18),
            p8: s(20),
            p9: s(22),
        }
    }

    /// Compensated `(pressure_pa, temp_c)`; `None` when the pressure
    /// formula would divide by zero (invalid calibration).
    #[must_use]
    pub fn compensate(&self, adc_p: i32, adc_t: i32) -> Option<(f32, f32)> {
        #[allow(clippy::cast_precision_loss, reason = "20-bit raw values")]
        let (adc_p, adc_t) = (adc_p as f32, adc_t as f32);
        let v1 = (adc_t / 16384.0 - self.t1 / 1024.0) * self.t2;
        let d = adc_t / 131_072.0 - self.t1 / 8192.0;
        let v2 = d * d * self.t3;
        let t_fine = v1 + v2;
        let temp_c = t_fine / 5120.0;

        let mut v1 = t_fine / 2.0 - 64000.0;
        let mut v2 = v1 * v1 * self.p6 / 32768.0;
        v2 += v1 * self.p5 * 2.0;
        v2 = v2 / 4.0 + self.p4 * 65536.0;
        v1 = (self.p3 * v1 * v1 / 524_288.0 + self.p2 * v1) / 524_288.0;
        v1 = (1.0 + v1 / 32768.0) * self.p1;
        if v1 == 0.0 || !v1.is_finite() {
            return None;
        }
        let mut p = 1_048_576.0 - adc_p;
        p = (p - v2 / 4096.0) * 6250.0 / v1;
        let w1 = self.p9 * p * p / 2_147_483_648.0;
        let w2 = p * self.p8 / 32768.0;
        p += (w1 + w2 + self.p7) / 16.0;
        Some((p, temp_c))
    }
}

/// BMP280 driver.
pub struct Driver<B> {
    bus: B,
    address: u8,
    sensor: SensorId,
    calib: Option<Calibration>,
    last: Option<(i32, i32)>,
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
            last: None,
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

impl<B: I2c> Baro for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.calib = None;
        self.last = None;
        let mut id = [0u8];
        self.read_regs(CHIP_ID, &mut id)?;
        if id[0] != CHIP_ID_VALUE {
            return Err(DriverError::WhoAmI {
                expected: CHIP_ID_VALUE,
                got: id[0],
            });
        }
        let mut raw = [0u8; 24];
        self.read_regs(CALIB, &mut raw)?;
        self.write_reg(CONFIG, CONFIG_FILTER16)?;
        self.write_reg(CTRL_MEAS, CTRL_NORMAL_P16_T2)?;
        self.calib = Some(Calibration::from_bytes(&raw));
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError> {
        let Some(calib) = self.calib else {
            return Err(DriverError::NotInitialized);
        };
        let mut b = [0u8; 6];
        self.read_regs(PRESS_MSB, &mut b)?;
        let adc = |i: usize| {
            let v =
                (u32::from(b[i]) << 12) | (u32::from(b[i + 1]) << 4) | (u32::from(b[i + 2]) >> 4);
            #[allow(clippy::cast_possible_wrap, reason = "20-bit value")]
            let v = v as i32;
            v
        };
        let (adc_p, adc_t) = (adc(0), adc(3));
        // Normal mode has no data-ready flag: an unchanged result is not a
        // new sample.
        if adc_p == ADC_SKIPPED || adc_t == ADC_SKIPPED || self.last == Some((adc_p, adc_t)) {
            return Err(DriverError::DataNotReady);
        }
        self.last = Some((adc_p, adc_t));
        let (pressure_pa, temp_c) = calib
            .compensate(adc_p, adc_t)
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
            sample_rate_hz: 26.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceI2c;

    /// Worked example from the BMP280 datasheet (compensation section):
    /// these trimming values with adc_T = 519888 and adc_P = 415148 give
    /// 25.08 C and 100653.27 Pa.
    const TRIM: [u16; 12] = [
        27504, 26435, 64536, 36477, 54851, 3024, 2855, 140, 65529, 15500, 50936, 6000,
    ];

    fn trim_bytes() -> [u8; 24] {
        let mut b = [0u8; 24];
        for (i, v) in TRIM.iter().enumerate() {
            b[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
        }
        b
    }

    #[test]
    fn calibration_bytes_are_little_endian_and_signed() {
        let c = Calibration::from_bytes(&trim_bytes());
        assert_eq!(
            (c.t1, c.t3, c.p2, c.p9),
            (27504.0, -1000.0, -10685.0, 6000.0)
        );
    }

    #[test]
    fn compensation_matches_the_datasheet_example() {
        let c = Calibration::from_bytes(&trim_bytes());
        let (p, t) = c.compensate(415_148, 519_888).unwrap();
        assert!((t - 25.08).abs() < 0.01, "{t}");
        assert!((p - 100_653.27).abs() < 0.5, "{p}");
    }

    #[test]
    fn zero_calibration_is_not_a_division_by_zero() {
        assert_eq!(Calibration::default().compensate(415_148, 519_888), None);
    }

    fn boot() -> String {
        let mut s = String::from("> R 0xD0 -> 0x58\n> R 0x88 ->");
        for b in trim_bytes() {
            s.push_str(&format!(" 0x{b:02X}"));
        }
        s.push_str("\n> W 0xF5 0x10\n> W 0xF4 0x57\n");
        s
    }

    /// adc_P = 415148 (0x655AC), adc_T = 519888 (0x7EED0).
    const DATA: &str = "> R 0xF7 -> 0x65 0x5A 0xC0 0x7E 0xED 0x00\n";

    #[test]
    fn boot_and_read_give_the_datasheet_values() {
        let trace = format!("{}{DATA}{DATA}", boot());
        let mut d = Driver::new(TraceI2c::new(&trace, 0x76), 0x76, SensorId(1));
        d.init().unwrap();
        let s = d.read(Timestamp::from_micros(5)).unwrap();
        assert!(
            (s.pressure_pa - 100_653.27).abs() < 0.5,
            "{}",
            s.pressure_pa
        );
        assert!((s.temp_c - 25.08).abs() < 0.01);
        // The same result again is not a new sample.
        assert_eq!(
            d.read(Timestamp::from_micros(6)),
            Err(DriverError::DataNotReady)
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn skipped_measurement_value_is_not_a_sample() {
        let trace = format!("{}> R 0xF7 -> 0x80 0x00 0x00 0x80 0x00 0x00\n", boot());
        let mut d = Driver::new(TraceI2c::new(&trace, 0x76), 0x76, SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
    }
}
