// SPDX-License-Identifier: BSD-3-Clause
//! ST LSM6DSV16X / LSM6DSV32X 6-axis IMU over SPI.
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! Facts from PX4's register header and driver for this chip
//! (BSD-3-Clause; reading log of 2026-11-27) and ST's LSM6DSV16X
//! datasheet values PX4 states (sensitivities); no code copied (clean
//! room):
//!
//! - `WHO_AM_I` 0x0F = 0x70 for both the 16X and the 32X;
//! - they are told apart by `CTRL8` bit 2 (0 on the 16X, 1 on the 32X)
//!   read at its reset value, so the chip is reset first: both sensors
//!   powered down (`CTRL1`, `CTRL2` rate 0), `CTRL3` software reset (bit
//!   0), polled every 1 ms until it clears, ten times at most;
//! - `CTRL3` block data update (bit 6) and address auto-increment (bit 2);
//! - gyro full scale in `CTRL6` (0100 = ±2000 °/s on the 16X, 1100 =
//!   ±4000 °/s on the 32X), 70 and 140 m°/s per count (not FS / 32768);
//! - accel full scale in `CTRL8` (011 = ±16 g on the 16X, 111 = ±32 g on
//!   the 32X), FS / 32768 per count;
//! - rate code 1001 = 960 Hz in `CTRL1` / `CTRL2` [3:0], high-performance
//!   mode (op mode 000);
//! - `STATUS_REG` 0x1E: accel bit 0, gyro bit 1; data from `OUT_TEMP_L`
//!   0x20: temperature, gyro X..Z, accel X..Z, little endian; temperature
//!   raw / 256 + 25 °C.

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::{Imu, ImuCaps};

/// SPI read flag.
pub const READ: u8 = 0x80;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x0F;
/// Expected `WHO_AM_I` (16X and 32X).
pub const WHO_AM_I_VALUE: u8 = 0x70;
/// `CTRL1`: accel op mode [6:4], rate [3:0].
pub const CTRL1: u8 = 0x10;
/// `CTRL2`: gyro op mode [6:4], rate [3:0].
pub const CTRL2: u8 = 0x11;
/// `CTRL3`: `BDU` bit 6, `IF_INC` bit 2, `SW_RESET` bit 0.
pub const CTRL3: u8 = 0x12;
/// `CTRL6`: gyro full scale [3:0].
pub const CTRL6: u8 = 0x15;
/// `CTRL8`: accel full scale [2:0].
pub const CTRL8: u8 = 0x17;
/// `STATUS_REG`.
pub const STATUS_REG: u8 = 0x1E;
/// `OUT_TEMP_L`, first of the 14 data bytes.
pub const OUT_TEMP_L: u8 = 0x20;

const SW_RESET: u8 = 0x01;
const BDU_IF_INC: u8 = 0x44;
/// Polls of `SW_RESET`, 1 ms apart.
pub const RESET_POLLS: u8 = 10;
/// Wait between polls, ns.
pub const RESET_POLL_NS: u32 = 1_000_000;
const RATE_960HZ: u8 = 0x09;
const IS_32X: u8 = 0x04;
const GDA: u8 = 0x02;
const G: f32 = 9.806_65;
const TEMP_LSB_PER_C: f32 = 256.0;
const TEMP_OFFSET_C: f32 = 25.0;

/// Which part answered.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Variant {
    /// LSM6DSV16X: ±2000 °/s, ±16 g.
    Dsv16x,
    /// LSM6DSV32X: ±4000 °/s, ±32 g.
    Dsv32x,
}

impl Variant {
    fn gyro_fs(self) -> u8 {
        match self {
            Self::Dsv16x => 0x04,
            Self::Dsv32x => 0x0C,
        }
    }

    fn accel_fs(self) -> u8 {
        match self {
            Self::Dsv16x => 0x03,
            Self::Dsv32x => 0x07,
        }
    }

    fn gyro_dps(self) -> f32 {
        match self {
            Self::Dsv16x => 2000.0,
            Self::Dsv32x => 4000.0,
        }
    }

    fn gyro_dps_per_lsb(self) -> f32 {
        match self {
            Self::Dsv16x => 0.070,
            Self::Dsv32x => 0.140,
        }
    }

    fn accel_g(self) -> f32 {
        match self {
            Self::Dsv16x => 16.0,
            Self::Dsv32x => 32.0,
        }
    }
}

/// LSM6DSV driver.
pub struct Driver<B> {
    bus: B,
    sensor: SensorId,
    variant: Option<Variant>,
}

impl<B: SpiDevice> Driver<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self {
            bus,
            sensor,
            variant: None,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    /// The part found by `init`.
    pub fn variant(&self) -> Option<Variant> {
        self.variant
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(buf)])
            .map_err(DriverError::spi)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, DriverError> {
        let mut b = [0u8];
        self.read_regs(reg, &mut b)?;
        Ok(b[0])
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg, value])])
            .map_err(DriverError::spi)
    }

    fn delay(&mut self, ns: u32) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::DelayNs(ns)])
            .map_err(DriverError::spi)
    }

    fn expect(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        let got = self.read_reg(reg)?;
        if got == value {
            Ok(())
        } else {
            Err(DriverError::ConfigNotKept { reg, got })
        }
    }

    fn reset(&mut self) -> Result<(), DriverError> {
        self.write_reg(CTRL1, 0)?;
        self.write_reg(CTRL2, 0)?;
        self.write_reg(CTRL3, SW_RESET)?;
        let mut last = SW_RESET;
        for _ in 0..RESET_POLLS {
            self.delay(RESET_POLL_NS)?;
            last = self.read_reg(CTRL3)?;
            if last & SW_RESET == 0 {
                return Ok(());
            }
        }
        Err(DriverError::ConfigNotKept {
            reg: CTRL3,
            got: last,
        })
    }
}

impl<B: SpiDevice> Imu for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.variant = None;
        let id = self.read_reg(WHO_AM_I)?;
        if id != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id,
            });
        }
        self.reset()?;
        let v = if self.read_reg(CTRL8)? & IS_32X == 0 {
            Variant::Dsv16x
        } else {
            Variant::Dsv32x
        };
        self.write_reg(CTRL3, BDU_IF_INC)?;
        self.write_reg(CTRL6, v.gyro_fs())?;
        self.write_reg(CTRL8, v.accel_fs())?;
        self.write_reg(CTRL1, RATE_960HZ)?;
        self.write_reg(CTRL2, RATE_960HZ)?;
        self.expect(CTRL6, v.gyro_fs())?;
        self.expect(CTRL8, v.accel_fs())?;
        self.variant = Some(v);
        Ok(())
    }

    #[inline(never)]
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        let Some(v) = self.variant else {
            return Err(DriverError::NotInitialized);
        };
        let status = self.read_reg(STATUS_REG)?;
        if status & GDA == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 14];
        self.read_regs(OUT_TEMP_L, &mut b)?;
        if status == 0xFF && super::stuck_high(&b) {
            return Err(DriverError::BusStuckHigh);
        }
        let raw = |i: usize| i16::from_le_bytes([b[2 * i], b[2 * i + 1]]);
        let f = |i: usize| f32::from(raw(i));
        let gyro = v.gyro_dps_per_lsb().to_radians();
        let accel = v.accel_g() * G / 32768.0;
        Ok(ImuSample {
            t,
            id: self.sensor,
            gyro_rps: Vec3::new(f(1), f(2), f(3)) * gyro,
            accel_mps2: Vec3::new(f(4), f(5), f(6)) * accel,
            temp_c: f(0) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([raw(1), raw(2), raw(3)]),
            accel_clipped: super::clipped([raw(4), raw(5), raw(6)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        let v = self.variant.unwrap_or(Variant::Dsv16x);
        ImuCaps {
            sample_rate_hz: 960.0,
            gyro_range_rps: v.gyro_dps().to_radians(),
            accel_range_mps2: v.accel_g() * G,
            internal_lpf_hz: 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    fn boot(ctrl8: u8, gfs: u8, afs: u8) -> String {
        format!(
            "> R 0x0F -> 0x70\n> W 0x10 0x00\n> W 0x11 0x00\n> W 0x12 0x01\n\
             > D 1000000\n> R 0x12 -> 0x01\n> D 1000000\n> R 0x12 -> 0x04\n\
             > R 0x17 -> 0x{ctrl8:02X}\n> W 0x12 0x44\n> W 0x15 0x{gfs:02X}\n> W 0x17 0x{afs:02X}\n\
             > W 0x10 0x09\n> W 0x11 0x09\n> R 0x15 -> 0x{gfs:02X}\n> R 0x17 -> 0x{afs:02X}\n"
        )
    }

    /// temp 2560 (35 C), gyro x 1000 counts, accel z 2048 counts.
    const SAMPLE: &str =
        "> R 0x1E -> 0x03\n> R 0x20 -> 0x00 0x0A 0xE8 0x03 0 0 0 0 0 0 0 0 0x00 0x08\n";

    #[test]
    fn a_16x_is_told_by_ctrl8_after_the_reset_and_scaled_as_one() {
        let t = format!("{}{SAMPLE}", boot(0x00, 0x04, 0x03));
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.variant(), Some(Variant::Dsv16x));
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.gyro_rps.x - 70.0_f32.to_radians()).abs() < 1e-4);
        assert!((s.accel_mps2.z - 1.0 * G).abs() < 1e-4);
        assert!((s.temp_c - 35.0).abs() < 1e-4);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_32x_gets_the_wider_ranges_and_their_scales() {
        let t = format!("{}{SAMPLE}", boot(0x04, 0x0C, 0x07));
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.variant(), Some(Variant::Dsv32x));
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.gyro_rps.x - 140.0_f32.to_radians()).abs() < 1e-4);
        assert!((s.accel_mps2.z - 2.0 * G).abs() < 1e-4);
        assert!((d.caps().accel_range_mps2 - 32.0 * G).abs() < 1e-3);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_wrong_chip_is_left_alone() {
        let mut d = Driver::new(TraceSpi::new("> R 0x0F -> 0x6C\n", READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x70,
                got: 0x6C
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_reset_that_never_finishes_is_an_error() {
        let mut t = String::from("> R 0x0F -> 0x70\n> W 0x10 0x00\n> W 0x11 0x00\n> W 0x12 0x01\n");
        for _ in 0..RESET_POLLS {
            t.push_str("> D 1000000\n> R 0x12 -> 0x01\n");
        }
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        assert_eq!(
            d.init(),
            Err(DriverError::ConfigNotKept {
                reg: CTRL3,
                got: 0x01
            })
        );
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn no_sample_before_the_gyro_has_new_data() {
        let t = format!("{}> R 0x1E -> 0x01\n", boot(0x00, 0x04, 0x03));
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_line_stuck_high_is_a_bus_fault_not_a_sample() {
        let t = format!(
            "{}> R 0x1E -> 0xFF\n> R 0x20 -> 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF 0xFF\n",
            boot(0x00, 0x04, 0x03)
        );
        let mut d = Driver::new(TraceSpi::new(&t, READ), SensorId(0));
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::BusStuckHigh));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
