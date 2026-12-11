// SPDX-License-Identifier: BSD-3-Clause
//! ST LSM9DS1 accelerometer and gyroscope over SPI (the AG chip select;
//! its magnetometer is a separate device behind its own select and is not
//! read here).
//!
//! Not verified on hardware as of 2026-11-27; written from facts.
//!
//! Facts from PX4's register header and driver for this chip
//! (BSD-3-Clause; reading log of 2026-11-27), no code copied (clean
//! room): `WHO_AM_I` 0x0F = 0x68; software reset by `CTRL_REG8` bit 0,
//! then 100 ms; `CTRL_REG9` bit 2 disables I2C (written first after the
//! reset so the interface does not switch); gyro 952 Hz, ±2000 °/s,
//! 100 Hz bandwidth code in `CTRL_REG1_G`, 70 m°/s per count; accel
//! 952 Hz, ±16 g in `CTRL_REG6_XL`, high resolution in `CTRL_REG7_XL`,
//! 0.732 mg per count; `CTRL_REG8` block data update and address
//! auto-increment; temperature at 0x15, raw / 256 + 25 °C; status at
//! 0x17 (gyro bit 1); gyro data 0x18..0x1D and accel data 0x28..0x2D,
//! little endian.
//!
//! One read: temperature, status and gyro in one 9-byte burst from 0x15,
//! then the accelerometer's 6 bytes when the gyro had new data.

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::{Imu, ImuCaps};

/// SPI read flag.
pub const READ: u8 = 0x80;
/// `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x0F;
/// Expected `WHO_AM_I` of the AG part.
pub const WHO_AM_I_VALUE: u8 = 0x68;
/// `CTRL_REG1_G`: rate [7:5], full scale [4:3], bandwidth [1:0].
pub const CTRL_REG1_G: u8 = 0x10;
/// `OUT_TEMP_L`, start of the temperature, status and gyro burst.
pub const OUT_TEMP_L: u8 = 0x15;
/// `CTRL_REG6_XL`: rate [7:5], full scale [4:3].
pub const CTRL_REG6_XL: u8 = 0x20;
/// `CTRL_REG7_XL`: high resolution bit 7.
pub const CTRL_REG7_XL: u8 = 0x21;
/// `CTRL_REG8`: `BDU` bit 6, `IF_ADD_INC` bit 2, `SW_RESET` bit 0.
pub const CTRL_REG8: u8 = 0x22;
/// `CTRL_REG9`: `I2C_DISABLE` bit 2.
pub const CTRL_REG9: u8 = 0x23;
/// `OUT_X_L_XL`, first accel byte.
pub const OUT_X_L_XL: u8 = 0x28;

const SW_RESET: u8 = 0x01;
/// Wait after the software reset, ns.
pub const RESET_DELAY_NS: u32 = 100_000_000;
const I2C_DISABLE: u8 = 0x04;
/// 952 Hz | ±2000 °/s | bandwidth code 11.
const GYRO_952HZ_2000DPS: u8 = 0xDB;
/// 952 Hz | ±16 g.
const ACCEL_952HZ_16G: u8 = 0xC8;
const HIGH_RES: u8 = 0x80;
const BDU_IF_ADD_INC: u8 = 0x44;
const GDA: u8 = 0x02;

const GYRO_RPS_PER_LSB: f32 = 0.070 * core::f32::consts::PI / 180.0;
const ACCEL_MPS2_PER_LSB: f32 = 0.000_732 * 9.806_65;
const TEMP_LSB_PER_C: f32 = 256.0;
const TEMP_OFFSET_C: f32 = 25.0;

/// LSM9DS1 (AG) driver.
pub struct Driver<B> {
    bus: B,
    sensor: SensorId,
    ready: bool,
}

impl<B: SpiDevice> Driver<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self {
            bus,
            sensor,
            ready: false,
        }
    }

    /// Returns the bus.
    pub fn release(self) -> B {
        self.bus
    }

    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(buf)])
            .map_err(DriverError::spi)
    }

    fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        self.bus
            .transaction(&mut [Operation::Write(&[reg, value])])
            .map_err(DriverError::spi)
    }

    fn expect(&mut self, reg: u8, value: u8) -> Result<(), DriverError> {
        let mut b = [0u8];
        self.read_regs(reg, &mut b)?;
        if b[0] == value {
            Ok(())
        } else {
            Err(DriverError::ConfigNotKept { reg, got: b[0] })
        }
    }
}

impl<B: SpiDevice> Imu for Driver<B> {
    fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != WHO_AM_I_VALUE {
            return Err(DriverError::WhoAmI {
                expected: WHO_AM_I_VALUE,
                got: id[0],
            });
        }
        self.write_reg(CTRL_REG8, SW_RESET)?;
        self.bus
            .transaction(&mut [Operation::DelayNs(RESET_DELAY_NS)])
            .map_err(DriverError::spi)?;
        self.write_reg(CTRL_REG9, I2C_DISABLE)?;
        self.write_reg(CTRL_REG8, BDU_IF_ADD_INC)?;
        self.write_reg(CTRL_REG1_G, GYRO_952HZ_2000DPS)?;
        self.write_reg(CTRL_REG6_XL, ACCEL_952HZ_16G)?;
        self.write_reg(CTRL_REG7_XL, HIGH_RES)?;
        self.expect(CTRL_REG1_G, GYRO_952HZ_2000DPS)?;
        self.expect(CTRL_REG6_XL, ACCEL_952HZ_16G)?;
        self.ready = true;
        Ok(())
    }

    #[inline(never)]
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut g = [0u8; 9];
        self.read_regs(OUT_TEMP_L, &mut g)?;
        if g[2] & GDA == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut a = [0u8; 6];
        self.read_regs(OUT_X_L_XL, &mut a)?;
        if super::stuck_high(&g) && super::stuck_high(&a) {
            return Err(DriverError::BusStuckHigh);
        }
        let gw = |i: usize| i16::from_le_bytes([g[3 + 2 * i], g[4 + 2 * i]]);
        let aw = |i: usize| i16::from_le_bytes([a[2 * i], a[2 * i + 1]]);
        let temp = i16::from_le_bytes([g[0], g[1]]);
        let gf = |i: usize| f32::from(gw(i));
        let af = |i: usize| f32::from(aw(i));
        Ok(ImuSample {
            t,
            id: self.sensor,
            gyro_rps: Vec3::new(gf(0), gf(1), gf(2)) * GYRO_RPS_PER_LSB,
            accel_mps2: Vec3::new(af(0), af(1), af(2)) * ACCEL_MPS2_PER_LSB,
            temp_c: f32::from(temp) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([gw(0), gw(1), gw(2)]),
            accel_clipped: super::clipped([aw(0), aw(1), aw(2)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 952.0,
            gyro_range_rps: 2000.0 * core::f32::consts::PI / 180.0,
            accel_range_mps2: 16.0 * 9.806_65,
            internal_lpf_hz: 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trace::TraceSpi;

    const BOOT: &str = "> R 0x0F -> 0x68\n> W 0x22 0x01\n> D 100000000\n> W 0x23 0x04\n\
        > W 0x22 0x44\n> W 0x10 0xDB\n> W 0x20 0xC8\n> W 0x21 0x80\n\
        > R 0x10 -> 0xDB\n> R 0x20 -> 0xC8\n";

    fn driver(trace: &str) -> Driver<TraceSpi<'_>> {
        Driver::new(TraceSpi::new(trace, READ), SensorId(0))
    }

    #[test]
    fn boot_resets_then_turns_the_i2c_interface_off_first() {
        let mut d = driver(BOOT);
        assert_eq!(d.init(), Ok(()));
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn a_sample_is_scaled_with_the_datasheet_sensitivities() {
        // temp 2560 (35 C), gyro z 1000 (70 dps), accel x -1000 (-0.732 g).
        let t = format!(
            "{BOOT}> R 0x15 -> 0x00 0x0A 0x03 0 0 0 0 0xE8 0x03\n> R 0x28 -> 0x18 0xFC 0 0 0 0\n"
        );
        let mut d = driver(&t);
        d.init().unwrap();
        let s = d.read(Timestamp::ZERO).unwrap();
        assert!((s.gyro_rps - Vec3::new(0.0, 0.0, 70.0_f32.to_radians())).max_abs() < 1e-4);
        assert!((s.accel_mps2 - Vec3::new(-0.732 * 9.806_65, 0.0, 0.0)).max_abs() < 1e-4);
        assert!((s.temp_c - 35.0).abs() < 1e-4);
        assert_eq!(d.release().finish(), Ok(()));
    }

    #[test]
    fn the_magnetometer_part_is_not_taken_for_the_ag_part() {
        let mut d = driver("> R 0x0F -> 0x3D\n");
        assert_eq!(
            d.init(),
            Err(DriverError::WhoAmI {
                expected: 0x68,
                got: 0x3D
            })
        );
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::NotInitialized));
    }

    #[test]
    fn no_sample_and_no_accel_read_without_new_gyro_data() {
        let t = format!("{BOOT}> R 0x15 -> 0 0 0x01 0 0 0 0 0 0\n");
        let mut d = driver(&t);
        d.init().unwrap();
        assert_eq!(d.read(Timestamp::ZERO), Err(DriverError::DataNotReady));
        assert_eq!(d.release().finish(), Ok(()));
    }
}
