// SPDX-License-Identifier: GPL-3.0-or-later
//! A test IMU: to prove the manifest -> enum -> driver -> trace test chain
//! without hardware.
//!
//! The register map is **made up** for this project and does not correspond to
//! a real sensor (clean room: nothing was copied):
//!
//! | Address | Name | Meaning |
//! |---|---|---|
//! | `0x0F` | `WHO_AM_I` | always `0x4F` |
//! | `0x10` | `CTRL` | measurement starts when `0x01` is written |
//! | `0x1F` | `STATUS` | bit 0: new sample ready |
//! | `0x20..=0x2D` | `DATA` | 7 × `i16` big endian: temperature, gx, gy, gz, ax, ay, az |
//!
//! SPI frame: the first byte is the register address, bit 7 = 1 on a read.
//! Scale: gyro 1e-3 rad/s/LSB, accel 1e-2 m/s²/LSB, temperature 1e-2 °C/LSB.

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::{Imu, ImuCaps};

/// SPI read flag.
pub const READ: u8 = 0x80;
/// Identity register.
pub const WHO_AM_I: u8 = 0x0F;
/// Expected identity.
pub const WHO_AM_I_VALUE: u8 = 0x4F;
/// Control register.
pub const CTRL: u8 = 0x10;
/// The `CTRL` value that starts measurement.
pub const CTRL_ENABLE: u8 = 0x01;
/// Status register; the data registers follow right after it.
pub const STATUS: u8 = 0x1F;

const GYRO_RPS_PER_LSB: f32 = 1e-3;
const ACCEL_MPS2_PER_LSB: f32 = 1e-2;
const TEMP_C_PER_LSB: f32 = 1e-2;

/// The test IMU driver.
pub struct Driver<B> {
    bus: B,
    sensor: SensorId,
    ready: bool,
}

impl<B: SpiDevice> Driver<B> {
    /// Builds the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId) -> Self {
        Self {
            bus,
            sensor,
            ready: false,
        }
    }

    /// Gives the bus back (for tests and reconfiguration).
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
        self.write_reg(CTRL, CTRL_ENABLE)?;
        self.ready = true;
        Ok(())
    }

    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut buf = [0u8; 15];
        self.read_regs(STATUS, &mut buf)?;
        if buf[0] & 0x01 == 0 {
            return Err(DriverError::DataNotReady);
        }
        let raw = |i: usize| i16::from_be_bytes([buf[1 + 2 * i], buf[2 + 2 * i]]);
        let word = |i: usize| f32::from(raw(i));
        Ok(ImuSample {
            t,
            id: self.sensor,
            gyro_rps: Vec3::new(word(1), word(2), word(3)) * GYRO_RPS_PER_LSB,
            accel_mps2: Vec3::new(word(4), word(5), word(6)) * ACCEL_MPS2_PER_LSB,
            temp_c: word(0) * TEMP_C_PER_LSB,
            gyro_clipped: super::clipped([raw(1), raw(2), raw(3)]),
            accel_clipped: super::clipped([raw(4), raw(5), raw(6)]),
        })
    }

    fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 1000.0,
            gyro_range_rps: f32::from(i16::MAX) * GYRO_RPS_PER_LSB,
            accel_range_mps2: f32::from(i16::MAX) * ACCEL_MPS2_PER_LSB,
            internal_lpf_hz: 0.0,
        }
    }
}
