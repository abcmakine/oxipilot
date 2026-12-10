// SPDX-License-Identifier: BSD-3-Clause
//! The user-bank register map shared by the TDK InvenSense ICM-20948 and
//! ICM-20649, over SPI.
//!
//! Not verified on hardware as of 2026-11-21; written from the datasheet.
//!
//! Written from the ICM-20948 datasheet (DS-000189 rev 1.3) and the
//! ICM-20649 datasheet (DS-000192 rev 1.0); no vendor or third-party driver
//! code was used (clean room). Both chips put the same registers at the
//! same addresses in banks 0 and 2; what differs (identity, the code of
//! the chosen ranges) is the [`Chip`] each chip's module passes in.
//!
//! Sequence: bank 0, device reset, 100 ms (the datasheets' maximum
//! start-up time for register access), identity, wake with the automatic
//! clock, I2C interface off, every axis on, raw-data-ready flag enabled;
//! bank 2: no rate dividers, gyro and accel low-pass on with setting 0
//! (1125 Hz output, gyro 196.6 Hz / accel 246 Hz bandwidth), ±2000 °/s,
//! ±16 g, both range registers read back; back to bank 0, where the data
//! is. Polling: `INT_STATUS_1.RAW_DATA_0_RDY_INT`, then 14 big-endian bytes
//! from `ACCEL_XOUT_H`: accel, gyro, temperature.
//!
//! The ICM-20948's magnetometer (AK09916) behind the chip's own I2C master
//! is not driven here; see `mag::ak09916` for the chip on a plain I2C bus.

use core_types::{ImuSample, SensorId, Timestamp, Vec3};
use oxi_hal::spi::{Operation, SpiDevice};

use crate::DriverError;
use crate::imu::ImuCaps;

/// SPI read flag.
pub const READ: u8 = 0x80;
/// `REG_BANK_SEL` (every bank): `USER_BANK` [5:4].
pub const REG_BANK_SEL: u8 = 0x7F;
/// Bank 0 `WHO_AM_I`.
pub const WHO_AM_I: u8 = 0x00;
/// Bank 0 `USER_CTRL`: `I2C_IF_DIS` bit 4.
pub const USER_CTRL: u8 = 0x03;
/// Bank 0 `PWR_MGMT_1`: `DEVICE_RESET` bit 7, `SLEEP` bit 6, `CLKSEL` [2:0].
pub const PWR_MGMT_1: u8 = 0x06;
/// Bank 0 `PWR_MGMT_2`: accel [5:3] and gyro [2:0] disable bits.
pub const PWR_MGMT_2: u8 = 0x07;
/// Bank 0 `INT_ENABLE_1`: `RAW_DATA_0_RDY_EN` bit 0.
pub const INT_ENABLE_1: u8 = 0x11;
/// Bank 0 `INT_STATUS_1`: `RAW_DATA_0_RDY_INT` bit 0.
pub const INT_STATUS_1: u8 = 0x1A;
/// Bank 0 `ACCEL_XOUT_H`, first of the 14 data bytes.
pub const ACCEL_XOUT_H: u8 = 0x2D;
/// Bank 2 `GYRO_SMPLRT_DIV`.
pub const GYRO_SMPLRT_DIV: u8 = 0x00;
/// Bank 2 `GYRO_CONFIG_1`: `DLPFCFG` [5:3], `FS_SEL` [2:1], `FCHOICE` 0.
pub const GYRO_CONFIG_1: u8 = 0x01;
/// Bank 2 `ACCEL_SMPLRT_DIV_1` (bits 11..8); `_2` follows.
pub const ACCEL_SMPLRT_DIV_1: u8 = 0x10;
/// Bank 2 `ACCEL_SMPLRT_DIV_2` (bits 7..0).
pub const ACCEL_SMPLRT_DIV_2: u8 = 0x11;
/// Bank 2 `ACCEL_CONFIG`: `DLPFCFG` [5:3], `FS_SEL` [2:1], `FCHOICE` 0.
pub const ACCEL_CONFIG: u8 = 0x14;

/// `REG_BANK_SEL` values.
pub const BANK0: u8 = 0x00;
/// Bank 2.
pub const BANK2: u8 = 0x20;
const DEVICE_RESET: u8 = 0x80;
/// Awake, `CLKSEL` 1 (best available clock).
const WAKE_AUTO_CLOCK: u8 = 0x01;
const I2C_IF_DIS: u8 = 0x10;
const ALL_AXES_ON: u8 = 0x00;
const RAW_DATA_0_RDY: u8 = 0x01;
/// Low-pass on (`FCHOICE` 1), `DLPFCFG` 0.
const DLPF_0: u8 = 0x01;
/// 100 ms: the datasheets' maximum start-up time for register access.
pub const RESET_DELAY_NS: u32 = 100_000_000;
/// After the wake, before any other register is written: writes made at
/// once were lost on the Gemstone O1's ICM-20948 (2026-12-09: the bank-2
/// ranges read back at their reset value 0x01). The compass start on the
/// same chip waits as long (`mag::icm20948_ak09916`), as PX4 does.
pub const WAKE_DELAY_NS: u32 = 20_000_000;

/// 16.4 LSB per °/s at ±2000 °/s (both datasheets).
const GYRO_RPS_PER_LSB: f32 = core::f32::consts::PI / 180.0 / 16.4;
/// 2048 LSB per g at ±16 g (both datasheets).
const ACCEL_MPS2_PER_LSB: f32 = 9.806_65 / 2048.0;
/// Temperature: raw / 333.87 + 21 °C (room-temperature offset 0).
const TEMP_LSB_PER_C: f32 = 333.87;
const TEMP_OFFSET_C: f32 = 21.0;

/// What differs between the chips that share this map.
pub struct Chip {
    /// Expected `WHO_AM_I`.
    pub who_am_i: u8,
    /// `GYRO_FS_SEL` code of ±2000 °/s.
    pub gyro_fs_2000dps: u8,
    /// `ACCEL_FS_SEL` code of ±16 g.
    pub accel_fs_16g: u8,
}

impl Chip {
    fn gyro_config(&self) -> u8 {
        (self.gyro_fs_2000dps << 1) | DLPF_0
    }

    fn accel_config(&self) -> u8 {
        (self.accel_fs_16g << 1) | DLPF_0
    }
}

/// The shared driver; each chip's module wraps it with its [`Chip`].
pub struct Core<B> {
    bus: B,
    sensor: SensorId,
    chip: &'static Chip,
    ready: bool,
}

impl<B: SpiDevice> Core<B> {
    /// Creates the driver; does not touch the bus.
    pub fn new(bus: B, sensor: SensorId, chip: &'static Chip) -> Self {
        Self {
            bus,
            sensor,
            chip,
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

    /// Reset, identity, configuration, read-back of the ranges.
    ///
    /// # Errors
    /// Bus error, identity mismatch, or a range register that did not
    /// keep its value.
    pub fn init(&mut self) -> Result<(), DriverError> {
        self.ready = false;
        self.write_reg(REG_BANK_SEL, BANK0)?;
        self.write_reg(PWR_MGMT_1, DEVICE_RESET)?;
        self.bus
            .transaction(&mut [Operation::DelayNs(RESET_DELAY_NS)])
            .map_err(DriverError::spi)?;
        let mut id = [0u8];
        self.read_regs(WHO_AM_I, &mut id)?;
        if id[0] != self.chip.who_am_i {
            return Err(DriverError::WhoAmI {
                expected: self.chip.who_am_i,
                got: id[0],
            });
        }
        self.write_reg(PWR_MGMT_1, WAKE_AUTO_CLOCK)?;
        self.bus
            .transaction(&mut [Operation::DelayNs(WAKE_DELAY_NS)])
            .map_err(DriverError::spi)?;
        self.write_reg(USER_CTRL, I2C_IF_DIS)?;
        self.write_reg(PWR_MGMT_2, ALL_AXES_ON)?;
        self.write_reg(INT_ENABLE_1, RAW_DATA_0_RDY)?;
        self.write_reg(REG_BANK_SEL, BANK2)?;
        let (gyro, accel) = (self.chip.gyro_config(), self.chip.accel_config());
        self.write_reg(GYRO_SMPLRT_DIV, 0)?;
        self.write_reg(GYRO_CONFIG_1, gyro)?;
        self.write_reg(ACCEL_SMPLRT_DIV_1, 0)?;
        self.write_reg(ACCEL_SMPLRT_DIV_2, 0)?;
        self.write_reg(ACCEL_CONFIG, accel)?;
        let kept = self
            .expect(GYRO_CONFIG_1, gyro)
            .and_then(|()| self.expect(ACCEL_CONFIG, accel));
        // Back to bank 0 whatever the read-back said.
        self.write_reg(REG_BANK_SEL, BANK0)?;
        kept?;
        self.ready = true;
        Ok(())
    }

    /// One sample, if the chip has a new one.
    ///
    /// # Errors
    /// Bus error, `init` not done, or no new sample.
    #[inline(never)]
    pub fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError> {
        if !self.ready {
            return Err(DriverError::NotInitialized);
        }
        let mut status = [0u8];
        self.read_regs(INT_STATUS_1, &mut status)?;
        if status[0] & RAW_DATA_0_RDY == 0 {
            return Err(DriverError::DataNotReady);
        }
        let mut b = [0u8; 14];
        self.read_regs(ACCEL_XOUT_H, &mut b)?;
        if status[0] == 0xFF && super::stuck_high(&b) {
            return Err(DriverError::BusStuckHigh);
        }
        let raw = |i: usize| i16::from_be_bytes([b[2 * i], b[2 * i + 1]]);
        let f = |i: usize| f32::from(raw(i));
        Ok(ImuSample {
            t,
            id: self.sensor,
            accel_mps2: Vec3::new(f(0), f(1), f(2)) * ACCEL_MPS2_PER_LSB,
            gyro_rps: Vec3::new(f(3), f(4), f(5)) * GYRO_RPS_PER_LSB,
            temp_c: f(6) / TEMP_LSB_PER_C + TEMP_OFFSET_C,
            gyro_clipped: super::clipped([raw(3), raw(4), raw(5)]),
            accel_clipped: super::clipped([raw(0), raw(1), raw(2)]),
        })
    }

    /// The configured capabilities.
    pub fn caps(&self) -> ImuCaps {
        ImuCaps {
            sample_rate_hz: 1125.0,
            gyro_range_rps: 2000.0 * core::f32::consts::PI / 180.0,
            accel_range_mps2: 16.0 * 9.806_65,
            internal_lpf_hz: 196.6,
        }
    }
}
