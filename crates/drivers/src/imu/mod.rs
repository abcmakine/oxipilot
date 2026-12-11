// SPDX-License-Identifier: BSD-3-Clause
//! The IMU driver contract.

use core_types::{ImuSample, Timestamp};

use crate::DriverError;

pub mod adis16xxx;
pub mod bmi088;
pub mod icm20602;
pub mod icm20649;
pub mod icm206xx;
pub mod icm20948;
pub mod icm42670p;
pub mod icm42688p;
pub mod icm426xx;
pub mod icm45686;
pub mod icm_bank_map;
pub mod lsm6dsv;
pub mod lsm9ds1;
#[cfg(any(test, feature = "mock"))]
pub mod mock;
pub mod mpu6000;
pub mod mpu6500;
pub mod mpu9250;
pub mod mpu_map;

/// Raw count at or beyond which a signed 16-bit axis (gyro or
/// accelerometer) counts as clipped: 99.9 % of the converter's limit. A
/// clipped axis reads the limit itself (32767 or -32768); the margin also
/// covers parts that use the lowest bit for something else (PX4's driver
/// library uses the same 0.999 of its range for its clip counters, for the
/// gyro and the accelerometer alike).
pub const CLIP_COUNTS: u16 = 32_734;

/// Whether any of a 16-bit sensor's three raw axes is at its full scale
/// ([`CLIP_COUNTS`]): the driver's `ImuSample::gyro_clipped` from the gyro
/// words, `ImuSample::accel_clipped` (HL2) from the accelerometer words.
#[must_use]
pub fn clipped(raw: [i16; 3]) -> bool {
    raw.iter().any(|r| r.unsigned_abs() >= CLIP_COUNTS)
}

/// Whether every byte of a read is `0xFF`, the pattern of an SPI line
/// whose MISO is stuck high. A status register then shows its data-ready
/// bit set and every data word reads -1, which would pass as a sample of a
/// sensor in free fall at rest: a driver returns
/// [`DriverError::BusStuckHigh`] instead, so the read counts as an IMU
/// error and no sample reaches the step (the step's silent-IMU detection
/// takes over). A real sample is never all ones: the accelerometer reads
/// gravity.
#[must_use]
pub fn stuck_high(bytes: &[u8]) -> bool {
    bytes.iter().all(|&b| b == 0xFF)
}

/// The capabilities of an IMU: the estimator and the filter tuning are set according to them.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ImuCaps {
    /// Configured output data rate, Hz.
    pub sample_rate_hz: f32,
    /// Gyroscope full scale, rad/s (± this value).
    pub gyro_range_rps: f32,
    /// Accelerometer full scale, m/s² (± this value).
    pub accel_range_mps2: f32,
    /// Cutoff of the in-sensor low-pass filter, Hz; `0.0` = none/unknown.
    pub internal_lpf_hz: f32,
}

/// The IMU driver.
///
/// The driver holds its bus itself (an SPI device or an I2C bus + address); the
/// chip-select management of a shared bus is inside `SpiDevice`, in the
/// platform layer. Time is an argument: the driver does not read a clock, the
/// timestamp of the sample goes into `read`.
pub trait Imu {
    /// Recognizes the sensor (identity register) and configures it.
    ///
    /// # Errors
    /// Bus error or identity mismatch.
    fn init(&mut self) -> Result<(), DriverError>;

    /// Reads the latest sample; `t` is stamped on the sample.
    ///
    /// # Errors
    /// Bus error, `init` not having been done, or no data being ready.
    fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError>;

    /// The configured capabilities.
    fn caps(&self) -> ImuCaps;
}
