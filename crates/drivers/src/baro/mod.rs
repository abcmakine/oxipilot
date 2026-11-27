// SPDX-License-Identifier: BSD-3-Clause
//! Barometer driver contract.

use core_types::{BaroSample, Timestamp};

use crate::DriverError;

pub mod bmp280;
pub mod bmp388;
pub mod bmp581;
pub mod dps310;
pub mod icp101xx;
pub mod icp201xx;
pub mod lps;
pub mod mpl3115a2;
pub mod ms5611;
pub mod ms5611_spi;
pub mod ms5837;
pub mod spl;

/// What a barometer is configured to deliver.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BaroCaps {
    /// Configured pressure output rate, Hz.
    pub sample_rate_hz: f32,
}

/// Barometer driver.
///
/// Same shape as [`Imu`](crate::Imu): the driver owns its bus, never reads a
/// clock, and the sample timestamp is an argument of `read`.
pub trait Baro {
    /// Identifies (chip id register), reads calibration and starts
    /// continuous measurement.
    ///
    /// # Errors
    /// Bus error, id mismatch, or [`DriverError::DataNotReady`] while the
    /// chip is still booting (call `init` again on a later cycle).
    fn init(&mut self) -> Result<(), DriverError>;

    /// Reads and compensates the latest measurement, stamped with `t`.
    ///
    /// # Errors
    /// Bus error, `init` not done, or no new measurement yet.
    fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError>;

    /// Configured capabilities.
    fn caps(&self) -> BaroCaps;
}

/// Sign-extends the low `bits` of `raw` (two's complement).
pub(crate) fn sign_extend(raw: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    #[allow(clippy::cast_possible_wrap, reason = "intentional reinterpretation")]
    let v = (raw << shift) as i32;
    v >> shift
}
