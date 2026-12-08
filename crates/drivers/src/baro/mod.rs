// SPDX-License-Identifier: BSD-3-Clause
//! Barometer driver contract.

use core_types::{BaroSample, SensorId, Timestamp};

use crate::{BusHandle, DriverError};

pub mod bmp280;
pub mod bmp388;
pub mod bmp581;
pub mod dps310;
pub mod icp101xx;
pub mod icp201xx;
pub mod lps;
pub mod lps22df;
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

/// Finds which of the board file's barometer `candidates` (its `type`, then
/// its `alternatives`: a maker that ships different chips by batch) sits on
/// `bus`. On I2C every candidate at the handle's address in order, then
/// every one at that address with its low bit flipped (the strap pin's
/// other choice, the only other address of the DPS310, BMP280, BMP388,
/// MS5611, SPL06 and BMP581); on SPI every candidate once. The first whose
/// `init` succeeds (identity register, then configuration) wins. A
/// candidate not compiled in, or an empty name, is skipped. On failure the
/// bus comes back with the address it was given (a chip still booting
/// fails too: the caller tries again later).
///
/// # Errors
/// No candidate answered; the bus comes back.
pub fn probe<S: oxi_hal::spi::SpiDevice, I: oxi_hal::i2c::I2c>(
    bus: BusHandle<S, I>,
    candidates: &[&str],
    sensor: SensorId,
) -> Result<crate::BaroDevice<S, I>, BusHandle<S, I>> {
    let passes = match &bus {
        BusHandle::I2c(_, a) => [Some(*a), Some(*a ^ 1)],
        BusHandle::Spi(_) => [None, None],
    };
    let mut bus = bus;
    for (pass, at) in passes.into_iter().enumerate() {
        if pass > 0 && at.is_none() {
            break;
        }
        for &id in candidates.iter().filter(|id| !id.is_empty()) {
            let handle = match (bus, at) {
                (BusHandle::I2c(b, _), Some(a)) => BusHandle::I2c(b, a),
                (h, _) => h,
            };
            bus = match crate::BaroDevice::create(id, handle, sensor) {
                Ok(mut d) => {
                    if d.init().is_ok() {
                        return Ok(d);
                    }
                    d.release(at.unwrap_or(0))
                }
                Err((_, h)) => h,
            };
        }
    }
    // The address the caller gave.
    Err(match (bus, passes[0]) {
        (BusHandle::I2c(b, _), Some(a)) => BusHandle::I2c(b, a),
        (h, _) => h,
    })
}

/// Sign-extends the low `bits` of `raw` (two's complement).
pub(crate) fn sign_extend(raw: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    #[allow(clippy::cast_possible_wrap, reason = "intentional reinterpretation")]
    let v = (raw << shift) as i32;
    v >> shift
}

#[cfg(test)]
mod tests;
