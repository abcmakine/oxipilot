// SPDX-License-Identifier: GPL-3.0-or-later
//! Magnetometer driver contract and the external-bus probe.
//!
//! A driver reports the field in **the chip's own axes** (as its data
//! registers give them), in Gauss. The mounting rotation, board file or
//! `MAG_ROT`, is applied by the platform with the same code table as the
//! IMU's (`oxi_board::image::mount_rotation`, then forward-left-up to
//! FRD), so a rotation name means what Betaflight's `align_mag` of the same
//! name means for the same chip.
//!
//! Compass chips usually sit in the GNSS module, on an I2C bus the board
//! brings out, and modules differ: the board file names the chip it
//! expects, and [`probe`] tries that one first and every other driver of
//! this family after it, at each chip's usual addresses.

use core_types::{MagSample, SensorId, Timestamp};
use oxi_hal::i2c::I2c;

use crate::DriverError;

pub mod ist8310;
pub mod qmc5883l;

/// What a magnetometer is configured to deliver.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagCaps {
    /// Configured output rate, Hz.
    pub sample_rate_hz: f32,
    /// Largest field the configured range measures, Gauss.
    pub range_gauss: f32,
}

/// Magnetometer driver.
///
/// Same shape as [`Baro`](crate::Baro): the driver owns its bus, never
/// reads a clock, and the sample timestamp is an argument of `read`.
pub trait Mag {
    /// Identifies the chip and starts measuring.
    ///
    /// # Errors
    /// Bus error (no chip at the address) or an identity mismatch.
    fn init(&mut self) -> Result<(), DriverError>;

    /// Reads the latest measurement in the chip's axes, stamped with `t`.
    ///
    /// # Errors
    /// Bus error, `init` not done, no new measurement yet
    /// ([`DriverError::DataNotReady`]), or a saturated reading (also
    /// `DataNotReady`: the sample is dropped, never clipped).
    fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError>;

    /// Configured capabilities.
    fn caps(&self) -> MagCaps;
}

/// Little-endian signed 16-bit value at `b[i]`.
pub(crate) fn le_i16(b: &[u8], i: usize) -> f32 {
    match (b.get(i), b.get(i + 1)) {
        (Some(&lo), Some(&hi)) => f32::from(i16::from_le_bytes([lo, hi])),
        _ => 0.0,
    }
}

/// The addresses [`probe`] tries for `id`, its usual one first.
#[must_use]
pub fn addresses(id: &str) -> &'static [u8] {
    match id {
        "qmc5883l" => &[qmc5883l::ADDRESS],
        "ist8310" => &ist8310::ADDRESSES,
        _ => &[],
    }
}

/// Finds a magnetometer on `bus`: the board file's choice first
/// (`preferred` id at `preferred_addr`), then every driver of this family
/// at its usual addresses. Each candidate must answer its identity
/// register and accept its configuration. On failure the bus is handed
/// back.
///
/// # Errors
/// No chip answered; the bus comes back.
#[cfg(feature = "tier0")]
pub fn probe<S, B: I2c>(
    bus: B,
    preferred: &str,
    preferred_addr: u8,
    sensor: SensorId,
) -> Result<(crate::MagDevice<S, B>, u8), B> {
    let mut bus = bus;
    let mut tries: [(&str, u8); 4] = [("", 0); 4];
    let mut n = 0;
    if !addresses(preferred).is_empty() {
        tries[0] = (preferred, preferred_addr);
        n = 1;
    }
    for id in ["qmc5883l", "ist8310"] {
        for &a in addresses(id) {
            if n < tries.len() && !tries[..n].contains(&(id, a)) {
                tries[n] = (id, a);
                n += 1;
            }
        }
    }
    for &(id, addr) in &tries[..n] {
        bus = match id {
            "qmc5883l" => {
                let mut d = qmc5883l::Driver::new(bus, addr, sensor);
                if d.init().is_ok() {
                    return Ok((crate::MagDevice::Qmc5883l(d), addr));
                }
                d.release()
            }
            _ => {
                let mut d = ist8310::Driver::new(bus, addr, sensor);
                if d.init().is_ok() {
                    return Ok((crate::MagDevice::Ist8310(d), addr));
                }
                d.release()
            }
        };
    }
    Err(bus)
}

#[cfg(test)]
mod tests;
