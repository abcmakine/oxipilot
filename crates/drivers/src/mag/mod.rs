// SPDX-License-Identifier: BSD-3-Clause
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

pub mod ak09916;
pub mod ak09940a;
pub mod ak8963;
pub mod bmm150;
pub mod hmc5883l;
pub mod icm20948_ak09916;
pub mod iis2mdc;
pub mod ist8308;
pub mod ist8310;
pub mod lis3mdl;
pub mod mmc5983ma;
pub mod qmc5883l;
pub mod qmc5883p;
pub mod rm3100;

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

/// The addresses [`probe`] tries for `id`, its usual one first; empty for
/// an id that is not compiled into this binary (tier filter).
#[must_use]
pub fn addresses(id: &str) -> &'static [u8] {
    match id {
        "qmc5883l" => &[qmc5883l::ADDRESS],
        "ist8310" => &ist8310::ADDRESSES,
        #[cfg(feature = "tier1")]
        "lis3mdl" => &lis3mdl::ADDRESSES,
        #[cfg(feature = "tier1")]
        "hmc5883l" => &[hmc5883l::ADDRESS],
        #[cfg(feature = "tier1")]
        "ak09916" => &[ak09916::ADDRESS],
        #[cfg(feature = "tier1")]
        "rm3100" => &rm3100::ADDRESSES,
        #[cfg(feature = "tier1")]
        "ak09940a" => &[ak09940a::ADDRESS],
        #[cfg(feature = "tier1")]
        "ak8963" => &[ak8963::ADDRESS],
        #[cfg(feature = "tier1")]
        "ist8308" => &[ist8308::ADDRESS],
        #[cfg(feature = "tier1")]
        "qmc5883p" => &[qmc5883p::ADDRESS],
        #[cfg(feature = "tier1")]
        "iis2mdc" => &[iis2mdc::ADDRESS],
        #[cfg(feature = "tier1")]
        "lsm303agr" => &[iis2mdc::ADDRESS],
        #[cfg(feature = "tier1")]
        "mmc5983ma" => &[mmc5983ma::ADDRESS],
        #[cfg(feature = "tier1")]
        "bmm150" => &bmm150::ADDRESSES,
        _ => &[],
    }
}

/// The ids [`probe`] tries after the board's choice, in order.
#[cfg(feature = "tier0")]
const PROBE_ORDER: &[&str] = &[
    "qmc5883l",
    "ist8310",
    #[cfg(feature = "tier1")]
    "lis3mdl",
    #[cfg(feature = "tier1")]
    "hmc5883l",
    #[cfg(feature = "tier1")]
    "ak09916",
    #[cfg(feature = "tier1")]
    "rm3100",
    // After the AK09916 and the AK09940A: the AK8963 has only the company
    // code to check, which they give too.
    #[cfg(feature = "tier1")]
    "ak09940a",
    #[cfg(feature = "tier1")]
    "ak8963",
    #[cfg(feature = "tier1")]
    "ist8308",
    #[cfg(feature = "tier1")]
    "qmc5883p",
    #[cfg(feature = "tier1")]
    "iis2mdc",
    #[cfg(feature = "tier1")]
    "mmc5983ma",
    #[cfg(feature = "tier1")]
    "bmm150",
];

/// Room for every (id, address) pair [`probe`] can try.
#[cfg(all(feature = "tier0", not(feature = "tier1")))]
const MAX_TRIES: usize = 4;
#[cfg(feature = "tier1")]
const MAX_TRIES: usize = 32;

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
    use crate::MagDevice as M;
    let mut tries: [(&str, u8); MAX_TRIES] = [("", 0); MAX_TRIES];
    let mut n = 0;
    if !addresses(preferred).is_empty() {
        tries[0] = (preferred, preferred_addr);
        n = 1;
    }
    for &id in PROBE_ORDER {
        for &a in addresses(id) {
            if n < tries.len() && !tries[..n].contains(&(id, a)) {
                tries[n] = (id, a);
                n += 1;
            }
        }
    }
    // One arm per driver: create, identify, hand the bus back on failure.
    macro_rules! attempt {
        ($bus:ident, $addr:ident, $module:ident, $variant:ident) => {{
            let mut d = $module::Driver::new($bus, $addr, sensor);
            if d.init().is_ok() {
                return Ok((M::$variant(d), $addr));
            }
            d.release()
        }};
    }
    for &(id, addr) in &tries[..n] {
        bus = match id {
            "qmc5883l" => attempt!(bus, addr, qmc5883l, Qmc5883l),
            #[cfg(feature = "tier1")]
            "lis3mdl" => attempt!(bus, addr, lis3mdl, Lis3mdl),
            #[cfg(feature = "tier1")]
            "hmc5883l" => attempt!(bus, addr, hmc5883l, Hmc5883l),
            #[cfg(feature = "tier1")]
            "ak09916" => attempt!(bus, addr, ak09916, Ak09916),
            #[cfg(feature = "tier1")]
            "rm3100" => attempt!(bus, addr, rm3100, Rm3100),
            #[cfg(feature = "tier1")]
            "ak09940a" => attempt!(bus, addr, ak09940a, Ak09940a),
            #[cfg(feature = "tier1")]
            "ak8963" => attempt!(bus, addr, ak8963, Ak8963),
            #[cfg(feature = "tier1")]
            "ist8308" => attempt!(bus, addr, ist8308, Ist8308),
            #[cfg(feature = "tier1")]
            "qmc5883p" => attempt!(bus, addr, qmc5883p, Qmc5883p),
            #[cfg(feature = "tier1")]
            "iis2mdc" => attempt!(bus, addr, iis2mdc, Iis2mdc),
            #[cfg(feature = "tier1")]
            "lsm303agr" => attempt!(bus, addr, iis2mdc, Lsm303agr),
            #[cfg(feature = "tier1")]
            "mmc5983ma" => attempt!(bus, addr, mmc5983ma, Mmc5983ma),
            #[cfg(feature = "tier1")]
            "bmm150" => attempt!(bus, addr, bmm150, Bmm150),
            _ => attempt!(bus, addr, ist8310, Ist8310),
        };
    }
    Err(bus)
}

#[cfg(test)]
mod tests;
