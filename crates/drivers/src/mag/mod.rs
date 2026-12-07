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
/// an id that is not compiled into this binary (the board file's choice,
/// ADR-0047 DM2: `cfg(oxi_driver = "...")` from the build script).
#[must_use]
pub fn addresses(id: &str) -> &'static [u8] {
    match id {
        #[cfg(oxi_driver = "qmc5883l")]
        "qmc5883l" => &[qmc5883l::ADDRESS],
        #[cfg(oxi_driver = "ist8310")]
        "ist8310" => &ist8310::ADDRESSES,
        #[cfg(oxi_driver = "lis3mdl")]
        "lis3mdl" => &lis3mdl::ADDRESSES,
        #[cfg(oxi_driver = "hmc5883l")]
        "hmc5883l" => &[hmc5883l::ADDRESS],
        #[cfg(oxi_driver = "ak09916")]
        "ak09916" => &[ak09916::ADDRESS],
        #[cfg(oxi_driver = "rm3100")]
        "rm3100" => &rm3100::ADDRESSES,
        #[cfg(oxi_driver = "ak09940a")]
        "ak09940a" => &[ak09940a::ADDRESS],
        #[cfg(oxi_driver = "ak8963")]
        "ak8963" => &[ak8963::ADDRESS],
        #[cfg(oxi_driver = "ist8308")]
        "ist8308" => &[ist8308::ADDRESS],
        #[cfg(oxi_driver = "qmc5883p")]
        "qmc5883p" => &[qmc5883p::ADDRESS],
        #[cfg(oxi_driver = "iis2mdc")]
        "iis2mdc" => &[iis2mdc::ADDRESS],
        #[cfg(oxi_driver = "lsm303agr")]
        "lsm303agr" => &[iis2mdc::ADDRESS],
        #[cfg(oxi_driver = "mmc5983ma")]
        "mmc5983ma" => &[mmc5983ma::ADDRESS],
        #[cfg(oxi_driver = "bmm150")]
        "bmm150" => &bmm150::ADDRESSES,
        _ => &[],
    }
}

/// The ids [`probe`] tries after the board's choice, in order; an id this
/// binary does not compile has no [`addresses`] and is skipped.
const PROBE_ORDER: &[&str] = &[
    "qmc5883l",
    "ist8310",
    "lis3mdl",
    "hmc5883l",
    "ak09916",
    "rm3100",
    // After the AK09916 and the AK09940A: the AK8963 has only the company
    // code to check, which they give too.
    "ak09940a",
    "ak8963",
    "ist8308",
    "qmc5883p",
    "iis2mdc",
    "mmc5983ma",
    "bmm150",
];

/// Finds a magnetometer on `bus`: the board file's choice first
/// (`preferred` id at `preferred_addr`), then every driver of this family
/// compiled into the binary at its usual addresses. Each candidate must
/// answer its identity register and accept its configuration. On failure
/// the bus is handed back.
///
/// # Errors
/// No chip answered; the bus comes back.
pub fn probe<S, B: I2c>(
    bus: B,
    preferred: &str,
    preferred_addr: u8,
    sensor: SensorId,
) -> Result<(crate::MagDevice<S, B>, u8), B> {
    let mut bus = bus;
    let first = (!addresses(preferred).is_empty()).then_some((preferred, preferred_addr));
    let rest = PROBE_ORDER
        .iter()
        .flat_map(|&id| addresses(id).iter().map(move |&a| (id, a)))
        .filter(|&t| Some(t) != first);
    for (id, addr) in first.into_iter().chain(rest) {
        bus = match attempt(bus, id, addr, sensor) {
            Ok(found) => return Ok((found, addr)),
            Err(b) => b,
        };
    }
    Err(bus)
}

/// Creates the driver `id` at `addr` and identifies the chip; on failure
/// the bus comes back (an id not compiled in hands it straight back).
#[allow(unused_variables, reason = "a board with no compass compiles no arm")]
fn attempt<S, B: I2c>(
    bus: B,
    id: &str,
    addr: u8,
    sensor: SensorId,
) -> Result<crate::MagDevice<S, B>, B> {
    // One arm per driver: create, identify, hand the bus back on failure.
    // Defined only when an arm below is compiled (the same ids), so a
    // board with no I2C compass carries no unused macro.
    #[cfg(any(
        oxi_driver = "qmc5883l",
        oxi_driver = "ist8310",
        oxi_driver = "lis3mdl",
        oxi_driver = "hmc5883l",
        oxi_driver = "ak09916",
        oxi_driver = "rm3100",
        oxi_driver = "ak09940a",
        oxi_driver = "ak8963",
        oxi_driver = "ist8308",
        oxi_driver = "qmc5883p",
        oxi_driver = "iis2mdc",
        oxi_driver = "lsm303agr",
        oxi_driver = "mmc5983ma",
        oxi_driver = "bmm150",
    ))]
    macro_rules! attempt {
        ($module:ident, $variant:ident) => {{
            let mut d = $module::Driver::new(bus, addr, sensor);
            if d.init().is_ok() {
                return Ok(crate::MagDevice::$variant(d));
            }
            Err(d.release())
        }};
    }
    match id {
        #[cfg(oxi_driver = "qmc5883l")]
        "qmc5883l" => attempt!(qmc5883l, Qmc5883l),
        #[cfg(oxi_driver = "ist8310")]
        "ist8310" => attempt!(ist8310, Ist8310),
        #[cfg(oxi_driver = "lis3mdl")]
        "lis3mdl" => attempt!(lis3mdl, Lis3mdl),
        #[cfg(oxi_driver = "hmc5883l")]
        "hmc5883l" => attempt!(hmc5883l, Hmc5883l),
        #[cfg(oxi_driver = "ak09916")]
        "ak09916" => attempt!(ak09916, Ak09916),
        #[cfg(oxi_driver = "rm3100")]
        "rm3100" => attempt!(rm3100, Rm3100),
        #[cfg(oxi_driver = "ak09940a")]
        "ak09940a" => attempt!(ak09940a, Ak09940a),
        #[cfg(oxi_driver = "ak8963")]
        "ak8963" => attempt!(ak8963, Ak8963),
        #[cfg(oxi_driver = "ist8308")]
        "ist8308" => attempt!(ist8308, Ist8308),
        #[cfg(oxi_driver = "qmc5883p")]
        "qmc5883p" => attempt!(qmc5883p, Qmc5883p),
        #[cfg(oxi_driver = "iis2mdc")]
        "iis2mdc" => attempt!(iis2mdc, Iis2mdc),
        #[cfg(oxi_driver = "lsm303agr")]
        "lsm303agr" => attempt!(iis2mdc, Lsm303agr),
        #[cfg(oxi_driver = "mmc5983ma")]
        "mmc5983ma" => attempt!(mmc5983ma, Mmc5983ma),
        #[cfg(oxi_driver = "bmm150")]
        "bmm150" => attempt!(bmm150, Bmm150),
        _ => Err(bus),
    }
}

#[cfg(test)]
mod tests;
