// SPDX-License-Identifier: BSD-3-Clause
//! Serial port (UART + DMA).
//!
//! The data path is defined by the `embedded-io` 0.6 traits (`Read`, `Write`,
//! `ReadReady`); this crate only adds the configuration that `embedded-io`
//! does not have. GNSS, telemetry (MAVLink), RC (SBUS/CRSF) and the UAS
//! traffic management link use this surface — all of them are on the async
//! I/O path, not in the control loop (ADR-0002).

pub use embedded_io::{ErrorType, Read, ReadReady, Write};

use crate::error::Error;

/// Serial port configuration.
///
/// The error type is named `ConfigError` so that it does not clash with
/// `Error` in `embedded_io::ErrorType`.
pub trait SerialConfig {
    /// Configuration error.
    type ConfigError: Error;

    /// Changes the baud rate.
    ///
    /// GNSS receivers start at a low rate at power-up and are switched to a
    /// high rate; so it must be changeable at run time. If the requested rate
    /// cannot be produced by the hardware with enough accuracy (2%),
    /// `Unsupported` is returned; it is not silently rounded to a nearby value.
    fn set_baud(&mut self, baud: u32) -> Result<(), Self::ConfigError>;

    /// The current baud rate.
    fn baud(&self) -> u32;
}

/// The full serial port surface: data path + configuration.
///
/// It is not implemented separately; every type that provides the three
/// traits is automatically a `SerialPort`.
pub trait SerialPort: Read + Write + SerialConfig {}

impl<T: Read + Write + SerialConfig> SerialPort for T {}
