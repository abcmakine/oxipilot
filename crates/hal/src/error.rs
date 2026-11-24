// SPDX-License-Identifier: BSD-3-Clause
//! The common error classification for this crate's own traits.
//!
//! Each implementation carries its own error type; the upper layers decide by
//! looking only at [`ErrorKind`] (retry, disable the sensor, switch to
//! failsafe). The same pattern as `embedded-hal` 1.0.

/// Error class.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[non_exhaustive]
pub enum ErrorKind {
    /// The operation did not complete in time.
    Timeout,
    /// The peripheral is busy; it can be retried later.
    Busy,
    /// Address, length or channel is out of range.
    OutOfBounds,
    /// An alignment requirement was not met (e.g. an erase block boundary).
    Misaligned,
    /// A precondition was not met (e.g. writing to an unerased flash area).
    InvalidState,
    /// This MCU or configuration does not support the requested operation.
    Unsupported,
    /// Hardware fault (bus error, CRC, parity).
    Hardware,
    /// Other.
    Other,
}

/// The common interface for error types.
pub trait Error: core::fmt::Debug {
    /// The class of the error.
    fn kind(&self) -> ErrorKind;
}

impl Error for ErrorKind {
    fn kind(&self) -> ErrorKind {
        *self
    }
}

impl Error for core::convert::Infallible {
    fn kind(&self) -> ErrorKind {
        match *self {}
    }
}
