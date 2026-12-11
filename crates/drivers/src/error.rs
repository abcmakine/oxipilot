// SPDX-License-Identifier: BSD-3-Clause
//! Driver errors and the bus handle.

use oxi_hal::i2c;
use oxi_hal::spi;

/// The common error type of all drivers.
///
/// The bus error type is not generic: an `embedded-hal` error is reduced to its
/// own [`ErrorKind`](spi::ErrorKind). So the enum dispatch returns a single
/// error type and the error can be carried to the log/GCS.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DriverError {
    /// The SPI operation failed.
    Spi(spi::ErrorKind),
    /// The I2C operation failed.
    I2c(i2c::ErrorKind),
    /// The identity register did not return the expected value: wrong sensor,
    /// not connected or the bus is faulty.
    WhoAmI {
        /// Expected.
        expected: u8,
        /// Read.
        got: u8,
    },
    /// `read()` was called before `init()` completed successfully.
    NotInitialized,
    /// A configuration register did not keep the value written to it.
    ConfigNotKept {
        /// Register address.
        reg: u8,
        /// Value read back.
        got: u8,
    },
    /// The new sample is not ready yet; not an error, try again in the next cycle.
    DataNotReady,
    /// The id is not in the manifest.
    UnknownDriver,
    /// The id is in the manifest but is not compiled into this binary (tier filter).
    NotCompiled,
    /// The driver expects another bus kind (an SPI/I2C mix-up in the board definition).
    BusMismatch,
    /// An address or length outside the chip (a storage chip).
    OutOfRange,
    /// Every byte of a status or data read was `0xFF`: what an SPI read
    /// returns when MISO is stuck high (a broken line, a chip without
    /// power). Not a sample: the bus counts as failed for this read.
    BusStuckHigh,
}

impl DriverError {
    /// Converts an SPI error to a driver error.
    pub fn spi<E: spi::Error>(e: E) -> Self {
        Self::Spi(e.kind())
    }

    /// Converts an I2C error to a driver error.
    pub fn i2c<E: i2c::Error>(e: E) -> Self {
        Self::I2c(e.kind())
    }
}

/// The bus given to the driver factory (`create()`).
///
/// The platform layer builds the bus in the board definition and wraps it
/// here; the manifest knows which driver wants which bus.
pub enum BusHandle<S, I> {
    /// An SPI device whose chip-select is managed.
    Spi(S),
    /// An I2C bus and the 7-bit device address.
    I2c(I, u8),
}
