// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 I2C master (v2 IP). **BC7d stub** (ADR-0033): the F4 module's
//! public surface, so the firmware type-checks for the H7; no register is
//! touched. Every bus refuses to start ([`I2cSetupError::BadInstance`]),
//! so no I2C sensor is found.

use oxi_board::image::Bus;
use oxi_hal::i2c::{ErrorKind, ErrorType, I2c, NoAcknowledgeSource, Operation};

/// BC7d stub: nothing is shared (no bus starts).
pub fn share_with_interrupt(_instance: u8, _irq: u16) {}

/// I2C failure.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cError {
    /// The device did not acknowledge its address.
    NoAckAddress,
    /// The device did not acknowledge a data byte.
    NoAckData,
    /// Bus error or lost arbitration (another master, noise).
    Bus,
    /// A flag never came: the bus is stuck (SDA held low, no pull-ups).
    Timeout,
}

impl oxi_hal::i2c::Error for I2cError {
    fn kind(&self) -> ErrorKind {
        match self {
            Self::NoAckAddress => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Self::NoAckData => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Self::Bus => ErrorKind::Bus,
            Self::Timeout => ErrorKind::Other,
        }
    }
}

/// Why the bus could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cSetupError {
    /// No I2C driver yet (BC7d), or an instance this MCU does not have.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// An initialised I2C master.
pub struct I2cBus {
    _private: (),
}

impl I2cBus {
    /// BC7d stub: always [`I2cSetupError::BadInstance`].
    ///
    /// # Errors
    /// Always, until BC7d.
    pub fn init(_bus: &Bus) -> Result<Self, I2cSetupError> {
        Err(I2cSetupError::BadInstance)
    }
}

impl ErrorType for I2cBus {
    type Error = I2cError;
}

impl I2c for I2cBus {
    /// BC7d stub: never reached (no bus starts); a timeout.
    fn transaction(&mut self, _addr: u8, _ops: &mut [Operation<'_>]) -> Result<(), I2cError> {
        Err(I2cError::Timeout)
    }
}
