// SPDX-License-Identifier: BSD-3-Clause
//! STM32H7 SPI (v4 IP). **BC7d stub** (ADR-0033): the F4 module's public
//! surface, so the firmware type-checks for the H7; no register is
//! touched. Every bus refuses to start ([`BusError::BadInstance`]), so no
//! SPI sensor is found.

use core::convert::Infallible;

use oxi_board::image::Bus;
use oxi_hal::spi::{ErrorType, Operation, SpiDevice};

use crate::gpio::Pin;

/// Why a bus could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BusError {
    /// No SPI driver yet (BC7d), or an instance this MCU does not have.
    BadInstance,
    /// A pin of the bus is missing in the image.
    MissingPin,
}

/// An SPI peripheral with its pins configured.
#[derive(Clone, Copy)]
pub struct SpiBus {
    _private: (),
}

impl SpiBus {
    /// BC7d stub: always [`BusError::BadInstance`].
    ///
    /// # Errors
    /// Always, until BC7d.
    pub fn init(_bus: &Bus) -> Result<Self, BusError> {
        Err(BusError::BadInstance)
    }

    /// BC7d stub: always [`BusError::BadInstance`].
    ///
    /// # Errors
    /// Always, until BC7d.
    pub fn init_max_hz(_bus: &Bus, _max_hz: u32) -> Result<(Self, u32), BusError> {
        Err(BusError::BadInstance)
    }

    /// A device on this bus with chip select `cs` (never reached: no bus
    /// starts).
    #[must_use]
    pub fn device(self, cs: Pin) -> SpiDev {
        SpiDev {
            _bus: self,
            _cs: cs,
        }
    }
}

/// One chip on an [`SpiBus`].
pub struct SpiDev {
    _bus: SpiBus,
    _cs: Pin,
}

impl ErrorType for SpiDev {
    type Error = Infallible;
}

impl SpiDevice for SpiDev {
    /// BC7d stub: reads zeros, writes nothing.
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), Infallible> {
        for op in ops {
            match op {
                Operation::Read(r) | Operation::TransferInPlace(r) => r.fill(0),
                Operation::Transfer(r, _) => r.fill(0),
                Operation::Write(_) | Operation::DelayNs(_) => {}
            }
        }
        Ok(())
    }
}
