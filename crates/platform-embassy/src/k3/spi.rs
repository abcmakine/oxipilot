// SPDX-License-Identifier: BSD-3-Clause
//! SPI of the K3 family (ADR-0059): an McSPI controller, blocking, with
//! the controller's own chip-select lines.
//!
//! The sensor drivers take an embedded-hal 1.0 `SpiDevice` (ADR-0059
//! Decision 4), the same trait as on the STM32: [`SpiDev`] gives one per
//! chip select over a shared [`SpiBus`]. The control loop reads the sensors
//! with blocking transfers (ADR-0059 Decision 6), so the bus is blocking.
//!
//! Stage K1 has the bus and the device. Which controller, chip selects and
//! clocks a board uses comes from its image: todo(K3), with the sensors.

use core::cell::RefCell;

use embassy_k3::Peri;
use embassy_k3::spi::{Blocking, Config, DeviceConfig, Error, Instance, Spi};
use embedded_hal::spi::{ErrorType, Operation, SpiDevice};

/// One McSPI controller in blocking mode.
pub struct SpiBus {
    spi: Spi<'static, Blocking>,
}

impl SpiBus {
    /// Powers controller `peri` and configures it (data line directions).
    ///
    /// # Errors
    /// The controller could not be powered.
    pub fn new<T: Instance>(peri: Peri<'static, T>, config: Config) -> Result<Self, Error> {
        Ok(Self {
            spi: Spi::new_blocking(peri, config)?,
        })
    }

    /// The controller's functional clock, Hz (the ceiling of a device's
    /// clock).
    #[must_use]
    pub fn fclk(&self) -> u32 {
        self.spi.fclk()
    }
}

/// One chip select of a shared [`SpiBus`].
pub struct SpiDev<'a> {
    bus: &'a RefCell<SpiBus>,
    cs: u8,
    config: DeviceConfig,
}

impl<'a> SpiDev<'a> {
    /// The device on chip select `cs` (0..=3), clocked as `config` says.
    #[must_use]
    pub fn new(bus: &'a RefCell<SpiBus>, cs: u8, config: DeviceConfig) -> Self {
        Self { bus, cs, config }
    }

    /// Changes the device's clock or mode (a slow clock while a chip is set
    /// up, the fast one for reads).
    pub fn set_config(&mut self, config: DeviceConfig) {
        self.config = config;
    }
}

impl ErrorType for SpiDev<'_> {
    type Error = Error;
}

impl SpiDevice for SpiDev<'_> {
    fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Error> {
        // A bus already borrowed is a second user in the same context: a
        // timeout, not a panic (the core's no-panic rule holds here too).
        let Ok(mut bus) = self.bus.try_borrow_mut() else {
            return Err(Error::Timeout);
        };
        bus.spi
            .blocking_transaction(self.cs, &self.config, operations)
    }
}
