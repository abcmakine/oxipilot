// SPDX-License-Identifier: BSD-3-Clause
//! I2C of the K3 family (ADR-0059): an OMAP I2C controller, blocking, with
//! the STM32 `i2c` module's surface ([`I2cBus::init`] from the board
//! image's bus, 400 kHz).
//!
//! embassy-k3's blocking `I2c` implements the embedded-hal 1.0 `I2c` trait
//! the drivers take (ADR-0059 Decision 4); [`I2cBus`] forwards to it. Its
//! waits are bounded (a stuck bus is a timeout). Off the control loop (an
//! external compass on the header's MCU_I2C0) is where it is used.

use embassy_k3::i2c::{Config, Error, I2c};
use embassy_k3::mode::Blocking;
use embassy_k3::peripherals::{I2C0, I2C1, I2C2, I2C3, I2C4, MCU_I2C0};
use oxi_board::image::{Bus, BusKind};
use oxi_hal::i2c::{ErrorType, I2c as HalI2c, Operation};

use crate::gpio::{Dir, Pin};

/// The bus clock (the STM32's).
const BUS_HZ: u32 = 400_000;

/// Why the bus could not be set up.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cSetupError {
    /// Not an I2C bus, or a controller this MCU does not have or could not
    /// power.
    BadInstance,
    /// A pin code is not a pin.
    MissingPin,
}

/// A started I2C controller.
pub struct I2cBus {
    i2c: I2c<'static, Blocking>,
}

impl I2cBus {
    /// Powers the controller named by the image at 400 kHz and muxes its
    /// pads (inputs too: an I2C pad reads the line it drives).
    ///
    /// # Errors
    /// Wrong bus kind or controller, or an invalid pin code.
    pub fn init(bus: &Bus) -> Result<Self, I2cSetupError> {
        if bus.kind != BusKind::I2c {
            return Err(I2cSetupError::BadInstance);
        }
        let mut pins = [None; 2];
        for (slot, p) in pins.iter_mut().zip(&bus.pins) {
            *slot = Some((
                Pin::from_code(p.pin).ok_or(I2cSetupError::MissingPin)?,
                p.af,
            ));
        }
        let mut config = Config::default();
        config.frequency = BUS_HZ;
        // SAFETY: the board image gives each controller to one bus (the
        // board lint refuses two), and the firmware does not use
        // embassy-k3's peripheral singletons for I2C: this is the
        // controller's only owner.
        let i2c = unsafe {
            match bus.instance {
                0 => I2c::new_blocking(I2C0::steal(), config),
                1 => I2c::new_blocking(I2C1::steal(), config),
                2 => I2c::new_blocking(I2C2::steal(), config),
                3 => I2c::new_blocking(I2C3::steal(), config),
                4 => I2c::new_blocking(I2C4::steal(), config),
                5 => I2c::new_blocking(MCU_I2C0::steal(), config),
                _ => return Err(I2cSetupError::BadInstance),
            }
        }
        .map_err(|_| I2cSetupError::BadInstance)?;
        for (pin, af) in pins.into_iter().flatten() {
            pin.alternate(af, Dir::OutputReadBack);
        }
        Ok(Self { i2c })
    }
}

impl ErrorType for I2cBus {
    type Error = Error;
}

impl HalI2c for I2cBus {
    fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        self.i2c.transaction(addr, ops)
    }
}
