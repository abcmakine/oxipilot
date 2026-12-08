// SPDX-License-Identifier: BSD-3-Clause
//! I2C of the K3 family (ADR-0059): an OMAP I2C controller, blocking.
//!
//! embassy-k3's blocking `I2c` implements embedded-hal 1.0 `I2c` itself,
//! the trait the drivers take (ADR-0059 Decision 4), so this module only
//! names it and powers it up. Off the control loop (an external compass
//! on the header's MCU_I2C0) is where it is used: todo(K3).

use embassy_k3::Peri;
use embassy_k3::i2c::{Config, Error, I2c, Instance};
use embassy_k3::mode::Blocking;

/// One I2C controller in blocking mode.
pub type I2cBus = I2c<'static, Blocking>;

/// Powers controller `peri` at `hz` (at most 400 kHz).
///
/// # Errors
/// The controller could not be powered.
pub fn init<T: Instance>(peri: Peri<'static, T>, hz: u32) -> Result<I2cBus, Error> {
    let mut config = Config::default();
    config.frequency = hz;
    I2c::new_blocking(peri, config)
}
