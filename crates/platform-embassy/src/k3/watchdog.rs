// SPDX-License-Identifier: BSD-3-Clause
//! Watchdog of the K3 family (ADR-0059 Decision 10): the core's RTI in
//! interrupt mode.
//!
//! The RTI's SoC-reset reaction is not used: it would reset Linux too. On
//! expiry embassy-k3 calls an FIQ callback, which cuts the motors through
//! their EPWM trip handles; it takes no lock and wakes no task. The
//! callback and the handles it reads are set up with the motors: todo(K2).

use embassy_k3::Peri;
use embassy_k3::peripherals::WDT;
use embassy_k3::watchdog::{Config, Error};
use oxi_hal::watchdog::Watchdog;

/// The time from one feed to expiry, as on the STM32 (`TIMEOUT_MS`).
pub const TIMEOUT_MS: u32 = 50;

/// The RTI watchdog, running once [`Rti::start`] returns.
pub struct Rti(embassy_k3::watchdog::Watchdog<'static>);

impl Rti {
    /// Configures the RTI with [`TIMEOUT_MS`] and `on_expire` (run in an
    /// FIQ: lock-free, no allocation, no waiting), and starts it.
    ///
    /// # Errors
    /// The RTI could not be powered or configured.
    pub fn start(peri: Peri<'static, WDT>, on_expire: fn()) -> Result<Self, Error> {
        let mut config = Config::default();
        config.timeout_us = TIMEOUT_MS * 1000;
        let mut w = embassy_k3::watchdog::Watchdog::new(peri, config, on_expire)?;
        w.unleash();
        Ok(Self(w))
    }

    /// How often the watchdog has expired since it started.
    #[must_use]
    pub fn expirations(&self) -> u32 {
        self.0.expirations()
    }
}

impl Watchdog for Rti {
    fn feed(&mut self) {
        self.0.pet();
    }
}
