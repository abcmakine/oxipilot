// SPDX-License-Identifier: BSD-3-Clause
//! Watchdog of the K3 family (ADR-0059 Decision 10): the core's RTI in
//! interrupt mode.
//!
//! The RTI's SoC-reset reaction is not used: it would reset Linux too. On
//! expiry embassy-k3 calls an FIQ callback, [`crate::pwm::stop_all`], which
//! forces every motor output low through its EPWM trip handle; it takes no
//! lock and wakes no task. The trip holds until the arming path releases
//! it (`pwm::release_trips`). The core is not restarted: Linux does that
//! through remoteproc.

use embassy_k3::peripherals::WDT;
use embassy_k3::watchdog::Config;
use oxi_hal::watchdog::Watchdog;

/// The time from one feed to expiry, as on the STM32 (`TIMEOUT_MS`).
pub const TIMEOUT_MS: u32 = 50;

/// The RTI watchdog; `None` inside when it could not be started.
pub struct Rti(Option<embassy_k3::watchdog::Watchdog<'static>>);

/// The control loop's watchdog on this family (`Ctrl::wdg`).
pub type Loop = Rti;

impl Rti {
    /// Configures the RTI with [`TIMEOUT_MS`] and the output cut as its
    /// expiry, and starts it. Once, at boot, before the loop timer.
    #[must_use]
    pub fn start() -> Self {
        let mut config = Config::default();
        config.timeout_us = TIMEOUT_MS * 1000;
        // SAFETY: the firmware does not use embassy-k3's WDT singleton: the
        // loop's watchdog is its only owner, started once.
        let w = embassy_k3::watchdog::Watchdog::new(
            unsafe { WDT::steal() },
            config,
            crate::pwm::stop_all,
        );
        Self(w.ok().map(|mut w| {
            w.unleash();
            w
        }))
    }

    /// Whether the RTI runs (it could be powered and configured). The
    /// firmware reads it at boot: a watchdog that did not start is a boot
    /// fault, so arming is refused (DL-new-k3wdt).
    #[must_use]
    pub fn running(&self) -> bool {
        self.0.is_some()
    }

    /// How often the watchdog has expired since it started.
    #[must_use]
    pub fn expirations(&self) -> u32 {
        self.0
            .as_ref()
            .map_or(0, embassy_k3::watchdog::Watchdog::expirations)
    }
}

impl Watchdog for Rti {
    fn feed(&mut self) {
        if let Some(w) = self.0.as_mut() {
            w.pet();
        }
    }
}
