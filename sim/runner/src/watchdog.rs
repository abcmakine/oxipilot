// SPDX-License-Identifier: GPL-3.0-or-later
//! Virtual watchdog: the SITL model of the board's independent watchdog.
//!
//! Fed after every completed core step with simulated time, it expires when
//! no step completed for [`WATCHDOG_TIMEOUT_US`]. The runner then restarts
//! the autopilot with [`core_types::ResetCause::Watchdog`], as the hardware
//! would after a reset, so the post-reset behaviour (motors stop, arming is
//! refused) is tested without a board.

/// Timeout, µs. Same nominal value as the firmware's IWDG.
pub const WATCHDOG_TIMEOUT_US: u64 = 50_000;

/// Deadline counter on simulated time.
#[derive(Clone, Copy, Debug)]
pub struct VirtualWatchdog {
    timeout_us: u64,
    last_feed_us: u64,
}

impl VirtualWatchdog {
    /// Starts counting at `now_us`.
    #[must_use]
    pub const fn new(timeout_us: u64, now_us: u64) -> Self {
        Self {
            timeout_us,
            last_feed_us: now_us,
        }
    }

    /// The loop is alive at `now_us`.
    pub const fn feed(&mut self, now_us: u64) {
        self.last_feed_us = now_us;
    }

    /// True when no feed came for longer than the timeout.
    #[must_use]
    pub const fn expired(&self, now_us: u64) -> bool {
        now_us.saturating_sub(self.last_feed_us) > self.timeout_us
    }
}
