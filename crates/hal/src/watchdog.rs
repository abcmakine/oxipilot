// SPDX-License-Identifier: BSD-3-Clause
//! Independent watchdog and the reset cause it leaves behind.

/// A hardware watchdog that resets the processor unless fed in time.
///
/// Fed from the control loop only: a stalled loop must reset the board,
/// a stalled I/O task must not. Once started it cannot be stopped.
pub trait Watchdog {
    /// Restarts the countdown.
    fn feed(&mut self);
}

/// Why the processor last started, as the reset flags report it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ResetCause {
    /// Power applied.
    PowerOn,
    /// Reset pin.
    Pin,
    /// Software request.
    Software,
    /// Watchdog expiry.
    Watchdog,
    /// Supply brown-out.
    Brownout,
    /// No flag set or unreadable.
    Unknown,
}
