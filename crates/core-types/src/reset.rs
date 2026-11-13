// SPDX-License-Identifier: GPL-3.0-or-later
//! Why the processor last started. The platform reads it once at boot
//! (reset flags) and hands it to the core as start-up configuration; the
//! core never reads hardware.

/// Cause of the last processor start.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum ResetCause {
    /// Power applied (or a simulator/replay start).
    #[default]
    PowerOn,
    /// Reset pin (button, debugger).
    Pin,
    /// Requested by the software (reboot command, DFU).
    Software,
    /// A watchdog expired: the firmware stopped running its loop.
    Watchdog,
    /// Supply dropped below the brown-out threshold.
    Brownout,
    /// Flags unreadable or none set.
    Unknown,
}

impl ResetCause {
    /// True when the start was not asked for and points at a fault: the
    /// vehicle must not be armed again without a deliberate restart.
    #[must_use]
    pub const fn is_fault(self) -> bool {
        matches!(self, Self::Watchdog | Self::Brownout)
    }
}
