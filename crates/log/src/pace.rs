// SPDX-License-Identifier: GPL-3.0-or-later
//! How much of the periodic data a normal-mode log takes, from the arm
//! state (ADR-0013, amendment of 2026-11-17).
//!
//! A board that sits disarmed on the desk must not fill the log medium and
//! push the armed flights out of it (measured on the 16 MB flash: a full
//! rate log wraps in about 20 minutes). So the periodic records (IMU, baro,
//! RC, outputs) run at full rate only while armed and for a short tail
//! after a disarm, thin while disarmed, and stop when the vehicle has been
//! disarmed for a while. Records that are events (parameter changes,
//! commands, flag changes) are not paced: they are rare and always logged.

/// Full rate is kept this long after a disarm (the landing or the crash
/// and what follows it), microseconds.
pub const TAIL_US: u64 = 5_000_000;
/// The thin rate is kept this long after boot or after the tail,
/// microseconds; then the periodic records stop until the next arm.
pub const THIN_US: u64 = 300_000_000;

/// What the periodic records do right now.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pace {
    /// Armed, or within [`TAIL_US`] of a disarm: the mode's full rates.
    Full,
    /// Disarmed: a slow trace (the firmware: IMU 10 Hz, the rest 1 Hz).
    Thin,
    /// Disarmed for longer than [`THIN_US`]: no periodic records.
    Stopped,
}

/// Decides the [`Pace`] step by step. Time is an argument; a time that
/// runs backwards counts as no time passed.
#[derive(Clone, Copy, Debug)]
pub struct Pacer {
    /// When the vehicle was last seen armed; `None`: not since boot.
    armed_at_us: Option<u64>,
}

impl Pacer {
    /// Not armed since boot.
    #[must_use]
    pub const fn new() -> Self {
        Self { armed_at_us: None }
    }

    /// The pace at `t_us` (since boot) with this arm state.
    pub fn pace(&mut self, t_us: u64, armed: bool) -> Pace {
        if armed {
            self.armed_at_us = Some(t_us);
            return Pace::Full;
        }
        // Time disarmed: since the last armed step, or since boot.
        let (idle_us, tail_us) = match self.armed_at_us {
            Some(at) => (t_us.saturating_sub(at), TAIL_US),
            None => (t_us, 0),
        };
        if idle_us < tail_us {
            Pace::Full
        } else if idle_us - tail_us < THIN_US {
            Pace::Thin
        } else {
            Pace::Stopped
        }
    }
}

impl Default for Pacer {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000;

    #[test]
    fn a_board_idle_on_the_desk_stops_filling_the_log() {
        let mut p = Pacer::new();
        assert_eq!(p.pace(0, false), Pace::Thin);
        assert_eq!(p.pace(299 * S, false), Pace::Thin);
        assert_eq!(p.pace(300 * S, false), Pace::Stopped);
        assert_eq!(p.pace(86_400 * S, false), Pace::Stopped);
    }

    #[test]
    fn arming_brings_the_full_rate_back_at_once_even_from_stopped() {
        let mut p = Pacer::new();
        assert_eq!(p.pace(1_000 * S, false), Pace::Stopped);
        assert_eq!(p.pace(1_000 * S + 1_000, true), Pace::Full);
    }

    #[test]
    fn the_seconds_after_a_disarm_stay_at_full_rate() {
        let mut p = Pacer::new();
        assert_eq!(p.pace(10 * S, true), Pace::Full);
        assert_eq!(p.pace(10 * S + 1_000, false), Pace::Full);
        assert_eq!(p.pace(15 * S - 1, false), Pace::Full);
        assert_eq!(p.pace(15 * S, false), Pace::Thin);
        // The thin window counts from the end of the tail.
        assert_eq!(p.pace(315 * S - 1, false), Pace::Thin);
        assert_eq!(p.pace(315 * S, false), Pace::Stopped);
    }

    #[test]
    fn time_running_backwards_does_not_panic_or_stop_the_log() {
        let mut p = Pacer::new();
        assert_eq!(p.pace(500 * S, true), Pace::Full);
        assert_eq!(p.pace(100 * S, false), Pace::Full);
    }
}
