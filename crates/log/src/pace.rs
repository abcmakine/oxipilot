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
//!
//! At the full pace an RC frame that moved is also logged at once
//! ([`rc_moved`], at most every [`RC_CHANGE_GAP_MS`]), so a stick step's
//! command time is in the log; thin and stopped take no such frames.

use core_types::RcInput;

/// Full rate is kept this long after a disarm (the landing or the crash
/// and what follows it), microseconds.
pub const TAIL_US: u64 = 5_000_000;
/// The thin rate is kept this long after boot or after the tail,
/// microseconds; then the periodic records stop until the next arm.
pub const THIN_US: u64 = 300_000_000;

/// Normal mode at the full pace (schema 19): besides the paced RC record,
/// an RC frame is logged at once when one of its channels (sticks and
/// switches alike) moved by more than this from the last logged frame, us.
pub const RC_CHANGE_US: u16 = 10;
/// ... but not within this long of the last logged RC frame, ms (in
/// steps at the loop rate; 20 steps at 1 kHz): a stick that never stops
/// costs at most 50 frames a second, about 1.2 KB/s.
pub const RC_CHANGE_GAP_MS: u32 = 20;

/// Whether `now` moved from `last` (the last logged frame) by more than
/// `threshold_us` on any channel either frame carries.
#[must_use]
pub fn rc_moved_by(last: &RcInput, now: &RcInput, threshold_us: u16) -> bool {
    let n = usize::from(last.channel_count.max(now.channel_count)).min(now.channels.len());
    last.channels[..n]
        .iter()
        .zip(&now.channels[..n])
        .any(|(a, b)| a.abs_diff(*b) > threshold_us)
}

/// [`rc_moved_by`] with the firmware's [`RC_CHANGE_US`].
#[must_use]
pub fn rc_moved(last: &RcInput, now: &RcInput) -> bool {
    rc_moved_by(last, now, RC_CHANGE_US)
}

/// The RC change rule in steps: a frame that moved by more than
/// `threshold_us` is logged at once, but not within `min_steps` of the
/// last logged frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RcChange {
    /// Smallest change logged at once, us.
    pub threshold_us: u16,
    /// Fewest steps between two logged frames.
    pub min_steps: u32,
}

/// Whether a normal-mode step logs its RC frame `now` (schema 19): the
/// paced frame once `since` (steps since the last logged frame; `None`:
/// none logged yet) reaches `every` (0: this pace logs no RC), and at the
/// full pace also a frame that moved from `last` (the last logged one) by
/// the `change` rule (`None`: no change rule, the normal mode before
/// schema 19). The firmware's `step_normal` and `logdec`'s mirror both
/// decide with this, so the rule the tests run is the board's.
#[must_use]
pub fn log_rc(
    pace: Pace,
    every: u32,
    since: Option<u32>,
    change: Option<RcChange>,
    last: Option<&RcInput>,
    now: &RcInput,
) -> bool {
    if every == 0 {
        return false;
    }
    let since = since.unwrap_or(u32::MAX);
    since >= every
        || change.is_some_and(|c| {
            pace == Pace::Full
                && since >= c.min_steps
                && last.is_none_or(|l| rc_moved_by(l, now, c.threshold_us))
        })
}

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

    fn frame(ch: &[u16]) -> RcInput {
        let mut r = RcInput::default();
        r.channels[..ch.len()].copy_from_slice(ch);
        r.channel_count = u8::try_from(ch.len()).unwrap();
        r
    }

    #[test]
    fn a_stick_or_switch_past_the_threshold_is_a_move_and_jitter_is_not() {
        let last = frame(&[1500, 1500, 1000, 1500, 1000, 1000]);
        // Receiver jitter of a few us on every stick: not a move.
        assert!(!rc_moved(
            &last,
            &frame(&[1502, 1499, 1004, 1510, 1000, 1000])
        ));
        // A stick by 11 us, or a switch on channel 6: a move.
        assert!(rc_moved(
            &last,
            &frame(&[1511, 1500, 1000, 1500, 1000, 1000])
        ));
        assert!(rc_moved(
            &last,
            &frame(&[1500, 1500, 1000, 1500, 1000, 2000])
        ));
        // A frame that carries fewer channels compares what it carries:
        // the lost ones read 0, which is a move.
        assert!(rc_moved(&last, &frame(&[1500, 1500, 1000, 1500])));
        // Down-going too, and with another threshold.
        assert!(rc_moved_by(
            &last,
            &frame(&[1400, 1500, 1000, 1500, 1000, 1000]),
            50
        ));
        assert!(!rc_moved_by(
            &last,
            &frame(&[1460, 1500, 1000, 1500, 1000, 1000]),
            50
        ));
    }

    #[test]
    fn time_running_backwards_does_not_panic_or_stop_the_log() {
        let mut p = Pacer::new();
        assert_eq!(p.pace(500 * S, true), Pace::Full);
        assert_eq!(p.pace(100 * S, false), Pace::Full);
    }

    const RULE: RcChange = RcChange {
        threshold_us: RC_CHANGE_US,
        min_steps: 20,
    };

    #[test]
    fn the_paced_frame_comes_every_period_whatever_the_sticks_do() {
        let r = frame(&[1500, 1500, 1000, 1500]);
        assert!(log_rc(Pace::Full, 100, None, Some(RULE), None, &r));
        assert!(!log_rc(Pace::Full, 100, Some(99), Some(RULE), Some(&r), &r));
        assert!(log_rc(Pace::Full, 100, Some(100), Some(RULE), Some(&r), &r));
        assert!(log_rc(
            Pace::Thin,
            1000,
            Some(1000),
            Some(RULE),
            Some(&r),
            &r
        ));
        // Stopped: no RC record at all.
        assert!(!log_rc(Pace::Stopped, 0, None, Some(RULE), None, &r));
    }

    #[test]
    fn a_moved_frame_is_logged_at_once_but_not_within_the_gap() {
        let last = frame(&[1500, 1500, 1000, 1500]);
        let moved = frame(&[1500, 1500, 1300, 1500]);
        assert!(!log_rc(
            Pace::Full,
            100,
            Some(19),
            Some(RULE),
            Some(&last),
            &moved
        ));
        assert!(log_rc(
            Pace::Full,
            100,
            Some(20),
            Some(RULE),
            Some(&last),
            &moved
        ));
        // Jitter is not a move.
        let jitter = frame(&[1503, 1498, 1004, 1500]);
        assert!(!log_rc(
            Pace::Full,
            100,
            Some(50),
            Some(RULE),
            Some(&last),
            &jitter
        ));
    }

    #[test]
    fn moves_are_not_logged_at_the_thin_pace_nor_without_the_rule() {
        let last = frame(&[1500, 1500, 1000, 1500]);
        let moved = frame(&[1500, 1500, 1300, 1500]);
        assert!(!log_rc(
            Pace::Thin,
            1000,
            Some(500),
            Some(RULE),
            Some(&last),
            &moved
        ));
        assert!(!log_rc(
            Pace::Full,
            100,
            Some(50),
            None,
            Some(&last),
            &moved
        ));
    }
}
