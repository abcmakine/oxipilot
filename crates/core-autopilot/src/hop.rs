// SPDX-License-Identifier: GPL-3.0-or-later
//! The thrust hop's profile (`Command::ThrustHop`, ADR-0024): a level
//! motor command that ramps linearly from idle to a ceiling, holds there,
//! and ramps back to idle at the same rate. Only the profile lives here;
//! `Autopilot` flies it (attitude, mixer) and acts on its end.
//!
//! Time is an argument: every value is a function of the step's time and
//! the hop's start, so the profile does not depend on the loop rate.

use core_types::{HopEnd, Timestamp};

/// Shortest ramp, s: a step from idle to a high thrust would jolt the
/// vehicle off the ground before the attitude loop has seen it move.
pub const RAMP_MIN_S: f32 = 0.2;
/// Longest ramp, s.
pub const RAMP_MAX_S: f32 = 5.0;
/// Longest hold, s: a hop is a short test, not a hover.
pub const HOLD_MAX_S: f32 = 10.0;

/// The arguments of a hop after clamping; `None` when one is not finite or
/// the ceiling is not above zero (a missing argument reads as 0 or NaN).
/// The ceiling is kept within `idle ..= max` (`max` is 1, or the bench
/// profile's cap), the ramp within [`RAMP_MIN_S`] ..= [`RAMP_MAX_S`], the
/// hold within 0 ..= [`HOLD_MAX_S`].
#[must_use]
pub fn clamp_args(
    ceiling: f32,
    ramp_s: f32,
    hold_s: f32,
    idle: f32,
    max: f32,
) -> Option<(f32, f32, f32)> {
    if !(ceiling.is_finite() && ramp_s.is_finite() && hold_s.is_finite()) || ceiling <= 0.0 {
        return None;
    }
    let max = max.clamp(idle, 1.0);
    Some((
        ceiling.clamp(idle, max),
        ramp_s.clamp(RAMP_MIN_S, RAMP_MAX_S),
        hold_s.clamp(0.0, HOLD_MAX_S),
    ))
}

/// A hop in progress.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hop {
    start: Timestamp,
    idle: f32,
    ceiling: f32,
    ramp_s: f32,
    hold_s: f32,
    /// Command units per second, up and down.
    rate: f32,
    /// The ramp down: when it started (s after `start`) and from where.
    down: Option<(f32, f32)>,
    /// The reason the ramp down started, once said.
    ended: Option<HopEnd>,
    /// The vehicle counts as off the ground (the core's `landed` false).
    pub airborne: bool,
}

/// What a step of the profile gives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Level {
    /// Fly this level motor command.
    Fly(f32),
    /// The ramp down reached idle: the hop is over (disarm).
    Done,
}

impl Hop {
    /// A hop starting at `t` from `idle` with clamped arguments
    /// ([`clamp_args`]).
    #[must_use]
    pub fn new(t: Timestamp, idle: f32, ceiling: f32, ramp_s: f32, hold_s: f32) -> Self {
        let rate = if ramp_s > 0.0 {
            ((ceiling - idle) / ramp_s).max(0.0)
        } else {
            0.0
        };
        Self {
            start: t,
            idle,
            ceiling,
            ramp_s,
            hold_s,
            rate,
            down: None,
            ended: None,
            airborne: false,
        }
    }

    /// The level ceiling in effect.
    #[must_use]
    pub const fn ceiling(&self) -> f32 {
        self.ceiling
    }

    /// Why the ramp down started, once it has.
    #[must_use]
    pub const fn ended(&self) -> Option<HopEnd> {
        self.ended
    }

    fn elapsed_s(&self, t: Timestamp) -> f32 {
        if t < self.start {
            0.0
        } else {
            t.duration_since(self.start).as_secs_f32()
        }
    }

    /// The level command of the planned profile (up, hold) at `el` s.
    fn planned(&self, el: f32) -> f32 {
        (self.idle + self.rate * el).min(self.ceiling)
    }

    /// Starts the ramp down at `t` from the level in force, for `reason`;
    /// `true` the first time (the caller reports it), `false` when the
    /// hop is already coming down.
    pub fn end(&mut self, t: Timestamp, reason: HopEnd) -> bool {
        if self.ended.is_some() {
            return false;
        }
        let el = self.elapsed_s(t);
        let from = match self.down {
            Some(_) => self.level_at(el),
            None => self.planned(el),
        };
        self.down = Some((el, from));
        self.ended = Some(reason);
        true
    }

    fn level_at(&self, el: f32) -> f32 {
        match self.down {
            Some((at, from)) => from - self.rate * (el - at).max(0.0),
            None => self.planned(el),
        }
    }

    /// The level command at `t`; the planned end (hold time over) starts
    /// the ramp down here, reported by the second value (`true` once).
    pub fn level(&mut self, t: Timestamp) -> (Level, bool) {
        let el = self.elapsed_s(t);
        let mut completed = false;
        if self.down.is_none() && el >= self.ramp_s + self.hold_s {
            self.down = Some((self.ramp_s + self.hold_s, self.ceiling));
            self.ended = Some(HopEnd::Completed);
            completed = true;
        }
        let v = self.level_at(el);
        if self.down.is_some() && v <= self.idle + 1e-6 {
            (Level::Done, completed)
        } else {
            (Level::Fly(v.max(self.idle)), completed)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(ms: u64) -> Timestamp {
        Timestamp::from_micros(ms * 1000)
    }

    fn fly(h: &mut Hop, ms: u64) -> f32 {
        match h.level(t(ms)).0 {
            Level::Fly(v) => v,
            Level::Done => f32::NAN,
        }
    }

    #[test]
    fn the_profile_ramps_up_holds_and_ramps_down_at_the_same_rate() {
        // Idle 0.1 to 0.5 in 2 s, 1 s hold.
        let mut h = Hop::new(t(1000), 0.1, 0.5, 2.0, 1.0);
        assert!((fly(&mut h, 1000) - 0.1).abs() < 1e-6);
        assert!((fly(&mut h, 2000) - 0.3).abs() < 1e-5);
        assert!((fly(&mut h, 3000) - 0.5).abs() < 1e-5);
        assert!((fly(&mut h, 3500) - 0.5).abs() < 1e-6);
        assert_eq!(h.ended(), None);
        let (l, completed) = h.level(t(4000));
        assert!(completed && l == Level::Fly(0.5));
        assert_eq!(h.ended(), Some(HopEnd::Completed));
        assert!((fly(&mut h, 5000) - 0.3).abs() < 1e-5);
        assert!(!h.level(t(5000)).1, "completed is said once");
        assert_eq!(h.level(t(6000)).0, Level::Done);
    }

    #[test]
    fn an_early_end_ramps_down_from_where_it_is() {
        let mut h = Hop::new(t(0), 0.1, 0.5, 2.0, 5.0);
        let _ = fly(&mut h, 1000);
        assert!(h.end(t(1000), HopEnd::Land));
        assert!(!h.end(t(1100), HopEnd::LinkLost), "the first reason stays");
        assert_eq!(h.ended(), Some(HopEnd::Land));
        // 0.3 at the end, down at 0.2/s: 0.2 after 0.5 s, idle after 1 s.
        assert!((fly(&mut h, 1500) - 0.2).abs() < 1e-5);
        assert!(!h.level(t(1999)).1);
        assert_eq!(h.level(t(2000)).0, Level::Done);
    }

    #[test]
    fn a_ceiling_at_idle_ends_after_its_hold() {
        let mut h = Hop::new(t(0), 0.1, 0.1, 1.0, 0.0);
        assert!((fly(&mut h, 500) - 0.1).abs() < 1e-6);
        assert_eq!(h.level(t(1000)).0, Level::Done);
    }

    #[test]
    fn arguments_are_clamped_and_non_numbers_refused() {
        assert_eq!(
            clamp_args(2.0, 0.0, 99.0, 0.08, 1.0),
            Some((1.0, RAMP_MIN_S, HOLD_MAX_S))
        );
        assert_eq!(
            clamp_args(0.6, 9.0, -1.0, 0.08, 0.5),
            Some((0.5, RAMP_MAX_S, 0.0))
        );
        assert_eq!(
            clamp_args(0.01, 1.0, 1.0, 0.08, 1.0),
            Some((0.08, 1.0, 1.0))
        );
        for bad in [f32::NAN, f32::INFINITY] {
            assert_eq!(clamp_args(bad, 1.0, 1.0, 0.08, 1.0), None);
            assert_eq!(clamp_args(0.3, bad, 1.0, 0.08, 1.0), None);
            assert_eq!(clamp_args(0.3, 1.0, bad, 0.08, 1.0), None);
        }
        assert_eq!(clamp_args(0.0, 1.0, 1.0, 0.08, 1.0), None);
        assert_eq!(clamp_args(-0.2, 1.0, 1.0, 0.08, 1.0), None);
    }
}
