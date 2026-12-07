// SPDX-License-Identifier: BSD-3-Clause
//! The thrust hop's profile (`Command::ThrustHop`, ADR-0024): a level
//! motor command that ramps linearly from idle to a ceiling and holds
//! there. Only the profile lives here; `Autopilot` flies it (attitude,
//! mixer) and decides how it ends (HL1): a vehicle in the air lands through
//! Land when a vertical estimate exists; otherwise the profile ramps back to
//! idle from a level and at a rate the caller gives ([`Hop::end`]).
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
    /// Command units per second, up (and down, unless the end says less).
    rate: f32,
    /// The ramp down: when it started (s after `start`), from where, and
    /// how fast (command units per second).
    down: Option<(f32, f32, f32)>,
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
    /// The hold time is over and nothing has ended the hop yet: the caller
    /// ends it ([`Hop::end`], reason `HopEnd::Completed`).
    HoldOver,
    /// The ramp down reached idle: the hop is over (disarm).
    Done,
}

impl Hop {
    /// The step's clock was re-anchored to `t` (`clock.rs`): a start
    /// after it is pulled back to it, so the profile does not stand still
    /// until the clock catches up.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        self.start = self.start.min(t);
    }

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

    /// Ends the hop at `t` for `reason`: the ramp down starts from the level
    /// in force, or from `cap` when that is lower, at `rate` command units
    /// per second, or at the ramp-up rate when that is slower or `rate` is
    /// not a positive number. `true` the first time (the caller reports
    /// it), `false` when the hop has already ended.
    pub fn end(&mut self, t: Timestamp, reason: HopEnd, cap: f32, rate: f32) -> bool {
        if self.ended.is_some() {
            return false;
        }
        let el = self.elapsed_s(t);
        let level = self.level_at(el);
        let from = if cap < level {
            cap.max(self.idle)
        } else {
            level
        };
        let rate = if rate > 0.0 && rate < self.rate {
            rate
        } else {
            self.rate
        };
        self.down = Some((el, from, rate));
        self.ended = Some(reason);
        true
    }

    fn level_at(&self, el: f32) -> f32 {
        match self.down {
            Some((at, from, rate)) => from - rate * (el - at).max(0.0),
            None => self.planned(el),
        }
    }

    /// The level command at `t`.
    #[must_use]
    pub fn level(&self, t: Timestamp) -> Level {
        let el = self.elapsed_s(t);
        if self.down.is_none() {
            return if el >= self.ramp_s + self.hold_s {
                Level::HoldOver
            } else {
                Level::Fly(self.planned(el))
            };
        }
        let v = self.level_at(el);
        // A NaN level is not a level to fly: over.
        if v.is_nan() || v <= self.idle + 1e-6 {
            Level::Done
        } else {
            Level::Fly(v)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(ms: u64) -> Timestamp {
        Timestamp::from_micros(ms * 1000)
    }

    fn fly(h: &Hop, ms: u64) -> f32 {
        match h.level(t(ms)) {
            Level::Fly(v) => v,
            Level::HoldOver | Level::Done => f32::NAN,
        }
    }

    #[test]
    fn the_profile_ramps_up_holds_and_says_when_the_hold_is_over() {
        // Idle 0.1 to 0.5 in 2 s, 1 s hold.
        let mut h = Hop::new(t(1000), 0.1, 0.5, 2.0, 1.0);
        assert!((fly(&h, 1000) - 0.1).abs() < 1e-6);
        assert!((fly(&h, 2000) - 0.3).abs() < 1e-5);
        assert!((fly(&h, 3000) - 0.5).abs() < 1e-5);
        assert!((fly(&h, 3500) - 0.5).abs() < 1e-6);
        assert_eq!(h.ended(), None);
        // Over until ended, then the ramp down at the ramp-up rate.
        assert_eq!(h.level(t(4000)), Level::HoldOver);
        assert_eq!(h.level(t(4001)), Level::HoldOver);
        assert!(h.end(t(4000), HopEnd::Completed, f32::INFINITY, f32::INFINITY));
        assert_eq!(h.ended(), Some(HopEnd::Completed));
        assert!((fly(&h, 5000) - 0.3).abs() < 1e-5);
        assert_eq!(h.level(t(6000)), Level::Done);
    }

    #[test]
    fn an_early_end_ramps_down_from_where_it_is() {
        let mut h = Hop::new(t(0), 0.1, 0.5, 2.0, 5.0);
        let _ = fly(&h, 1000);
        assert!(h.end(t(1000), HopEnd::Land, f32::INFINITY, 0.0));
        assert!(
            !h.end(t(1100), HopEnd::LinkLost, 0.0, 1.0),
            "the first reason stays"
        );
        assert_eq!(h.ended(), Some(HopEnd::Land));
        // 0.3 at the end, down at 0.2/s: 0.2 after 0.5 s, idle after 1 s.
        assert!((fly(&h, 1500) - 0.2).abs() < 1e-5);
        assert!(fly(&h, 1999) > 0.1);
        assert_eq!(h.level(t(2000)), Level::Done);
    }

    #[test]
    fn an_end_may_start_lower_and_come_down_slower_never_faster() {
        let mut h = Hop::new(t(0), 0.1, 0.5, 1.0, 5.0);
        // At 0.5, capped to 0.45, down at 0.05/s: idle after 7 s.
        assert!(h.end(t(2000), HopEnd::Completed, 0.45, 0.05));
        assert!((fly(&h, 2000) - 0.45).abs() < 1e-5);
        assert!((fly(&h, 4000) - 0.35).abs() < 1e-5);
        assert!(fly(&h, 8990) > 0.1);
        assert_eq!(h.level(t(9000)), Level::Done);
        // A faster rate than the ramp up is not taken; a cap below idle
        // starts at idle.
        let mut h = Hop::new(t(0), 0.1, 0.5, 1.0, 5.0);
        assert!(h.end(t(2000), HopEnd::Completed, f32::NAN, 9.0));
        assert!((fly(&h, 2500) - 0.3).abs() < 1e-5);
        let mut h = Hop::new(t(0), 0.1, 0.5, 1.0, 5.0);
        assert!(h.end(t(2000), HopEnd::Completed, -1.0, 0.1));
        assert_eq!(h.level(t(2000)), Level::Done);
    }

    #[test]
    fn a_ceiling_at_idle_ends_after_its_hold() {
        let mut h = Hop::new(t(0), 0.1, 0.1, 1.0, 0.0);
        assert!((fly(&h, 500) - 0.1).abs() < 1e-6);
        assert_eq!(h.level(t(1000)), Level::HoldOver);
        assert!(h.end(t(1000), HopEnd::Completed, f32::INFINITY, 0.0));
        assert_eq!(h.level(t(1000)), Level::Done);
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
