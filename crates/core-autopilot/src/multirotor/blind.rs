// SPDX-License-Identifier: BSD-3-Clause
//! A landing without a vertical estimate (ADR-0036, H4): neither a descent
//! rate nor a touchdown can be read from a height, so the descent is held at
//! a gentle sink thrust until the IMU says the ground carries the vehicle,
//! or a time bound passes, and only then the thrust goes to idle.
//!
//! - **Sink thrust:** from the thrust that sinks the vehicle at
//!   [`SINK_ACCEL_MPS2`] on the hover estimate (PX4's descent without a
//!   vertical speed), creeping down over [`CREEP_S`] to a floor
//!   [`FLOOR_SIGMAS`] standard deviations of a valid hover estimate below
//!   it ([`HOVER_SIGMA`]): a vehicle whose hover thrust is up to that much
//!   lower than estimated still descends, one whose is higher sinks a
//!   little faster. Never idle while the vehicle may be in the air.
//! - **Ground cues** (any starts a probe): the touchdown impact, a specific
//!   force beyond [`SPIKE_MPS2`] (INAV's landing "G bump" is above 2 g);
//!   or the specific force settled within [`SETTLE_BAND_MPS2`] of 1 g with
//!   the rotation quiet for [`SETTLE_S`] (ArduPilot's land detector asks
//!   for an earth-frame acceleration under 1 m/s² and little rotation). A
//!   cue alone is no proof: at its terminal speed a sinking vehicle also
//!   reads 1 g (drag carries what the thrust does not).
//! - **Probe:** the thrust is ramped from the sink level to idle over
//!   [`PROBE_S`]. On the ground the floor takes over what the thrust gives
//!   up and the specific force stays at 1 g: the probe reaching idle is the
//!   touchdown (landed). In the air it falls with the thrust at once: below
//!   1 g by [`ABORT_MPS2`] the probe is called off and the sink thrust comes
//!   back (a few hundredths of a second, a tenth of a metre per second of
//!   extra sink), and no new probe starts for [`BACKOFF`]. This is the
//!   core's touchdown ramp (HL1) with the accelerometer standing in for the
//!   vertical speed.
//! - **Time bound:** after the time to fall the last known height at the
//!   sink acceleration, times [`BOUND_MARGIN`] plus [`BOUND_EXTRA_S`], at
//!   most [`BOUND_MAX_S`] (with no height ever known, [`BOUND_MAX_S`];
//!   Betaflight lands a failsafe on a fixed throttle for a fixed time, 60 s
//!   by default), the thrust ramps to idle at HL1's rate (hover to idle in
//!   5 s) and the vehicle disarms. The ramp is a slow probe too: no idle
//!   while the accelerometer says the vehicle is airborne. When the force
//!   falls [`ABORT_MPS2`] under 1 g the ramp is called off, the sink thrust
//!   comes back and the ramp starts again after [`BACKOFF`]. The last
//!   known height can be wrong by metres (a drifting barometer, PX4
//!   comparison finding 005: the bound ran out 4 m up and the ramp cut the
//!   thrust in the air). With the IMU silent nothing says airborne, and the
//!   ramp goes on as before.
//!
//! Time and the measurements are arguments; nothing here reads a clock.

use core_types::{Duration, Timestamp};

const G: f32 = 9.806_65;
/// Downward acceleration of the starting sink thrust, m/s² (PX4
/// `FlightTaskDescend`).
pub const SINK_ACCEL_MPS2: f32 = 0.3;
/// One standard deviation of a hover-thrust estimate the estimator calls
/// valid (`hover::VALID_VAR` 0.001: 0.032 in thrust units, 4.5 % of a
/// 0.7 hover).
pub const HOVER_SIGMA: f32 = 0.031_6;
/// The sink thrust's floor lies this many [`HOVER_SIGMA`] below the hover
/// estimate.
pub const FLOOR_SIGMAS: f32 = 2.0;
/// The sink thrust follows the level that holds the target sink speed on
/// the estimator's dead-reckoned vertical speed, `hover (1 + K (sink -
/// target) / g)` with this K, 1/s (the climb controller's P), kept between
/// the floor and as far above the hover estimate as the floor is below it
/// (the estimate may be low by as much as high) ...
pub const SPEED_GAIN: f32 = 3.0;
/// ... coming down from its start no faster than it would reach the floor
/// in this long, s (with no speed known it creeps down at that rate), ...
pub const CREEP_S: f32 = 2.0;
/// ... and going up this many times faster.
pub const UP_FASTER: f32 = 5.0;
/// Time constant of the specific-force filter, s (vibration out, a probe's
/// answer within a tenth of a second).
pub const FORCE_TAU_S: f32 = 0.1;
/// A raw specific force beyond this is an impact, m/s² (1.5 g).
pub const SPIKE_MPS2: f32 = 1.5 * G;
/// The filtered specific force within this of 1 g counts as settled, m/s².
pub const SETTLE_BAND_MPS2: f32 = 0.2;
/// ... with the body rate under this, rad/s ...
pub const SETTLE_GYRO_RPS: f32 = 0.2;
/// ... for this long, s.
pub const SETTLE_S: f32 = 1.0;
/// A probe takes the thrust from the sink level to idle in this long, s.
pub const PROBE_S: f32 = 0.5;
/// A probe is called off when the filtered specific force falls this far
/// below 1 g, m/s².
pub const ABORT_MPS2: f32 = 0.6;
/// No new probe this long after one was called off.
pub const BACKOFF: Duration = Duration::from_millis(2000);
/// The time bound: the time to come down the last known height at the
/// target sink speed, times this, plus [`BOUND_EXTRA_S`] (the creep and the
/// probes) ...
pub const BOUND_MARGIN: f32 = 1.5;
/// See [`BOUND_MARGIN`], s.
pub const BOUND_EXTRA_S: f32 = 5.0;
/// ... at most this, s; also the bound with no height ever known
/// (Betaflight's `failsafe_landing_time` default, 60 s).
pub const BOUND_MAX_S: f32 = 60.0;
/// After the bound: hover to idle in this long, s (HL1's slow ramp).
pub const FINAL_RAMP_S: f32 = 5.0;

/// The time bound for a descent from `height_m` (`None`: never known) at
/// `target_mps`, s.
#[must_use]
pub fn bound_s(height_m: Option<f32>, target_mps: f32) -> f32 {
    match height_m {
        Some(h) if h.is_finite() && target_mps > 0.0 => {
            (BOUND_MARGIN * h.max(0.0) / target_mps + BOUND_EXTRA_S).min(BOUND_MAX_S)
        }
        _ => BOUND_MAX_S,
    }
}

/// What a step of the descent asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    /// Fly this collective (motor command).
    Fly(f32),
    /// A probe reached idle with the specific force still at 1 g: the
    /// ground carries the vehicle (landed).
    Landed,
    /// The time bound's ramp reached idle: disarm.
    Done,
}

/// A descent without a vertical estimate in progress.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlindDescent {
    start: Timestamp,
    bound_s: f32,
    /// Filtered specific-force magnitude, m/s² (`NaN` until the first).
    force: f32,
    settled_since: Option<Timestamp>,
    /// A probe in progress: when it started.
    probe: Option<Timestamp>,
    /// No probe before this.
    backoff_until: Option<Timestamp>,
    /// The level flown on the last step.
    last: f32,
    /// The sink thrust (its creep), `NaN` until the first step.
    sink: f32,
    /// The bound passed: the final ramp, from `(when, level)`.
    final_from: Option<(Timestamp, f32)>,
    /// Probes called off so far (diagnostics, tests).
    pub aborted: u32,
}

fn secs(from: Timestamp, to: Timestamp) -> f32 {
    if to >= from {
        to.duration_since(from).as_secs_f32()
    } else {
        0.0
    }
}

impl BlindDescent {
    /// The step's clock was re-anchored to `t` (`clock.rs`): the kept
    /// times after it are pulled back to it, so the sink creep, the
    /// settle time, a probe and its back-off do not stand still until the
    /// clock catches up.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        self.start = self.start.min(t);
        for s in [
            &mut self.settled_since,
            &mut self.probe,
            &mut self.backoff_until,
        ] {
            crate::clock::not_after(s, t);
        }
    }

    /// A descent starting at `t` with the time bound `bound_s` ([`bound_s`]).
    #[must_use]
    pub const fn new(t: Timestamp, bound_s: f32) -> Self {
        Self {
            start: t,
            bound_s,
            force: f32::NAN,
            settled_since: None,
            probe: None,
            backoff_until: None,
            last: f32::NAN,
            sink: f32::NAN,
            final_from: None,
            aborted: 0,
        }
    }

    /// The sink thrust's start and floor for the hover estimate `hover`.
    #[must_use]
    pub fn sink_range(hover: f32) -> (f32, f32) {
        let start = hover * (1.0 - SINK_ACCEL_MPS2 / G);
        let floor = hover - FLOOR_SIGMAS * HOVER_SIGMA;
        (start, floor.min(start))
    }

    /// The sink thrust the creep has reached (`NaN` before the first step).
    #[cfg(test)]
    #[must_use]
    pub const fn sink_level(&self) -> f32 {
        self.sink
    }

    /// One step at `t` (`dt` s after the last): the hover estimate, idle,
    /// the latest specific force's magnitude (m/s², `accel_clipped`: beyond
    /// the range), the body rate's magnitude (rad/s), the estimator's
    /// downward speed (m/s; dead-reckoned without a height, `NaN` if
    /// unknown) and the target sink speed (m/s).
    #[allow(clippy::too_many_arguments, reason = "the measurements of one step")]
    pub fn step(
        &mut self,
        t: Timestamp,
        dt: f32,
        hover: f32,
        idle: f32,
        accel_mps2: f32,
        accel_clipped: bool,
        gyro_rps: f32,
        sink_mps: f32,
        target_mps: f32,
    ) -> Step {
        let el = secs(self.start, t);
        // The filtered specific force; a non-finite sample leaves it.
        if accel_mps2.is_finite() {
            if self.force.is_finite() {
                let a = (dt / (FORCE_TAU_S + dt)).clamp(0.0, 1.0);
                self.force += a * (accel_mps2 - self.force);
            } else {
                self.force = accel_mps2;
            }
        }
        // The sink thrust: towards the level that holds the target sink
        // speed (with no speed known, the floor), down at the creep rate,
        // up faster, between the floor and the hover estimate.
        let (start, floor) = Self::sink_range(hover);
        if !self.sink.is_finite() {
            self.sink = start;
        }
        let ceiling = hover + FLOOR_SIGMAS * HOVER_SIGMA;
        let want = if sink_mps.is_finite() && target_mps.is_finite() {
            (hover * (1.0 + SPEED_GAIN * (sink_mps - target_mps) / G)).clamp(floor, ceiling)
        } else {
            floor
        };
        let rate = (start - floor) / CREEP_S;
        self.sink = if want < self.sink {
            want.max(self.sink - rate * dt)
        } else {
            want.min(self.sink + UP_FASTER * rate * dt)
        }
        .clamp(floor, ceiling);
        let sink = self.sink;
        // The bound passed: ramp from where it is, then disarm; called off
        // while the accelerometer shows the air (the force falls with the
        // thrust), and tried again after the back-off.
        let waiting = self.backoff_until.is_some_and(|b| t < b);
        if self.final_from.is_some() || (el >= self.bound_s && !waiting) {
            if self.final_from.is_some() && accel_mps2.is_finite() && self.force < G - ABORT_MPS2 {
                self.final_from = None;
                self.probe = None;
                self.settled_since = None;
                self.aborted = self.aborted.saturating_add(1);
                self.backoff_until = Some(t.saturating_add(BACKOFF));
                self.last = sink;
                return Step::Fly(sink);
            }
            let (at, from) = *self.final_from.get_or_insert((t, self.last.min(sink)));
            let rate = (hover - idle).max(0.01) / FINAL_RAMP_S;
            let v = from - rate * secs(at, t);
            return if v.is_nan() || v <= idle + 1e-6 {
                Step::Done
            } else {
                self.last = v;
                Step::Fly(v)
            };
        }
        if !(accel_mps2.is_finite() && gyro_rps.is_finite()) {
            // Nothing measured in this step (a silent IMU): no ground cue,
            // and a probe in progress is called off, since nothing would
            // show the air under it. The time bound alone ends the descent.
            self.settled_since = None;
            self.probe = None;
            self.last = sink;
            return Step::Fly(sink);
        }
        let near_g = (self.force - G).abs() < SETTLE_BAND_MPS2;
        let quiet = gyro_rps.is_finite() && gyro_rps < SETTLE_GYRO_RPS;
        if near_g && quiet {
            self.settled_since.get_or_insert(t);
        } else {
            self.settled_since = None;
        }
        if let Some(p) = self.probe {
            if self.force < G - ABORT_MPS2 {
                // In the air: the thrust given up was not carried.
                self.probe = None;
                self.aborted = self.aborted.saturating_add(1);
                self.backoff_until = Some(t.saturating_add(BACKOFF));
                self.settled_since = None;
                self.last = sink;
                return Step::Fly(sink);
            }
            let v = sink - (sink - idle).max(0.0) * secs(p, t) / PROBE_S;
            if v <= idle + 1e-6 {
                return Step::Landed;
            }
            self.last = v;
            return Step::Fly(v);
        }
        let spike = accel_clipped || (accel_mps2.is_finite() && accel_mps2 > SPIKE_MPS2);
        let settled = self.settled_since.is_some_and(|s| secs(s, t) >= SETTLE_S);
        let waiting = self.backoff_until.is_some_and(|b| t < b);
        if (spike || settled) && !waiting {
            self.probe = Some(t);
        }
        self.last = sink;
        Step::Fly(sink)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(ms: u64) -> Timestamp {
        Timestamp::from_micros(ms * 1000)
    }

    #[test]
    fn the_sink_thrust_holds_the_target_speed_between_its_floor_and_hover() {
        let (start, floor) = BlindDescent::sink_range(0.7);
        assert!((start - 0.7 * (1.0 - 0.3 / G)).abs() < 1e-6);
        assert!((floor - (0.7 - 2.0 * HOVER_SIGMA)).abs() < 1e-6);
        let mut d = BlindDescent::new(t(0), BOUND_MAX_S);
        let step = |d: &mut BlindDescent, ms: u64, sink: f32| {
            d.step(t(ms), 0.002, 0.7, 0.08, 9.3, false, 0.0, sink, 0.7)
        };
        // Not sinking: down from the start at (start - floor) / 5 s.
        for ms in (0..1000).step_by(2) {
            let _ = step(&mut d, ms, 0.0);
        }
        let expect = start - (start - floor) / CREEP_S;
        assert!((d.sink_level() - expect).abs() < 1e-3, "{}", d.sink_level());
        for ms in (1000..10_000).step_by(2) {
            let _ = step(&mut d, ms, 0.0);
        }
        assert!((d.sink_level() - floor).abs() < 1e-6, "the floor");
        // At the target speed: the hover estimate; much faster: at most
        // 2 sigma above it.
        for ms in (10_000..12_000).step_by(2) {
            let _ = step(&mut d, ms, 0.7);
        }
        assert!((d.sink_level() - 0.7).abs() < 1e-6);
        for ms in (12_000..14_000).step_by(2) {
            let _ = step(&mut d, ms, 5.0);
        }
        assert!((d.sink_level() - (0.7 + 2.0 * HOVER_SIGMA)).abs() < 1e-6);
        // A little slow: in between.
        for ms in (14_000..24_000).step_by(2) {
            let _ = step(&mut d, ms, 0.6);
        }
        let mid = 0.7 * (1.0 - 3.0 * 0.1 / G);
        assert!((d.sink_level() - mid).abs() < 1e-4, "{}", d.sink_level());
        // No speed known: down to the floor and no further.
        for ms in (24_000..40_000).step_by(2) {
            let _ = step(&mut d, ms, f32::NAN);
        }
        assert!((d.sink_level() - floor).abs() < 1e-6);
    }

    #[test]
    fn the_bound_grows_with_the_height_and_is_capped() {
        assert!((bound_s(Some(0.0), 0.7) - BOUND_EXTRA_S).abs() < 1e-6);
        let b10 = bound_s(Some(10.0), 0.7);
        assert!(b10 > bound_s(Some(2.5), 0.7) && b10 < BOUND_MAX_S, "{b10}");
        assert_eq!(bound_s(Some(1000.0), 0.7), BOUND_MAX_S);
        assert_eq!(bound_s(None, 0.7), BOUND_MAX_S);
        assert_eq!(bound_s(Some(f32::NAN), 0.7), BOUND_MAX_S);
        assert_eq!(bound_s(Some(2.0), 0.0), BOUND_MAX_S);
    }

    /// Steps of 2 ms; the vehicle's specific force is `force(ms, level)`.
    fn run(
        d: &mut BlindDescent,
        from: u64,
        to: u64,
        force: impl Fn(u64, f32) -> f32,
    ) -> Option<(u64, Step)> {
        let mut level = 0.68;
        for ms in (from..to).step_by(2) {
            let s = d.step(
                t(ms),
                0.002,
                0.7,
                0.08,
                force(ms, level),
                false,
                0.0,
                f32::NAN,
                0.7,
            );
            match s {
                Step::Fly(v) => level = v,
                other => return Some((ms, other)),
            }
        }
        None
    }

    #[test]
    fn on_the_ground_the_settled_force_starts_a_probe_that_lands_it() {
        let mut d = BlindDescent::new(t(0), BOUND_MAX_S);
        // The floor carries it: 1 g whatever the thrust.
        let r = run(&mut d, 0, 5000, |_, _| G);
        let (ms, s) = r.expect("ended");
        assert_eq!(s, Step::Landed);
        // Settled 1 s, then the 0.5 s probe.
        assert!((1400..1700).contains(&ms), "landed at {ms} ms");
    }

    #[test]
    fn in_the_air_a_probe_is_called_off_and_the_thrust_comes_back() {
        let mut d = BlindDescent::new(t(0), BOUND_MAX_S);
        // At its terminal speed: 1 g at the sink thrust, less below it.
        let r = run(&mut d, 0, 10_000, |ms, level| {
            let (start, floor) = BlindDescent::sink_range(0.7);
            let sink = (start - (start - floor) * ms as f32 / 1000.0 / CREEP_S).max(floor);
            G * (1.0 - (sink - level).max(0.0) / 0.7)
        });
        assert_eq!(r, None, "never landed in the air");
        assert!(d.aborted >= 3, "{} probes called off", d.aborted);
        // An impact-like spike in the air: the same.
        let mut d = BlindDescent::new(t(0), BOUND_MAX_S);
        let r = run(&mut d, 0, 3000, |ms, level| {
            if ms == 100 {
                20.0
            } else {
                G * (0.97 - (0.68 - level).max(0.0) / 0.7)
            }
        });
        assert_eq!(r, None);
        assert_eq!(d.aborted, 1);
    }

    #[test]
    fn without_a_measurement_nothing_reads_as_the_ground() {
        let mut d = BlindDescent::new(t(0), BOUND_MAX_S);
        // Settled at 1 g for a second, the probe has started ...
        let r = run(&mut d, 0, 1200, |_, _| G);
        assert_eq!(r, None);
        assert!(d.probe.is_some());
        // ... and the IMU goes silent: the probe is called off, and no
        // other starts however long the silence lasts.
        for ms in (1200..30_000).step_by(2) {
            let s = d.step(
                t(ms),
                0.002,
                0.7,
                0.08,
                f32::NAN,
                false,
                f32::NAN,
                f32::NAN,
                0.7,
            );
            let (_, floor) = BlindDescent::sink_range(0.7);
            assert!(matches!(s, Step::Fly(v) if v >= floor - 1e-6), "{s:?}");
            assert!(d.probe.is_none());
        }
    }

    #[test]
    fn the_bound_ends_the_descent_by_itself() {
        let mut d = BlindDescent::new(t(0), 4.0);
        // Never settled (the force wanders): only the bound can end it.
        let r = run(&mut d, 0, 20_000, |ms, _| {
            G + if (ms / 50) % 2 == 0 { 1.0 } else { -1.0 }
        });
        let (ms, s) = r.expect("ended");
        assert_eq!(s, Step::Done);
        // 4 s, then from the sink level to idle at (0.7 - 0.08) / 5 per s.
        let (start, floor) = BlindDescent::sink_range(0.7);
        let at4 = (start - (start - floor) * 4.0 / CREEP_S).max(floor);
        let ramp = (at4 - 0.08) / (0.62 / 5.0) * 1000.0;
        assert!((ms as f32 - 4000.0 - ramp).abs() < 50.0, "{ms} ms");
    }
}
