// SPDX-License-Identifier: BSD-3-Clause
//! The IMU's ground cue and thrust probe (ADR-0036, HL2 H4 and HL3): a way
//! to the touchdown that does not use the height estimate.
//!
//! ArduPilot's land detector does not read its EKF's height or vertical
//! speed: the throttle at its lower limit, the acceleration near 1 g and
//! little rotation, for a time. PX4 has a ground-contact path and, without
//! a vertical speed, a minimum-thrust time. Here:
//!
//! The blind descent (`blind.rs`, H4) has the same idea with its own,
//! tighter tuning (1 g within 0.2 m/s², the probe judged against 1 g): it
//! takes its cue at any height, where a wider band would start more probes
//! in the air; changing it would move H4's measured landings.
//!
//! - **Cue**: the touchdown impact (raw specific force above
//!   [`SPIKE_MPS2`], or a clipped sample; INAV's landing "G bump" is above
//!   2 g), or the specific force *steady* (its fast filter within
//!   [`STEADY_MPS2`] of its slow one) and near 1 g (within
//!   [`NEAR_G_MPS2`]: wide, an uncalibrated accelerometer and the motors'
//!   vibration shift it) with the rotation quiet (under
//!   [`QUIET_RPS`]), for [`SETTLE_S`]. A cue is no proof: a vehicle that
//!   sinks at its terminal speed, or hovers, reads the same.
//! - **Probe**: the caller takes the thrust away (the blind descent's ramp
//!   to idle, the landing's touchdown ramp). On the floor the specific
//!   force stays where it was: the floor carries what the thrust gives up.
//!   In the air it falls with the thrust at once: [`ABORT_MPS2`] below the
//!   level at the probe's start calls the probe off ([`Self::air`]), and
//!   no new cue counts for [`BACKOFF`]. The reference is the vehicle's own
//!   reading, not 1 g, so a scale error or a vibration shift does not
//!   matter.
//!
//! Time and the measurements are arguments.

use core_types::{Duration, Timestamp};

const G: f32 = 9.806_65;
/// A raw specific force beyond this is an impact, m/s² (1.5 g).
pub const SPIKE_MPS2: f32 = 1.5 * G;
/// Time constant of the fast specific-force filter, s.
pub const FAST_TAU_S: f32 = 0.2;
/// Time constant of the slow one, s.
pub const SLOW_TAU_S: f32 = 1.0;
/// Time constant of the filter a probe is judged on, s: quick, so a probe
/// in the air is called off within about a tenth of a second, before the
/// thrust it takes away has made a fall of it.
pub const QUICK_TAU_S: f32 = 0.05;
/// Steady: the fast filter within this of the slow one, m/s².
pub const STEADY_MPS2: f32 = 0.5;
/// Near 1 g: the slow filter within this of it, m/s² (an uncalibrated
/// BMI088: zero-g offset up to 20 mg per axis, 0.2 m/s², and a few tenths
/// of a m/s² of vibration shift with the motors on).
pub const NEAR_G_MPS2: f32 = 1.5;

/// The filtered body rate under this, rad/s.
pub const QUIET_RPS: f32 = 0.3;
/// ... all of it for this long, s.
pub const SETTLE_S: f32 = 1.0;
/// A probe is called off when the quick filter falls this far below the
/// reference taken at the probe's start, m/s².
pub const ABORT_MPS2: f32 = 0.6;
/// No cue this long after a probe was called off.
pub const BACKOFF: Duration = Duration::from_millis(2000);

fn lpf(y: f32, x: f32, dt: f32, tau: f32) -> f32 {
    if !x.is_finite() {
        y
    } else if !y.is_finite() {
        x
    } else {
        y + (dt / (tau + dt)).clamp(0.0, 1.0) * (x - y)
    }
}

/// The cue's filters and the probe's reference.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundCue {
    fast: f32,
    slow: f32,
    quick: f32,
    gyro: f32,
    settled_since: Option<Timestamp>,
    spike: bool,
    /// The fast filter at the probe's start (`None`: no probe).
    probe_ref: Option<f32>,
    backoff_until: Option<Timestamp>,
    near_g: f32,
    /// Probes called off so far (diagnostics, tests).
    pub aborted: u32,
}

impl Default for GroundCue {
    fn default() -> Self {
        Self::new()
    }
}

impl GroundCue {
    /// The step's clock was re-anchored to `t` (`clock.rs`): the settle
    /// time and a back-off after it are pulled back to it.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        crate::clock::not_after(&mut self.settled_since, t);
        crate::clock::not_after(&mut self.backoff_until, t);
    }

    /// No measurement yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            fast: f32::NAN,
            slow: f32::NAN,
            quick: f32::NAN,
            gyro: f32::NAN,
            settled_since: None,
            spike: false,
            probe_ref: None,
            backoff_until: None,
            near_g: NEAR_G_MPS2,
            aborted: 0,
        }
    }

    /// One step at `t` (`dt` s after the last): the specific force's
    /// magnitude (m/s²), whether the accelerometer clipped, the body rate's
    /// magnitude (rad/s).
    pub fn update(&mut self, t: Timestamp, dt: f32, accel_mps2: f32, clipped: bool, gyro_rps: f32) {
        self.fast = lpf(self.fast, accel_mps2, dt, FAST_TAU_S);
        self.slow = lpf(self.slow, accel_mps2, dt, SLOW_TAU_S);
        self.quick = lpf(self.quick, accel_mps2, dt, QUICK_TAU_S);
        self.gyro = lpf(self.gyro, gyro_rps, dt, FAST_TAU_S);
        self.spike = clipped || (accel_mps2.is_finite() && accel_mps2 > SPIKE_MPS2);
        let steady = (self.fast - self.slow).abs() < STEADY_MPS2
            && (self.slow - G).abs() < self.near_g
            && (self.fast - G).abs() < self.near_g
            && self.gyro < QUIET_RPS;
        if steady {
            self.settled_since.get_or_insert(t);
        } else {
            self.settled_since = None;
        }
    }

    /// A cue now: an impact, or settled for [`SETTLE_S`] and not within
    /// [`BACKOFF`] of a probe called off; never while one runs.
    #[must_use]
    pub fn cue(&self, t: Timestamp) -> bool {
        let settled = self
            .settled_since
            .is_some_and(|s| t >= s && t.duration_since(s).as_secs_f32() >= SETTLE_S);
        // An impact is news: the back-off does not hold it.
        let waiting = self.backoff_until.is_some_and(|b| t < b);
        self.probe_ref.is_none() && (self.spike || (settled && !waiting))
    }

    /// The caller starts taking the thrust away. The reference is the fast
    /// filter, at most the top of the band: an impact lifts it for a
    /// moment, and its decay must not read as the air.
    pub fn start_probe(&mut self) {
        let r = self.fast.min(G + self.near_g);
        self.probe_ref = Some(if r.is_finite() { r } else { G });
    }

    /// The probe found the air: the specific force fell with the thrust
    /// (`false` with no probe).
    #[must_use]
    pub fn air(&self) -> bool {
        self.probe_ref.is_some_and(|r| self.quick < r - ABORT_MPS2)
    }

    /// Calls the probe off at `t` (the air): the back-off starts.
    pub fn abort(&mut self, t: Timestamp) {
        self.probe_ref = None;
        self.settled_since = None;
        self.aborted = self.aborted.saturating_add(1);
        self.backoff_until = Some(t.saturating_add(BACKOFF));
    }

    /// The probe ended (landed, or the caller moved on): no reference.
    pub fn end_probe(&mut self) {
        self.probe_ref = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(ms: u64) -> Timestamp {
        Timestamp::from_micros(ms * 1000)
    }

    #[test]
    fn a_steady_reading_near_1_g_settles_after_a_second() {
        let mut c = GroundCue::new();
        for ms in (0..990).step_by(2) {
            c.update(t(ms), 0.002, G + 0.8, false, 0.0);
            assert!(!c.cue(t(ms)), "{ms}");
        }
        for ms in (990..1100).step_by(2) {
            c.update(t(ms), 0.002, G + 0.8, false, 0.0);
        }
        assert!(c.cue(t(1100)), "an offset of 0.8 m/s^2 is still near 1 g");
        // Rotation or an unsteady reading does not settle.
        let mut c = GroundCue::new();
        for ms in (0..3000).step_by(2) {
            c.update(t(ms), 0.002, G, false, 0.5);
        }
        assert!(!c.cue(t(3000)));
    }

    #[test]
    fn an_impact_is_a_cue_at_once() {
        let mut c = GroundCue::new();
        c.update(t(0), 0.002, G, false, 0.0);
        c.update(t(2), 0.002, 2.0 * G, false, 0.0);
        assert!(c.cue(t(2)));
        c.update(t(4), 0.002, G, true, 0.0);
        assert!(c.cue(t(4)), "a clipped sample too");
    }

    #[test]
    fn a_probe_is_air_when_the_force_falls_and_the_floor_when_it_stays() {
        let mut c = GroundCue::new();
        for ms in (0..1000).step_by(2) {
            c.update(t(ms), 0.002, G - 0.3, false, 0.0);
        }
        c.start_probe();
        for ms in (1000..1500).step_by(2) {
            c.update(t(ms), 0.002, G - 0.2, false, 0.0);
            assert!(!c.air(), "the floor: {ms}");
        }
        for ms in (1500..1700).step_by(2) {
            c.update(t(ms), 0.002, G - 2.0, false, 0.0);
        }
        assert!(c.air());
        c.abort(t(1700));
        assert!(!c.air(), "no probe");
        // Backing off, a settled reading is no cue; an impact is.
        for ms in (1702..3600).step_by(2) {
            c.update(t(ms), 0.002, G, false, 0.0);
        }
        assert!(!c.cue(t(3600)), "backing off");
        c.update(t(3602), 0.002, 3.0 * G, false, 0.0);
        assert!(c.cue(t(3602)));
    }
}
