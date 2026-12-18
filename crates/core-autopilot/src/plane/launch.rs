// SPDX-License-Identifier: BSD-3-Clause
//! The plane's launch detection (ADR-0052 section 6 item 1, stage FW8),
//! off by default (`FW_LAUN_DETCN_ON` 0).
//!
//! On, a plane armed in the hand keeps its motor stopped, whatever the
//! throttle stick, until it is thrown: the forward specific force (body x)
//! at or above `FW_LAUN_AC_THLD` for `FW_LAUN_AC_T`, then the motor after
//! `FW_LAUN_MOT_DEL`. The surfaces fly the mode throughout, so a throw in
//! Stabilize leaves the hand with the wings already held level. As PX4's
//! catapult/hand launch detector, not its code.
//!
//! Whether the detection is on is read at arming, not in flight: a plane
//! that was flying when the parameter was set does not lose its motor.
//! Once released the motor stays free until the plane is disarmed, or
//! until a take-off is started on the ground: a take-off waits for the
//! throw whatever the parameter says (ADR-0060 PN2, [`Launch::wait`]).

use core_types::Timestamp;

use super::params::FwLaunchParams;
use crate::params;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
enum Phase {
    /// Disarmed: the parameter is read at the next armed step.
    #[default]
    Disarmed,
    /// In the hand; since when the acceleration has been above the
    /// threshold.
    Waiting(Option<Timestamp>),
    /// Thrown at this time, the motor's delay running.
    Detected(Timestamp),
    /// The motor is free (detection off, or the throw seen).
    Released,
}

/// The launch detector.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) struct Launch {
    phase: Phase,
}

impl Launch {
    /// Disarmed.
    pub(crate) const fn new() -> Self {
        Self {
            phase: Phase::Disarmed,
        }
    }

    /// Pulls its time back to `t` after the step clock was re-anchored.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        match &mut self.phase {
            Phase::Waiting(Some(s)) | Phase::Detected(s) => *s = (*s).min(t),
            Phase::Waiting(None) | Phase::Disarmed | Phase::Released => {}
        }
    }

    /// The plane was disarmed: the next arming reads the parameter again.
    pub(crate) fn reset(&mut self) {
        self.phase = Phase::Disarmed;
    }

    /// A take-off starts on the ground: the motor waits for the throw from
    /// now, detection on or off (ADR-0060 PN2). Waiting already: no change.
    pub(crate) fn wait(&mut self) {
        if !self.waiting() {
            self.phase = Phase::Waiting(None);
        }
    }

    /// One armed step at `t` with the forward specific force
    /// `accel_x_mps2`; whether the motor may run.
    pub(crate) fn update(&mut self, t: Timestamp, accel_x_mps2: f32, p: &FwLaunchParams) -> bool {
        if self.phase == Phase::Disarmed {
            self.phase = if p.detcn_on == 1 {
                Phase::Waiting(None)
            } else {
                Phase::Released
            };
        }
        if let Phase::Waiting(above) = self.phase {
            self.phase = if accel_x_mps2.is_finite() && accel_x_mps2 >= p.ac_thld_mps2 {
                let since = above.unwrap_or(t);
                if t.duration_since(since) >= params::seconds(p.ac_t_s) {
                    Phase::Detected(t)
                } else {
                    Phase::Waiting(Some(since))
                }
            } else {
                Phase::Waiting(None)
            };
        }
        if let Phase::Detected(at) = self.phase
            && t.duration_since(at) >= params::seconds(p.mot_del_s)
        {
            self.phase = Phase::Released;
        }
        self.phase == Phase::Released
    }

    /// Whether the plane is armed and still waits for its throw.
    pub(crate) fn waiting(&self) -> bool {
        matches!(self.phase, Phase::Waiting(_) | Phase::Detected(_))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(k: u64) -> Timestamp {
        Timestamp::from_micros(k * 1000)
    }

    fn on() -> FwLaunchParams {
        FwLaunchParams {
            detcn_on: 1,
            ..FwLaunchParams::default()
        }
    }

    #[test]
    fn off_by_default_the_motor_is_free_at_once() {
        let mut l = Launch::new();
        assert!(l.update(ms(0), 0.0, &FwLaunchParams::default()));
        assert!(!l.waiting());
    }

    #[test]
    fn on_the_motor_waits_for_a_throw_long_enough() {
        let p = on();
        let mut l = Launch::new();
        // In the hand, a short jolt is not a throw.
        for k in 0..100 {
            let a = if (40..60).contains(&k) { 40.0 } else { 0.0 };
            assert!(!l.update(ms(k), a, &p), "{k}");
        }
        assert!(l.waiting());
        // A throw: 50 ms above the threshold.
        let mut freed = None;
        for k in 100..200 {
            if l.update(ms(k), 50.0, &p) && freed.is_none() {
                freed = Some(k);
            }
        }
        assert_eq!(freed, Some(150));
        // Free until disarmed, whatever the acceleration.
        assert!(l.update(ms(300), 0.0, &p));
        l.reset();
        assert!(!l.update(ms(400), 0.0, &p));
    }

    #[test]
    fn the_motor_delay_runs_from_the_detection() {
        let p = FwLaunchParams {
            mot_del_s: 0.5,
            ..on()
        };
        let mut l = Launch::new();
        let mut freed = None;
        for k in 0..1000 {
            let a = if k < 200 { 50.0 } else { 0.0 };
            if l.update(ms(k), a, &p) && freed.is_none() {
                freed = Some(k);
            }
        }
        assert_eq!(freed, Some(550));
    }

    #[test]
    fn the_parameter_is_read_at_arming_not_in_flight() {
        let mut l = Launch::new();
        assert!(l.update(ms(0), 0.0, &FwLaunchParams::default()));
        // Turned on while flying: the motor stays free.
        assert!(l.update(ms(1), 0.0, &on()));
    }

    #[test]
    fn a_take_off_waits_for_the_throw_with_detection_off() {
        let p = FwLaunchParams::default();
        let mut l = Launch::new();
        assert!(l.update(ms(0), 0.0, &p));
        l.wait();
        assert!(l.waiting());
        assert!(!l.update(ms(1), 0.0, &p));
        // The throw (the parameters' threshold and time) frees it.
        let mut freed = None;
        for k in 10..200 {
            if l.update(ms(k), 50.0, &p) && freed.is_none() {
                freed = Some(k);
            }
        }
        assert_eq!(freed, Some(60));
        // Waiting already: a second call does not restart the count.
        let mut l = Launch::new();
        l.wait();
        let _ = l.update(ms(0), 50.0, &p);
        l.wait();
        assert!(l.update(ms(50), 50.0, &p));
    }

    #[test]
    fn a_non_finite_acceleration_is_not_a_throw() {
        let p = FwLaunchParams {
            ac_t_s: 0.0,
            ..on()
        };
        let mut l = Launch::new();
        assert!(!l.update(ms(0), f32::NAN, &p));
        assert!(!l.update(ms(1), f32::INFINITY, &p));
    }
}
