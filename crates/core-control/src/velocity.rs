// SPDX-License-Identifier: BSD-3-Clause
//! Velocity PI controllers: the vertical speed (climb rate) and the
//! horizontal speed (NED north/east).

use crate::clamp_sym;
use core_types::SaturationFlags;

/// Vertical-speed (up positive) PI controller; the output is the requested upward acceleration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ClimbRateController {
    kp: f32,
    ki: f32,
    integ: f32,
    integ_max: f32,
}

impl ClimbRateController {
    /// Multicopter default.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            kp: 3.0,
            ki: 1.0,
            integ: 0.0,
            integ_max: 4.0,
        }
    }

    /// Resets the integrator.
    pub fn reset(&mut self) {
        self.integ = 0.0;
    }

    /// The proportional gain, (m/s²) per (m/s).
    #[must_use]
    pub const fn kp(&self) -> f32 {
        self.kp
    }

    /// Requested upward acceleration, m/s². `sat` is the saturation of the previous allocation: thrust
    /// at its limit means the integrator does not grow in that direction (no windup).
    pub fn update(
        &mut self,
        sp_up_mps: f32,
        climb_mps: f32,
        dt_s: f32,
        sat: SaturationFlags,
    ) -> f32 {
        let e = sp_up_mps - climb_mps;
        if !e.is_finite() {
            return 0.0;
        }
        let blocked = (e > 0.0 && sat.thrust_upper) || (e < 0.0 && sat.thrust_lower);
        if !blocked {
            self.integ = clamp_sym(self.integ + self.ki * e * dt_s, self.integ_max);
        }
        self.kp * e + self.integ
    }
}

/// Horizontal-speed (NED north/east) PI controller; the output is the
/// requested horizontal acceleration. As PX4's velocity controller it has
/// no acceleration limit of its own: the tilt limit (`tilt_from_accel`)
/// bounds it, and its saturation flag stops the integrator (DL122).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HorizontalVelocityController {
    kp: f32,
    ki: f32,
    integ: [f32; 2],
    integ_max: f32,
}

impl HorizontalVelocityController {
    /// Multicopter default.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            kp: 2.0,
            ki: 0.6,
            integ: [0.0; 2],
            integ_max: 3.0,
        }
    }

    /// Resets the integrator.
    pub fn reset(&mut self) {
        self.integ = [0.0; 2];
    }

    /// The integrator `[north, east]`, m/s².
    #[must_use]
    pub const fn integrator(&self) -> [f32; 2] {
        self.integ
    }

    /// Requested horizontal acceleration `[north, east]`, m/s², to which the
    /// caller adds its feedforward and applies the tilt limit.
    /// `saturated`: the tilt limit was reached in the previous step; then the
    /// integrator does not grow (no windup), each axis may still shrink
    /// towards zero (an error that unwinds it is taken).
    pub fn update(
        &mut self,
        sp_ne: [f32; 2],
        v_ne: [f32; 2],
        dt_s: f32,
        saturated: bool,
    ) -> [f32; 2] {
        let e = [sp_ne[0] - v_ne[0], sp_ne[1] - v_ne[1]];
        if !(e[0].is_finite() && e[1].is_finite()) {
            return [0.0; 2];
        }
        for (i, ei) in self.integ.iter_mut().zip(e) {
            let next = clamp_sym(*i + self.ki * ei * dt_s, self.integ_max);
            if !saturated || next.abs() < i.abs() {
                *i = next;
            }
        }
        [
            self.kp * e[0] + self.integ[0],
            self.kp * e[1] + self.integ[1],
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn climb_integrator_does_not_grow_in_saturation() {
        let mut v = ClimbRateController::multirotor_default();
        let sat = SaturationFlags {
            thrust_upper: true,
            ..SaturationFlags::default()
        };
        for _ in 0..1000 {
            let _ = v.update(2.0, 0.0, 1e-3, sat);
        }
        assert_eq!(v.integ, 0.0);
        let _ = v.update(2.0, 0.0, 1e-3, SaturationFlags::default());
        assert!(v.integ > 0.0);
    }

    #[test]
    fn horizontal_speed_integrator_does_not_grow_in_saturation() {
        let mut v = HorizontalVelocityController::multirotor_default();
        for _ in 0..1000 {
            let _ = v.update([10.0, 0.0], [0.0, 0.0], 1e-3, true);
        }
        assert_eq!(v.integ, [0.0; 2]);
        // No limit of its own: the tilt limit bounds it.
        let a = v.update([10.0, 0.0], [0.0, 0.0], 1e-3, false);
        assert!(a[0] > 19.9, "{a:?}");
        assert_eq!(v.update([f32::NAN, 0.0], [0.0, 0.0], 1e-3, false), [0.0; 2]);
    }

    #[test]
    fn a_saturated_horizontal_integrator_unwinds_but_does_not_grow() {
        let mut v = HorizontalVelocityController::multirotor_default();
        for _ in 0..1000 {
            let _ = v.update([2.0, -2.0], [0.0, 0.0], 1e-3, false);
        }
        let wound = v.integ;
        assert!(wound[0] > 1.0 && wound[1] < -1.0, "{wound:?}");
        // Saturated: north's error now unwinds it and is taken; east's
        // error still winds it further and is not.
        let _ = v.update([-1.0, -3.0], [0.0, 0.0], 0.1, true);
        assert!(v.integ[0] < wound[0], "{:?}", v.integ);
        assert!((v.integ[1] - wound[1]).abs() < 1e-6, "{:?}", v.integ);
    }
}
