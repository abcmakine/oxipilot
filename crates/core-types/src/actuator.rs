// SPDX-License-Identifier: GPL-3.0-or-later
//! Actuator commands and saturation flags.

use crate::limits::{MAX_MOTORS, MAX_SERVOS};

/// Saturation information.
///
/// When the allocation layer cannot produce the requested force, it does **not silently
/// clip** it; it reports on which axis and by how much it fell short. The rate
/// controller uses this information to prevent integrator windup; if the saturation
/// information is lost, the vehicle makes a hard jump when it leaves saturation.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct SaturationFlags {
    /// Roll moment saturated.
    pub roll: bool,
    /// Pitch moment saturated.
    pub pitch: bool,
    /// Yaw moment saturated.
    pub yaw: bool,
    /// Thrust (vertical force) at the upper limit.
    pub thrust_upper: bool,
    /// Thrust at the lower limit.
    pub thrust_lower: bool,
}

impl SaturationFlags {
    /// Whether there is saturation on any axis.
    #[must_use]
    pub fn any(self) -> bool {
        self.roll || self.pitch || self.yaw || self.thrust_upper || self.thrust_lower
    }

    /// Whether there is saturation on any of the moment axes.
    ///
    /// Moment saturation directly affects attitude control; thrust saturation affects
    /// only altitude control. The two are handled separately because the
    /// priority order differs: moment always comes before thrust.
    #[must_use]
    pub fn any_torque(self) -> bool {
        self.roll || self.pitch || self.yaw
    }
}

/// Command set to be written to the actuators.
///
/// Motor channels are in `[0, 1]`, servo channels in `[-1, 1]`. Translation to a protocol
/// (DShot, PWM, OneShot) is the driver layer's job: the core does not know the physical
/// protocol.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct ActuatorSet {
    /// Motor commands, `[0, 1]`.
    pub motors: [f32; MAX_MOTORS],
    /// Servo commands, `[-1, 1]`.
    pub servos: [f32; MAX_SERVOS],
    /// Number of motors actually used.
    pub motor_count: u8,
    /// Number of servos actually used.
    pub servo_count: u8,
    /// Saturation that occurred during allocation.
    pub saturation: SaturationFlags,
}

impl Default for ActuatorSet {
    fn default() -> Self {
        Self::disarmed()
    }
}

impl ActuatorSet {
    /// All motors stop, servos neutral.
    ///
    /// This is the **aircraft** default for disarm and failsafe. For fixed-wing and
    /// ground/sea vehicles the safe state is different (e.g. a brake for a rover,
    /// a specific control-surface position for a fixed-wing); the vehicle plugin
    /// defines it with `safe_state()`.
    #[must_use]
    pub const fn disarmed() -> Self {
        Self {
            motors: [0.0; MAX_MOTORS],
            servos: [0.0; MAX_SERVOS],
            motor_count: 0,
            servo_count: 0,
            saturation: SaturationFlags {
                roll: false,
                pitch: false,
                yaw: false,
                thrust_upper: false,
                thrust_lower: false,
            },
        }
    }

    /// Writes one motor command safely (an out-of-bounds index is ignored).
    pub fn set_motor(&mut self, idx: usize, value: f32) {
        if idx < MAX_MOTORS {
            self.motors[idx] = clamp(value, 0.0, 1.0);
            if idx >= self.motor_count as usize {
                // Since MAX_MOTORS < 255 saturation is practically impossible; still,
                // no panic path is left.
                self.motor_count = u8::try_from(idx + 1).unwrap_or(u8::MAX);
            }
        }
    }

    /// Writes one servo command safely.
    pub fn set_servo(&mut self, idx: usize, value: f32) {
        if idx < MAX_SERVOS {
            self.servos[idx] = clamp(value, -1.0, 1.0);
            if idx >= self.servo_count as usize {
                self.servo_count = u8::try_from(idx + 1).unwrap_or(u8::MAX);
            }
        }
    }

    /// Clips all values to the valid range and pulls `NaN` values to the safe
    /// side.
    ///
    /// Applied unconditionally on the `step()` output: a `NaN` motor command reaching
    /// the ESC is a situation in which the ESC's behaviour is undefined, and
    /// it must never happen.
    pub fn sanitize(&mut self) {
        for m in &mut self.motors {
            *m = if m.is_nan() { 0.0 } else { clamp(*m, 0.0, 1.0) };
        }
        for s in &mut self.servos {
            *s = if s.is_nan() {
                0.0
            } else {
                clamp(*s, -1.0, 1.0)
            };
        }
    }

    /// Slice of the motor commands in use.
    #[must_use]
    pub fn active_motors(&self) -> &[f32] {
        let n = (self.motor_count as usize).min(MAX_MOTORS);
        &self.motors[..n]
    }

    /// Slice of the servo commands in use.
    #[must_use]
    pub fn active_servos(&self) -> &[f32] {
        let n = (self.servo_count as usize).min(MAX_SERVOS);
        &self.servos[..n]
    }
}

/// Clipping helper. Written by hand because the panic behaviour of `f32::clamp` is
/// undefined for inputs containing `NaN`.
fn clamp(v: f32, lo: f32, hi: f32) -> f32 {
    if v < lo {
        lo
    } else if v > hi {
        hi
    } else {
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disarm_zeroes_everything() {
        let a = ActuatorSet::disarmed();
        assert!(a.motors.iter().all(|m| *m == 0.0));
        assert!(a.servos.iter().all(|s| *s == 0.0));
        assert_eq!(a.motor_count, 0);
        assert!(!a.saturation.any());
    }

    #[test]
    fn motor_range_is_clipped() {
        let mut a = ActuatorSet::disarmed();
        a.set_motor(0, 1.7);
        a.set_motor(1, -0.4);
        assert_eq!(a.motors[0], 1.0);
        assert_eq!(a.motors[1], 0.0);
        assert_eq!(a.motor_count, 2);
    }

    #[test]
    fn servo_can_be_negative() {
        let mut a = ActuatorSet::disarmed();
        a.set_servo(0, -2.0);
        assert_eq!(a.servos[0], -1.0);
        a.set_servo(1, 0.35);
        assert_eq!(a.servos[1], 0.35);
        assert_eq!(a.servo_count, 2);
    }

    #[test]
    fn out_of_bounds_index_does_not_panic() {
        let mut a = ActuatorSet::disarmed();
        a.set_motor(MAX_MOTORS + 3, 0.5);
        a.set_servo(MAX_SERVOS + 1, 0.5);
        assert_eq!(a.motor_count, 0);
        assert_eq!(a.servo_count, 0);
    }

    #[test]
    fn nan_does_not_reach_the_esc() {
        let mut a = ActuatorSet::disarmed();
        a.motors[0] = f32::NAN;
        a.servos[0] = f32::NAN;
        a.motors[1] = 5.0;
        a.sanitize();
        assert_eq!(a.motors[0], 0.0);
        assert_eq!(a.servos[0], 0.0);
        assert_eq!(a.motors[1], 1.0);
    }

    #[test]
    fn moment_saturation_is_separate_from_thrust() {
        let s = SaturationFlags {
            thrust_upper: true,
            ..SaturationFlags::default()
        };
        assert!(s.any());
        assert!(!s.any_torque());
    }

    #[test]
    fn active_slices() {
        let mut a = ActuatorSet::disarmed();
        a.set_motor(3, 0.5);
        assert_eq!(a.active_motors().len(), 4);
        assert_eq!(a.active_servos().len(), 0);
    }
}
