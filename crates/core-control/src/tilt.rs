// SPDX-License-Identifier: BSD-3-Clause
//! Tilt geometry: roll/pitch from a horizontal acceleration, the
//! tilt-compensated collective, an attitude from Euler angles.

use core_math::QuatExt;
use core_types::{Quat, Vec3};

/// Roll/pitch angles, rad, from the requested horizontal acceleration (NED, m/s²).
///
/// The acceleration is first rotated into the yaw frame (forward, right); forward acceleration puts the nose down
/// (negative pitch), acceleration to the right requires rolling right (positive roll). Total tilt
/// is limited by `max_tilt_rad`; if it was limited, the third value is `true`.
#[must_use]
pub fn tilt_from_accel(
    accel_ne: [f32; 2],
    yaw_rad: f32,
    g: f32,
    max_tilt_rad: f32,
) -> (f32, f32, bool) {
    let (s, c) = (libm::sinf(yaw_rad), libm::cosf(yaw_rad));
    let fwd = c * accel_ne[0] + s * accel_ne[1];
    let right = -s * accel_ne[0] + c * accel_ne[1];
    let mut pitch = -libm::atan2f(fwd, g);
    let mut roll = libm::atan2f(right, g);
    let tilt = libm::sqrtf(roll * roll + pitch * pitch);
    let sat = tilt > max_tilt_rad;
    if sat {
        let k = max_tilt_rad / tilt;
        roll *= k;
        pitch *= k;
    }
    if roll.is_finite() && pitch.is_finite() {
        (roll, pitch, sat)
    } else {
        (0.0, 0.0, false)
    }
}

/// Tilt-compensated collective thrust: when level `m·(g + a_up)`; when tilted, it is increased so the vertical
/// component is preserved (tilt is limited at 45°).
#[must_use]
pub fn tilt_compensated_thrust(mass_kg: f32, g: f32, accel_up: f32, att: Quat) -> f32 {
    tilt_compensate(mass_kg * (g + accel_up), att)
}

/// Collective thrust whose vertical component is `vertical` (tilt limited at 45°;
/// a negative request is pulled to zero). Same unit in and out: newtons,
/// or the normalised collective `core-autopilot` passes.
#[must_use]
pub fn tilt_compensate(vertical: f32, att: Quat) -> f32 {
    // In NED, the world z component of the body -z (thrust direction) vector: -1 when level.
    let up_body_z = att.rotate(Vec3::new(0.0, 0.0, -1.0)).z;
    let cos_tilt = (-up_body_z).max(core::f32::consts::FRAC_1_SQRT_2);
    let t = vertical / cos_tilt;
    if t.is_finite() { t.max(0.0) } else { 0.0 }
}

/// Attitude from roll/pitch/yaw angles (rad). Yaw is about the world z axis.
#[must_use]
pub fn attitude_from_euler(roll: f32, pitch: f32, yaw: f32) -> Quat {
    Quat::from_euler(roll, pitch, yaw).normalize()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn forward_acceleration_is_nose_down_right_acceleration_is_roll_right() {
        // Yaw 0: north = forward.
        let (r, p, sat) = tilt_from_accel([2.0, 0.0], 0.0, 9.8, 0.5);
        assert!(p < -0.1 && r.abs() < 1e-6 && !sat, "{r} {p}");
        let (r, p, _) = tilt_from_accel([0.0, 2.0], 0.0, 9.8, 0.5);
        assert!(r > 0.1 && p.abs() < 1e-6, "{r} {p}");
        // Yaw 90° (facing east): acceleration to the east means forward.
        let (r, p, _) = tilt_from_accel([0.0, 2.0], core::f32::consts::FRAC_PI_2, 9.8, 0.5);
        assert!(p < -0.1 && r.abs() < 1e-5, "{r} {p}");
    }

    #[test]
    fn tilt_limit_keeps_the_direction() {
        let (r, p, sat) = tilt_from_accel([20.0, 20.0], 0.0, 9.8, 0.3);
        assert!(sat);
        assert!((libm::sqrtf(r * r + p * p) - 0.3).abs() < 1e-5);
        assert!((r + p).abs() < 1e-5, "north-east: roll = -pitch");
    }

    #[test]
    fn tilt_compensation() {
        let t0 = tilt_compensated_thrust(2.0, 9.8, 0.0, Quat::IDENTITY);
        assert!((t0 - 19.6).abs() < 1e-4);
        let t30 = tilt_compensated_thrust(
            2.0,
            9.8,
            0.0,
            attitude_from_euler(core::f32::consts::FRAC_PI_6, 0.0, 0.0),
        );
        assert!((t30 - 19.6 / 0.866).abs() < 0.01, "{t30}");
        // Limit: at 80° tilt it stays with 45° compensation.
        let t80 = tilt_compensated_thrust(2.0, 9.8, 0.0, attitude_from_euler(1.4, 0.0, 0.0));
        assert!((t80 - 19.6 * core::f32::consts::SQRT_2).abs() < 0.01);
    }
}
