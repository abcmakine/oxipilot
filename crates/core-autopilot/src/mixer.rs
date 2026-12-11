// SPDX-License-Identifier: BSD-3-Clause
//! The mixer the core allocates with: the vehicle's effectiveness matrix
//! (a multirotor's normalised unit vehicle, a plane's airframe table) and
//! its torque authority per axis.

use crate::*;

/// The mixer of `v`: a multirotor's from its unit vehicle, a plane's from
/// its airframe table (ADR-0052).
pub(crate) fn vehicle_mixer(v: &Vehicle) -> Result<Mixer, MixerError> {
    #[cfg(feature = "plane")]
    if let Some(p) = v.plane() {
        return Mixer::new(&p.airframe.effectiveness());
    }
    Mixer::new(&unit_vehicle(v).effectiveness())
}

/// The normalised vehicle the mixer works in (ADR-0030): the frame of
/// `v`, every motor's full thrust 1, the lever 1, the yaw moment per
/// thrust 1 with the sign of `v`'s (negative: the rotors turn the other way
/// from the frame table, ADR-0024 / the board file's spin). Nothing of
/// `v`'s size or mass reaches the control path.
pub(crate) fn unit_vehicle(v: &Vehicle) -> MultirotorParams {
    // A plane has none; its mixer is its airframe's (`vehicle_mixer`).
    let p = v.multirotor().unwrap_or_else(MultirotorParams::quad_x_2kg);
    MultirotorParams {
        arm_m: 1.0,
        max_thrust_n: 1.0,
        yaw_moment_per_thrust_m: if p.yaw_moment_per_thrust_m < 0.0 {
            -1.0
        } else {
            1.0
        },
        ..p
    }
}

/// Mixer units per unit of normalised torque about each axis, PX4's
/// normalisation of its mixing matrix (clean-room log 2026-11-19): roll and
/// pitch share one scale, the larger of `sqrt(Σ m_i² / (k / 2))` over each
/// column's `k` non-zero entries, so a roll demand of 1 moves each motor
/// of a quad X by about 0.71; yaw by its largest entry, so a yaw demand of
/// 1 moves the motors by up to 1. A missing mixer or axis gives 0 (no
/// torque).
pub(crate) fn authority(mixer: &Result<Mixer, MixerError>) -> Vec3 {
    let Ok(m) = mixer else {
        return Vec3::ZERO;
    };
    let scale = |axis: Axis| {
        let (mut sum, mut k, mut max) = (0.0f32, 0u8, 0.0f32);
        for i in 0..m.actuators() {
            let v = m.mix(i, axis);
            if v.abs() > 1e-3 {
                sum += v * v;
                k += 1;
            }
            max = max.max(v);
        }
        (sum, f32::from(k), max)
    };
    let rms = |(sum, k, _): (f32, f32, f32)| {
        if k > 0.0 {
            libm::sqrtf(sum / (0.5 * k))
        } else {
            0.0
        }
    };
    let rp = rms(scale(Axis::Roll)).max(rms(scale(Axis::Pitch)));
    let y = scale(Axis::Yaw).2;
    let inv = |v: f32| {
        if v > 1e-6 && v.is_finite() {
            1.0 / v
        } else {
            0.0
        }
    };
    Vec3::new(inv(rp), inv(rp), inv(y))
}
