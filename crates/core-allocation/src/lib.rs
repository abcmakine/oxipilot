// SPDX-License-Identifier: GPL-3.0-or-later
//! Control allocation (mixer) and saturation handling.
//!
//! The requested generalized force (collective thrust + body moment) is converted to motor
//! thrusts, then to normalized commands. When the motors do not fit in the `[t_min, t_max]`
//! range, the requested force is **not silently clipped**: axes are sacrificed in
//! priority order, and which axis was sacrificed is reported through [`SaturationFlags`].
//! INDI and the vertical-speed loop use these flags to prevent windup.
//!
//! # Priority (plan: "moment always comes before thrust")
//!
//! 1. **Roll/pitch**: holding attitude keeps the vehicle in the air. If it does not fit,
//!    it is scaled down proportionally (direction is kept).
//! 2. **Collective thrust**: shifted to make room for roll/pitch.
//! 3. **Yaw**: the weakest axis; scaled down to the remaining headroom.

#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_types::{ActuatorSet, SaturationFlags, Vec3, Wrench};
use core_vehicle::{MAX_FRAME_MOTORS, MultirotorParams};

/// Allocation result.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Allocation {
    /// Motor commands (`motor_count` filled) and saturation flags.
    pub actuators: ActuatorSet,
    /// Commanded motor thrusts, N (the frame's motors are filled).
    pub thrust_n: [f32; MAX_FRAME_MOTORS],
    /// Force/moment these thrusts actually produce (body frame).
    pub achieved: Wrench,
}

/// Multirotor allocation for the frame in `p` (the name is historical).
///
/// `collective_n`: requested total upward thrust (N). `torque_nm`: requested body
/// moment. `idle_cmd`: lowest normalized command the motors will not drop below
/// while armed (so the propellers do not stop in the air).
///
/// If an input is `NaN`, that component counts as zero; the output is always finite.
#[must_use]
pub fn allocate_quad_x(
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    idle_cmd: f32,
) -> Allocation {
    let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
    let tq = Vec3::new(fin(torque_nm.x), fin(torque_nm.y), fin(torque_nm.z));
    let t_max = p.max_thrust_n.max(0.0);
    let t_min = p.cmd_to_thrust(fin(idle_cmd)).min(t_max);
    let avail = t_max - t_min;
    let a_m = p.arm_m;
    let k = p.yaw_moment_per_thrust_m;
    let g = p.frame.geometry();
    let n = g.len();
    #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
    let nf = n as f32;
    let mut sat = SaturationFlags::default();

    // Least-squares inverse of the frame's roll/pitch effectiveness (2x2,
    // `sum b b^T` with b = (-y, x) * arm); every frame here is balanced, so
    // yaw is decoupled and is `s * tz / (n k)`. For a quad X this is the
    // original `(-sy tx + sx ty) / (4 r)`.
    let (mut sxx, mut syy, mut sxy) = (0.0f32, 0.0f32, 0.0f32);
    for &(x, y, _) in g {
        sxx += y * y;
        syy += x * x;
        sxy -= x * y;
    }
    let a2 = a_m * a_m;
    let (sxx, syy, sxy) = (sxx * a2, syy * a2, sxy * a2);
    let det = sxx * syy - sxy * sxy;
    // u = M^-1 (tx, ty)
    let (ux, uy) = if det.abs() > 1e-12 {
        (
            (syy * tq.x - sxy * tq.y) / det,
            (sxx * tq.y - sxy * tq.x) / det,
        )
    } else {
        (0.0, 0.0)
    };
    let mut rp = [0.0f32; MAX_FRAME_MOTORS];
    let mut yw = [0.0f32; MAX_FRAME_MOTORS];
    for (i, &(x, y, s)) in g.iter().enumerate() {
        rp[i] = -y * a_m * ux + x * a_m * uy;
        yw[i] = if k > 0.0 { s * tq.z / (nf * k) } else { 0.0 };
    }

    // 1. The roll/pitch difference must fit in the motor range.
    let (lo, hi) = min_max(&rp[..n]);
    let span = hi - lo;
    if span > avail {
        let s = if span > 0.0 { avail / span } else { 0.0 };
        for v in &mut rp[..n] {
            *v *= s;
        }
        sat.roll = tq.x != 0.0;
        sat.pitch = tq.y != 0.0;
    }
    let (lo, hi) = min_max(&rp[..n]);
    // 2. Collective is shifted to make room for roll/pitch.
    let c_req = fin(collective_n) / nf;
    let c = c_req.clamp(t_min - lo, (t_max - hi).max(t_min - lo));
    if c > c_req {
        sat.thrust_lower = true;
    } else if c < c_req {
        sat.thrust_upper = true;
    }

    // 3. Yaw is fitted into the remaining headroom.
    let mut s_yaw: f32 = 1.0;
    for i in 0..n {
        let base = c + rp[i];
        let room = if yw[i] > 0.0 {
            t_max - base
        } else {
            base - t_min
        };
        let need = yw[i].abs();
        if need > 0.0 {
            s_yaw = s_yaw.min((room / need).max(0.0));
        }
    }
    if s_yaw < 1.0 {
        sat.yaw = true;
    }

    let mut a = ActuatorSet::disarmed();
    let mut t = [0.0f32; MAX_FRAME_MOTORS];
    for i in 0..n {
        t[i] = (c + rp[i] + yw[i] * s_yaw).clamp(t_min, t_max);
        a.set_motor(i, p.thrust_to_cmd(t[i]));
    }
    a.saturation = sat;
    a.sanitize();

    Allocation {
        actuators: a,
        thrust_n: t,
        achieved: Wrench {
            force_n: Vec3::new(0.0, 0.0, -t[..n].iter().sum::<f32>()),
            torque_nm: p.torque_from_thrusts(&t[..n]),
        },
    }
}

fn min_max(v: &[f32]) -> (f32, f32) {
    v.iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), &x| {
            (lo.min(x), hi.max(x))
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDLE: f32 = 0.08;

    fn p() -> MultirotorParams {
        MultirotorParams::quad_x_2kg()
    }

    fn close(a: Vec3, b: Vec3, tol: f32) -> bool {
        (a - b).max_abs() < tol
    }

    #[test]
    fn every_frame_produces_the_requested_torque_and_thrust() {
        for f in core_vehicle::Frame::ALL {
            let p = MultirotorParams::reference_on(f);
            let tq = Vec3::new(0.3, -0.2, 0.05);
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let collective = 5.0 * f.motors() as f32;
            let a = allocate_quad_x(&p, collective, tq, IDLE);
            assert!(
                !a.actuators.saturation.any(),
                "{f:?}: {:?}",
                a.actuators.saturation
            );
            assert!(
                close(a.achieved.torque_nm, tq, 1e-4),
                "{f:?}: {:?}",
                a.achieved
            );
            assert!((a.achieved.force_n.z + collective).abs() < 1e-3, "{f:?}");
            assert_eq!(usize::from(a.actuators.motor_count), f.motors());
        }
    }

    #[test]
    fn unsaturated_request_is_produced_exactly() {
        let tq = Vec3::new(0.3, -0.2, 0.05);
        let a = allocate_quad_x(&p(), 20.0, tq, IDLE);
        assert!(
            !a.actuators.saturation.any(),
            "{:?}",
            a.actuators.saturation
        );
        assert!(close(a.achieved.torque_nm, tq, 1e-4), "{:?}", a.achieved);
        assert!((a.achieved.force_n.z + 20.0).abs() < 1e-4);
        assert_eq!(a.actuators.motor_count, 4);
    }

    #[test]
    fn excessive_roll_request_is_scaled_down_keeping_direction() {
        let tq = Vec3::new(50.0, 25.0, 0.0);
        let a = allocate_quad_x(&p(), 20.0, tq, IDLE);
        let s = a.actuators.saturation;
        assert!(s.roll && s.pitch);
        let m = a.achieved.torque_nm;
        // Direction is kept: roll/pitch ratio is 2.
        assert!((m.x / m.y - 2.0).abs() < 1e-3, "{m:?}");
        assert!(a.thrust_n.iter().all(|t| *t >= 0.0 && *t <= 12.0));
    }

    #[test]
    fn yaw_is_sacrificed_for_roll_pitch() {
        // Almost full throttle + large roll + large yaw: yaw shrinks, roll stays.
        let tq = Vec3::new(1.5, 0.0, 1.0);
        let a = allocate_quad_x(&p(), 44.0, tq, IDLE);
        let s = a.actuators.saturation;
        assert!(s.yaw && !s.roll, "{s:?}");
        assert!((a.achieved.torque_nm.x - 1.5).abs() < 1e-3);
        assert!(a.achieved.torque_nm.z < 1.0);
    }

    #[test]
    fn thrust_is_raised_for_moment_at_low_throttle_and_reported() {
        let a = allocate_quad_x(&p(), 0.0, Vec3::new(0.5, 0.0, 0.0), IDLE);
        assert!(a.actuators.saturation.thrust_lower);
        assert!((a.achieved.torque_nm.x - 0.5).abs() < 1e-3);
        assert!(
            a.actuators
                .active_motors()
                .iter()
                .all(|c| *c >= IDLE - 1e-6)
        );
    }

    #[test]
    fn invalid_input_produces_finite_output() {
        let a = allocate_quad_x(
            &p(),
            f32::NAN,
            Vec3::new(f32::INFINITY, 0.0, f32::NAN),
            IDLE,
        );
        assert!(a.actuators.motors.iter().all(|m| m.is_finite()));
        assert!(a.thrust_n.iter().all(|t| t.is_finite()));
    }
}
