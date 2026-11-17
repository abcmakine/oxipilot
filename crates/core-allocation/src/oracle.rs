// SPDX-License-Identifier: GPL-3.0-or-later
//! The mixer before ADR-0019, kept unchanged as a test oracle: the
//! effectiveness-matrix mixer must give the same motors in the default
//! airmode.

use super::min_max;
use core_types::{SaturationFlags, Vec3};
use core_vehicle::{MAX_FRAME_MOTORS, MultirotorParams};

/// What the old mixer gave: motor thrusts (N) and saturation flags.
pub struct Old {
    pub thrust_n: [f32; MAX_FRAME_MOTORS],
    pub sat: SaturationFlags,
}

/// The old `allocate_quad_x` (ADR-0016 §2), without the command conversion.
pub fn allocate_quad_x(
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    idle_cmd: f32,
) -> Old {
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

    let (mut sxx, mut syy, mut sxy) = (0.0f32, 0.0f32, 0.0f32);
    for &(x, y, _) in g {
        sxx += y * y;
        syy += x * x;
        sxy -= x * y;
    }
    let a2 = a_m * a_m;
    let (sxx, syy, sxy) = (sxx * a2, syy * a2, sxy * a2);
    let det = sxx * syy - sxy * sxy;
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
    let c_req = fin(collective_n) / nf;
    let c = c_req.clamp(t_min - lo, (t_max - hi).max(t_min - lo));
    if c > c_req {
        sat.thrust_lower = true;
    } else if c < c_req {
        sat.thrust_upper = true;
    }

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

    let mut t = [0.0f32; MAX_FRAME_MOTORS];
    for i in 0..n {
        t[i] = (c + rp[i] + yw[i] * s_yaw).clamp(t_min, t_max);
    }
    Old { thrust_n: t, sat }
}
