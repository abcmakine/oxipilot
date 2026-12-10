// SPDX-License-Identifier: BSD-3-Clause
//! Nominal prediction and covariance prediction, written by hand in block
//! form (ADR-0041 part 5, decision 2).
//!
//! The transition is `F = I + E` with four non-zero 3x3 blocks in `E`:
//!
//! ```text
//! attitude <- gyro bias    -R dt
//! velocity <- attitude     -[a]x,   a = R (dv_m - b_a dt)
//! velocity <- accel bias   -R dt
//! position <- velocity      I dt
//! ```
//!
//! `R` is the attitude before the step. Only the nine kinematic rows of
//! `F` differ from the identity, so `P+ = F P F^T + Q` is done in place:
//!
//! 1. `A = F P`: rows 0..9 of every column are replaced by `F` applied to
//!    that column (position first, then velocity, then attitude, so that
//!    each reads the old values it needs). Rows 9.. are unchanged.
//! 2. `P+ = A F^T`: `F^T` changes only columns 0..9, so the 9x9 corner is
//!    replaced by `F` applied to each of its rows (same order); the
//!    columns 9.. of rows 0..9 are already final.
//! 3. The lower-left block is mirrored from the upper-right one and the
//!    9x9 corner is made exactly symmetric.
//! 4. `Q` is added (ADR-0041 part 5, "Process noise").
//!
//! No scratch matrix: the work is `54 N + 486` flops plus the noise.
//! [`predict_dense`] is the reference (a full `F P F^T`), used by the
//! tests and the host timing only.

// Plain index loops over the matrix, as ADR-0026 asks of per-step code.
#![allow(clippy::needless_range_loop)]

use super::state::{ACCEL_BIAS, ATT, GYRO_BIAS, KIN, Layout, Nominal, POS, VEL};
use core_math::QuatExt;
use core_types::{Quat, Vec3};

/// Standard gravity, m/s^2 (EKF2's `CONSTANTS_ONE_G`).
pub const GRAVITY_MPS2: f32 = 9.806_65;

/// A covariance matrix of `N` error states, full storage (ADR-0041 part 4,
/// RAM table: 2304 B for 24 states).
pub type Cov<const N: usize> = [[f32; N]; N];

/// One filter period's down-sampled IMU increment (body frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuDelta {
    /// Delta angle, rad.
    pub dtheta_rad: Vec3,
    /// Delta velocity, m/s.
    pub dvel_mps: Vec3,
    /// Length of the period, s.
    pub dt_s: f32,
}

/// Process noise settings, with EKF2's defaults (ADR-0041 part 2, "Main
/// parameters"; DL69). Parameters arrive in E7.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Noise {
    /// `EKF2_GYR_NOISE`, rad/s.
    pub gyr_rps: f32,
    /// `EKF2_ACC_NOISE` per body axis, m/s^2 (an axis is inflated while
    /// clipped, E2).
    pub acc_mps2: Vec3,
    /// `EKF2_GYR_B_NOISE`, rad/s^2.
    pub gyr_bias_rps2: f32,
    /// `EKF2_ACC_B_NOISE`, m/s^3.
    pub acc_bias_mps3: f32,
    /// `EKF2_MAG_E_NOISE`, gauss/s.
    pub mag_earth_gps: f32,
    /// `EKF2_MAG_B_NOISE`, gauss/s.
    pub mag_body_gps: f32,
    /// `EKF2_WIND_NSD`, m/s^2/sqrt(Hz).
    pub wind_nsd: f32,
    /// `EKF2_MAG_NOISE`, gauss: the field states get process noise only
    /// while their variance is below its square (EKF2).
    pub mag_noise_gauss: f32,
}

impl Noise {
    /// EKF2's defaults.
    pub const EKF2: Self = Self {
        gyr_rps: 0.015,
        acc_mps2: Vec3::new(0.35, 0.35, 0.35),
        gyr_bias_rps2: 0.001,
        acc_bias_mps3: 0.003,
        mag_earth_gps: 0.001,
        mag_body_gps: 0.0001,
        wind_nsd: 0.05,
        mag_noise_gauss: 0.05,
    };
}

/// States held this period: no process noise (EKF2's inhibition; the
/// zeroing of their cross-covariances is the control logic's, E2).
/// The terrain state is always held in E1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Inhibit {
    /// Earth field and body field bias.
    pub mag: bool,
    /// Wind.
    pub wind: bool,
}

/// What the covariance prediction needs from the state and the IMU.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transition {
    /// `R(q)`, body to NED, row-major.
    pub r: [[f32; 3]; 3],
    /// `R dt`.
    pub r_dt: [[f32; 3]; 3],
    /// `a = R (dv_m - b_a dt)`, m/s.
    pub a: [f32; 3],
    /// Period, s.
    pub dt: f32,
}

/// The transition's ingredients at the state before the step.
#[must_use]
pub fn transition<const N: usize>(x: &Nominal<N>, d: &ImuDelta) -> Transition {
    let r = x.q.to_mat3().m;
    let dt = d.dt_s;
    let ba = x.accel_bias_mps2();
    let u = [
        d.dvel_mps.x - ba.x * dt,
        d.dvel_mps.y - ba.y * dt,
        d.dvel_mps.z - ba.z * dt,
    ];
    let mut r_dt = [[0.0; 3]; 3];
    let mut a = [0.0; 3];
    for i in 0..3 {
        for k in 0..3 {
            r_dt[i][k] = r[i][k] * dt;
            a[i] += r[i][k] * u[k];
        }
    }
    Transition { r, r_dt, a, dt }
}

/// The nominal prediction (ADR-0041 part 5): `q+ = q dq(dtheta - b_g dt)`,
/// `v+ = v + R(q+) (dv - b_a dt) + g dt`, `p+ = p + v dt`; every other state
/// unchanged.
#[must_use]
pub fn predict_state<const N: usize>(x: &Nominal<N>, d: &ImuDelta) -> Nominal<N> {
    let dt = d.dt_s;
    let bg = x.gyro_bias_rps();
    let ba = x.accel_bias_mps2();
    let dth = Vec3::new(
        d.dtheta_rad.x - bg.x * dt,
        d.dtheta_rad.y - bg.y * dt,
        d.dtheta_rad.z - bg.z * dt,
    );
    let u = Vec3::new(
        d.dvel_mps.x - ba.x * dt,
        d.dvel_mps.y - ba.y * dt,
        d.dvel_mps.z - ba.z * dt,
    );
    let v = x.vel_ned_mps();
    let p = x.pos_ned_m();
    let mut out = *x;
    out.q = x.q.compose(Quat::from_rotvec(dth)).normalize();
    // The down-sampler gives `dv` in the period's end frame: it is rotated
    // with the updated attitude (EKF2 updates the quaternion first).
    let ru = out.q.rotate(u);
    out.set_v3(
        VEL,
        Vec3::new(v.x + ru.x, v.y + ru.y, v.z + ru.z + GRAVITY_MPS2 * dt),
    );
    out.set_v3(
        POS,
        Vec3::new(p.x + v.x * dt, p.y + v.y * dt, p.z + v.z * dt),
    );
    out
}

/// `F` applied to one column (or row) of the kinematic and bias entries:
/// `c[0..15]` in error-state order, `c[0..9]` replaced. 54 flops.
#[inline(always)]
fn apply_f(t: &Transition, c: &mut [f32; 15]) {
    let m = &t.r_dt;
    let a = &t.a;
    // position <- velocity (reads the old velocity)
    for i in 0..3 {
        c[POS + i] += t.dt * c[VEL + i];
    }
    // velocity <- attitude (-[a]x att = -a x att) and accel bias (-R dt)
    let (t0, t1, t2) = (c[ATT], c[ATT + 1], c[ATT + 2]);
    let (b0, b1, b2) = (c[ACCEL_BIAS], c[ACCEL_BIAS + 1], c[ACCEL_BIAS + 2]);
    c[VEL] -= (a[1] * t2 - a[2] * t1) + (m[0][0] * b0 + m[0][1] * b1 + m[0][2] * b2);
    c[VEL + 1] -= (a[2] * t0 - a[0] * t2) + (m[1][0] * b0 + m[1][1] * b1 + m[1][2] * b2);
    c[VEL + 2] -= (a[0] * t1 - a[1] * t0) + (m[2][0] * b0 + m[2][1] * b1 + m[2][2] * b2);
    // attitude <- gyro bias (-R dt)
    let (g0, g1, g2) = (c[GYRO_BIAS], c[GYRO_BIAS + 1], c[GYRO_BIAS + 2]);
    c[ATT] -= m[0][0] * g0 + m[0][1] * g1 + m[0][2] * g2;
    c[ATT + 1] -= m[1][0] * g0 + m[1][1] * g1 + m[1][2] * g2;
    c[ATT + 2] -= m[2][0] * g0 + m[2][1] * g1 + m[2][2] * g2;
}

/// Number of entries [`apply_f`] reads.
const COL: usize = ACCEL_BIAS + 3;

/// `P <- F P F^T + Q` in place, block form (module documentation).
pub fn predict<const N: usize>(p: &mut Cov<N>, t: &Transition, noise: &Noise, inhibit: Inhibit) {
    let _ = Nominal::<N>::LAYOUT;
    let mut c = [0.0f32; COL];
    // 1. A = F P: columns.
    for j in 0..N {
        for i in 0..COL {
            c[i] = p[i][j];
        }
        apply_f(t, &mut c);
        for i in 0..KIN {
            p[i][j] = c[i];
        }
    }
    // 2. P+ = A F^T: rows 0..9, columns 0..9.
    for r in 0..KIN {
        c.copy_from_slice(&p[r][..COL]);
        apply_f(t, &mut c);
        p[r][..KIN].copy_from_slice(&c[..KIN]);
    }
    // 3. Mirror and symmetrise.
    for r in 0..KIN {
        for k in (r + 1)..KIN {
            let m = 0.5 * (p[r][k] + p[k][r]);
            p[r][k] = m;
            p[k][r] = m;
        }
        for k in KIN..N {
            p[k][r] = p[r][k];
        }
    }
    add_process_noise(p, t, noise, inhibit);
}

/// Adds `Q` (ADR-0041 part 5, "Process noise").
pub fn add_process_noise<const N: usize>(
    p: &mut Cov<N>,
    t: &Transition,
    noise: &Noise,
    inhibit: Inhibit,
) {
    let l: Layout = Nominal::<N>::LAYOUT;
    let dt = t.dt;
    let sq = |x: f32| x * x;
    let add3 = |p: &mut Cov<N>, i0: usize, v: f32| {
        for i in i0..i0 + 3 {
            p[i][i] += v;
        }
    };
    add3(p, ATT, sq(noise.gyr_rps * dt));
    // velocity: R diag(sa^2) R^T dt^2 (full 3x3, symmetric)
    let s = [
        sq(noise.acc_mps2.x * dt),
        sq(noise.acc_mps2.y * dt),
        sq(noise.acc_mps2.z * dt),
    ];
    let r = &t.r;
    for i in 0..3 {
        for k in i..3 {
            let q = r[i][0] * s[0] * r[k][0] + r[i][1] * s[1] * r[k][1] + r[i][2] * s[2] * r[k][2];
            p[VEL + i][VEL + k] += q;
            if k != i {
                p[VEL + k][VEL + i] += q;
            }
        }
    }
    // EKF2 adds the noise of a stationary state only while its variance
    // is below a cap: the gyro noise variance for the gyro bias, the axis's
    // accelerometer noise variance for its bias, `MAG_NOISE^2` for the
    // fields, the initial wind variance (1 (m/s)^2) for the wind.
    let add_capped = |p: &mut Cov<N>, i: usize, q: f32, cap: f32| {
        if p[i][i] < cap {
            p[i][i] += q;
        }
    };
    let acc = noise.acc_mps2.to_array();
    for k in 0..3 {
        add_capped(
            p,
            GYRO_BIAS + k,
            sq(noise.gyr_bias_rps2 * dt),
            sq(noise.gyr_rps),
        );
        add_capped(p, ACCEL_BIAS + k, sq(noise.acc_bias_mps3 * dt), sq(acc[k]));
    }
    if let Some(m) = l.mag
        && !inhibit.mag
    {
        let cap = sq(noise.mag_noise_gauss);
        for k in 0..3 {
            add_capped(p, m + k, sq(noise.mag_earth_gps * dt), cap);
            add_capped(p, m + 3 + k, sq(noise.mag_body_gps * dt), cap);
        }
    }
    if let Some(w) = l.wind
        && !inhibit.wind
    {
        let q = sq(noise.wind_nsd) * dt;
        add_capped(p, w, q, 1.0);
        add_capped(p, w + 1, q, 1.0);
    }
}

/// The full transition matrix `F = I + E` (reference and tests).
#[must_use]
pub fn transition_matrix<const N: usize>(t: &Transition) -> Cov<N> {
    let mut f = [[0.0; N]; N];
    for (i, row) in f.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for i in 0..3 {
        f[POS + i][VEL + i] = t.dt;
        for k in 0..3 {
            f[ATT + i][GYRO_BIAS + k] = -t.r_dt[i][k];
            f[VEL + i][ACCEL_BIAS + k] = -t.r_dt[i][k];
        }
    }
    let a = &t.a;
    // -[a]x
    f[VEL][ATT + 1] = a[2];
    f[VEL][ATT + 2] = -a[1];
    f[VEL + 1][ATT] = -a[2];
    f[VEL + 1][ATT + 2] = a[0];
    f[VEL + 2][ATT] = a[1];
    f[VEL + 2][ATT + 1] = -a[0];
    f
}

/// Reference: dense `F P F^T + Q` with a full `F`. `N^3`-order work and
/// two matrices of scratch; not for the flight path.
pub fn predict_dense<const N: usize>(
    p: &mut Cov<N>,
    t: &Transition,
    noise: &Noise,
    inhibit: Inhibit,
) {
    let f = transition_matrix::<N>(t);
    let mut fp = [[0.0f32; N]; N];
    for i in 0..N {
        for j in 0..N {
            let mut s = 0.0;
            for k in 0..N {
                s += f[i][k] * p[k][j];
            }
            fp[i][j] = s;
        }
    }
    for i in 0..N {
        for j in 0..N {
            let mut s = 0.0;
            for k in 0..N {
                s += fp[i][k] * f[j][k];
            }
            p[i][j] = s;
        }
    }
    add_process_noise(p, t, noise, inhibit);
}

/// Floating-point operations (each multiply, add or subtract counts one)
/// of [`predict`] for `n` states, counted by hand from its loops:
/// `54 n` for step 1, `9 * 54` for step 2, `72` for the symmetrising,
/// and the process noise (5 per 3-state group with an isotropic noise,
/// 63 for the velocity block, 4 for the wind). [`transition`] adds 54
/// more (not included).
#[must_use]
pub const fn predict_flops(n: usize) -> usize {
    let l = match Layout::of(n) {
        Some(l) => l,
        None => return 0,
    };
    let mut q = 5 + 63 + 5 + 5;
    if l.mag.is_some() {
        q += 10;
    }
    if l.wind.is_some() {
        q += 4;
    }
    54 * n + 9 * 54 + 72 + q
}

/// Floating-point operations of [`predict_dense`]: two `n^3` products of
/// `n` multiplies and `n` adds per entry, plus the same noise.
#[must_use]
pub const fn predict_dense_flops(n: usize) -> usize {
    4 * n * n * n + predict_flops(n) - (54 * n + 9 * 54 + 72)
}
