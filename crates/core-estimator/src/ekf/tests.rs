// SPDX-License-Identifier: BSD-3-Clause
//! Tests 1, 3 and 4 of ADR-0041 part 5 for the four state sets, and the
//! behaviour of the fusion's checks.

// Plain index loops over the matrix, as ADR-0026 asks of per-step code.
#![allow(clippy::needless_range_loop)]

use super::covariance::{
    Cov, ImuDelta, Inhibit, Noise, predict, predict_dense, predict_state, transition,
    transition_matrix,
};
use super::fuse::{Fault, Fusion, MAX_NNZ, SparseRow, fuse_scalar};
use super::state::{ACCEL_BIAS, ATT, GYRO_BIAS, Layout, Nominal, POS, VEL};
use super::{Delayed, all_states, magmodel};
use core_math::QuatExt;
use core_types::{Quat, Vec3};

/// Small deterministic generator (no `std`).
struct Rng(u64);

impl Rng {
    fn next_u32(&mut self) -> u32 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 33) as u32
    }
    fn f(&mut self, lo: f32, hi: f32) -> f32 {
        let u = (self.next_u32() >> 8) as f32 / (1u32 << 24) as f32;
        lo + (hi - lo) * u
    }
    fn v3(&mut self, a: f32) -> Vec3 {
        Vec3::new(self.f(-a, a), self.f(-a, a), self.f(-a, a))
    }
    fn below(&mut self, n: usize) -> usize {
        self.next_u32() as usize % n
    }
}

/// A random estimate: tilts up to 80 degrees, any heading.
fn random_state<const N: usize>(g: &mut Rng) -> Nominal<N> {
    let l = Nominal::<N>::LAYOUT;
    let d = 80f32.to_radians();
    let mut x = Nominal::<N>::zero();
    x.q = Quat::from_euler(g.f(-d, d), g.f(-d, d), g.f(-3.1, 3.1));
    x.set_v3(VEL, g.v3(1.0));
    x.set_v3(POS, g.v3(1.0));
    x.set_v3(GYRO_BIAS, g.v3(0.1));
    x.set_v3(ACCEL_BIAS, g.v3(0.4));
    if let Some(m) = l.mag {
        x.set_v3(m, g.v3(0.5));
        x.set_v3(m + 3, g.v3(0.1));
    }
    if let Some(w) = l.wind {
        x.x[w] = g.f(-5.0, 5.0);
        x.x[w + 1] = g.f(-5.0, 5.0);
    }
    x.x[l.terrain] = g.f(-2.0, 2.0);
    x
}

/// A random IMU period of 10 ms with rates up to 10 rad/s and specific
/// forces up to 20 m/s^2.
fn random_imu(g: &mut Rng) -> ImuDelta {
    let dt = 0.01;
    let w = g.v3(10.0);
    let a = g.v3(20.0);
    ImuDelta {
        dtheta_rad: Vec3::new(w.x * dt, w.y * dt, w.z * dt),
        dvel_mps: Vec3::new(a.x * dt, a.y * dt, a.z * dt),
        dt_s: dt,
    }
}

/// A random symmetric positive definite matrix, `L L^T + 0.01 I`.
fn random_spd<const N: usize>(g: &mut Rng) -> Cov<N> {
    let mut l = [[0.0f32; N]; N];
    for (i, row) in l.iter_mut().enumerate() {
        for c in row.iter_mut().take(i + 1) {
            *c = g.f(-0.5, 0.5);
        }
    }
    let mut p = [[0.0f32; N]; N];
    for i in 0..N {
        for j in 0..N {
            let mut s = 0.0;
            for k in 0..N {
                s += l[i][k] * l[j][k];
            }
            p[i][j] = s;
        }
        p[i][i] += 0.01;
    }
    p
}

/// Perturbation size of each error state for the central differences.
fn eps_of<const N: usize>(i: usize) -> f32 {
    match i {
        0..3 => 2e-2,
        3..9 => 1e-2,
        9..15 => 5e-2,
        _ => {
            let _ = N;
            1e-2
        }
    }
}

/// Test 1: every column of `F` against central differences of the
/// nonlinear prediction, the error injected as the filter defines it.
fn transition_matches_numerical_derivative<const N: usize>() {
    let mut g = Rng(0x0E1F_0000 + N as u64);
    let mut worst = 0.0f32;
    for _ in 0..200 {
        let x = random_state::<N>(&mut g);
        let d = random_imu(&mut g);
        let t = transition(&x, &d);
        let f = transition_matrix::<N>(&t);
        let base = predict_state(&x, &d);
        // The attitude-from-gyro-bias block is exact to first order in the
        // period's rotation: the dropped term is at most |dtheta|/2 of the
        // block (DL93).
        let bg = x.gyro_bias_rps();
        let th = Vec3::new(
            d.dtheta_rad.x - bg.x * d.dt_s,
            d.dtheta_rad.y - bg.y * d.dt_s,
            d.dtheta_rad.z - bg.z * d.dt_s,
        );
        let th_n = (th.x * th.x + th.y * th.y + th.z * th.z).sqrt();
        // The delta velocity is rotated with the updated attitude (its
        // frame is the period's end, as in EKF2), the transition is taken
        // at the start: the velocity rows differ by the period's rotation,
        // first order in it (DL-new-dvel).
        let ba = x.accel_bias_mps2();
        let u = Vec3::new(
            d.dvel_mps.x - ba.x * d.dt_s,
            d.dvel_mps.y - ba.y * d.dt_s,
            d.dvel_mps.z - ba.z * d.dt_s,
        );
        let u_n = (u.x * u.x + u.y * u.y + u.z * u.z).sqrt();
        for j in 0..N {
            let eps = eps_of::<N>(j);
            let mut e = [0.0f32; N];
            e[j] = eps;
            let mut xp = x;
            xp.inject(&e);
            e[j] = -eps;
            let mut xm = x;
            xm.inject(&e);
            let ep = predict_state(&xp, &d).error_from(&base);
            let em = predict_state(&xm, &d).error_from(&base);
            for i in 0..N {
                let num = (ep[i] - em[i]) / (2.0 * eps);
                let an = f[i][j];
                let mut tol = 1e-3 * an.abs() + 1e-5;
                if (ATT..ATT + 3).contains(&i) && (GYRO_BIAS..GYRO_BIAS + 3).contains(&j) {
                    tol += 0.5 * th_n * d.dt_s * 1.05;
                }
                if (VEL..VEL + 3).contains(&i) {
                    if (ATT..ATT + 3).contains(&j) {
                        tol += th_n * u_n * 1.05;
                    } else if (ACCEL_BIAS..ACCEL_BIAS + 3).contains(&j) {
                        tol += th_n * d.dt_s * 1.05;
                    } else if (GYRO_BIAS..GYRO_BIAS + 3).contains(&j) {
                        tol += u_n * d.dt_s * 1.05;
                    }
                }
                let err = (num - an).abs();
                worst = worst.max(err / tol);
                assert!(
                    err <= tol,
                    "N={N} F[{i}][{j}] analytic {an} numerical {num} (tol {tol})"
                );
            }
        }
    }
    assert!(worst <= 1.0);
}

#[test]
fn test1_transition_blocks_match_the_nonlinear_prediction_in_every_set() {
    transition_matches_numerical_derivative::<24>();
    transition_matches_numerical_derivative::<22>();
    transition_matches_numerical_derivative::<18>();
    transition_matches_numerical_derivative::<16>();
}

fn max_abs<const N: usize>(p: &Cov<N>) -> f32 {
    p.iter().flatten().fold(0.0f32, |m, v| m.max(v.abs()))
}

/// Test 3: the block code against the dense product of the full `F`.
fn block_product_equals_dense<const N: usize>() {
    let mut g = Rng(0x0E1F_3000 + N as u64);
    for k in 0..100 {
        let x = random_state::<N>(&mut g);
        let d = random_imu(&mut g);
        let t = transition(&x, &d);
        let inhibit = Inhibit {
            mag: k % 3 == 1,
            wind: k % 4 == 2,
        };
        let p0 = random_spd::<N>(&mut g);
        let mut a = p0;
        let mut b = p0;
        predict(&mut a, &t, &Noise::EKF2, inhibit);
        predict_dense(&mut b, &t, &Noise::EKF2, inhibit);
        let scale = max_abs(&b);
        for i in 0..N {
            for j in 0..N {
                assert_eq!(a[i][j], a[j][i], "N={N} block result not symmetric");
                let err = (a[i][j] - b[i][j]).abs();
                assert!(
                    err <= 1e-5 * scale,
                    "N={N} P[{i}][{j}] block {} dense {} (scale {scale})",
                    a[i][j],
                    b[i][j]
                );
            }
        }
    }
}

#[test]
fn test3_block_prediction_equals_the_dense_product_in_every_set() {
    block_product_equals_dense::<24>();
    block_product_equals_dense::<22>();
    block_product_equals_dense::<18>();
    block_product_equals_dense::<16>();
}

fn random_row<const N: usize>(g: &mut Rng) -> SparseRow {
    let nnz = 1 + g.below(MAX_NNZ);
    let mut e = [(0usize, 0.0f32); MAX_NNZ];
    let mut used = 0u32;
    let mut k = 0;
    while k < nnz {
        let i = g.below(N);
        if used & (1 << i) == 0 {
            used |= 1 << i;
            e[k] = (i, g.f(-1.5, 1.5));
            k += 1;
        }
    }
    SparseRow::new(&e[..nnz])
}

/// Test 4, first half: the O(N^2) Joseph form against the matrix form
/// `(I - K h) P (I - K h)^T + K r K^T` with the same (masked) gain.
fn joseph_expansion_equals_matrix_form<const N: usize>() {
    let mut g = Rng(0x0E1F_4000 + N as u64);
    for k in 0..200 {
        let p0 = random_spd::<N>(&mut g);
        let h = random_row::<N>(&mut g);
        let r = g.f(0.01, 1.0);
        let innov = g.f(-0.2, 0.2);
        let mask = if k % 2 == 0 {
            all_states(N)
        } else {
            all_states(N) & !(1 << g.below(N)) & !(1 << g.below(N))
        };
        // Matrix form.
        let mut hd = [0.0f32; N];
        for q in 0..h.len {
            hd[h.idx[q]] = h.val[q];
        }
        let mut u = [0.0f32; N];
        for i in 0..N {
            u[i] = (0..N).map(|j| p0[i][j] * hd[j]).sum();
        }
        let s: f32 = (0..N).map(|i| hd[i] * u[i]).sum::<f32>() + r;
        let kg: [f32; N] =
            core::array::from_fn(|i| if mask & (1 << i) != 0 { u[i] / s } else { 0.0 });
        let mut ikh = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                ikh[i][j] = f32::from(i == j) - kg[i] * hd[j];
            }
        }
        let mut tmp = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                tmp[i][j] = (0..N).map(|q| ikh[i][q] * p0[q][j]).sum();
            }
        }
        let mut want = [[0.0f32; N]; N];
        for i in 0..N {
            for j in 0..N {
                want[i][j] = (0..N).map(|q| tmp[i][q] * ikh[j][q]).sum::<f32>() + kg[i] * r * kg[j];
            }
        }
        let mut got = p0;
        let res = fuse_scalar(&mut got, &h, innov, r, 1e3, mask);
        let Fusion::Applied { dx, .. } = res else {
            panic!("N={N} update not applied: {res:?}");
        };
        let scale = max_abs(&want);
        for i in 0..N {
            assert!((dx[i] + kg[i] * innov).abs() <= 1e-5 * (kg[i] * innov).abs() + 1e-9);
            for j in 0..N {
                assert_eq!(got[i][j], got[j][i]);
                assert!(
                    (got[i][j] - want[i][j]).abs() <= 1e-5 * scale,
                    "N={N} P+[{i}][{j}] {} matrix form {}",
                    got[i][j],
                    want[i][j]
                );
            }
        }
    }
}

/// Test 4, second half: symmetry and non-negative variances after 10 000
/// random predictions and fusions.
fn long_run_stays_symmetric_and_non_negative<const N: usize>() {
    let mut g = Rng(0x0E1F_5000 + N as u64);
    let mut f = Delayed::<N>::zero();
    f.x = random_state::<N>(&mut g);
    for i in 0..N {
        f.p[i][i] = 0.1;
    }
    let mut applied = 0u32;
    for k in 0..10_000 {
        let d = random_imu(&mut g);
        f.predict(&d, &Noise::EKF2, Inhibit::default());
        for _ in 0..(k % 3) {
            let h = random_row::<N>(&mut g);
            let r = g.f(0.01, 1.0);
            let innov = g.f(-0.3, 0.3);
            match f.fuse(&h, innov, r, 5.0, all_states(N)) {
                Fusion::Applied { .. } => applied += 1,
                Fusion::Rejected { .. } => {}
                Fusion::Fault(e) => panic!("N={N} step {k}: {e:?}"),
            }
        }
        for i in 0..N {
            assert!(f.p[i][i] >= 0.0 && f.p[i][i].is_finite(), "N={N} step {k}");
            for j in 0..i {
                assert_eq!(f.p[i][j], f.p[j][i], "N={N} step {k}");
            }
        }
    }
    assert!(applied > 5_000, "N={N}: only {applied} updates applied");
}

#[test]
fn test4_joseph_update_equals_matrix_form_in_every_set() {
    joseph_expansion_equals_matrix_form::<24>();
    joseph_expansion_equals_matrix_form::<22>();
    joseph_expansion_equals_matrix_form::<18>();
    joseph_expansion_equals_matrix_form::<16>();
}

#[test]
fn test4_ten_thousand_steps_keep_the_covariance_valid_in_every_set() {
    long_run_stays_symmetric_and_non_negative::<24>();
    long_run_stays_symmetric_and_non_negative::<22>();
    long_run_stays_symmetric_and_non_negative::<18>();
    long_run_stays_symmetric_and_non_negative::<16>();
}

#[test]
fn only_the_four_sets_have_a_layout() {
    for n in 0..40 {
        assert_eq!(Layout::of(n).is_some(), matches!(n, 16 | 18 | 22 | 24));
    }
    for n in [16, 18, 22, 24] {
        let l = Layout::of(n).unwrap();
        assert_eq!(l.terrain, n - 1, "terrain is the last state");
        let extra = l.mag.map_or(0, |_| 6) + l.wind.map_or(0, |_| 2);
        assert_eq!(15 + extra + 1, n);
    }
}

#[test]
fn an_innovation_outside_the_gate_leaves_the_covariance_unchanged() {
    let mut p: Cov<24> = [[0.0; 24]; 24];
    for i in 0..24 {
        p[i][i] = 1.0;
    }
    let before = p;
    let h = SparseRow::new(&[(POS + 2, -1.0)]);
    // s = 1 + 1 = 2; ratio = 9 / (1 * 2) > 1 at a gate of 1 SD.
    let r = fuse_scalar(&mut p, &h, 3.0, 1.0, 1.0, all_states(24));
    assert!(matches!(r, Fusion::Rejected { test_ratio } if (test_ratio - 4.5).abs() < 1e-6));
    assert_eq!(p, before);
}

#[test]
fn a_negative_innovation_variance_is_a_fault_not_an_update() {
    let mut p: Cov<16> = [[0.0; 16]; 16];
    p[POS][POS] = -1.0; // corrupted
    let before = p;
    let h = SparseRow::new(&[(POS, 1.0)]);
    let r = fuse_scalar(&mut p, &h, 0.0, 0.5, 5.0, all_states(16));
    assert_eq!(r, Fusion::Fault(Fault::InnovationVariance));
    assert_eq!(p, before);
}

#[test]
fn a_jacobian_index_outside_the_set_is_refused() {
    let mut p: Cov<16> = [[0.0; 16]; 16];
    let h = SparseRow::new(&[(20, 1.0)]);
    let r = fuse_scalar(&mut p, &h, 0.0, 0.5, 5.0, all_states(16));
    assert_eq!(r, Fusion::Fault(Fault::BadIndex));
}

#[test]
fn a_held_state_is_not_corrected() {
    let mut p: Cov<22> = [[0.0; 22]; 22];
    for i in 0..22 {
        p[i][i] = 1.0;
    }
    p[POS][15] = 0.5;
    p[15][POS] = 0.5;
    let h = SparseRow::new(&[(POS, 1.0)]);
    let mask = all_states(22) & !(1 << 15);
    let Fusion::Applied { dx, .. } = fuse_scalar(&mut p, &h, 0.1, 0.5, 5.0, mask) else {
        panic!("not applied");
    };
    assert_eq!(dx[15], 0.0);
    assert!(dx[POS] != 0.0);
    assert_eq!(p[15][15], 1.0, "a held state's variance is unchanged");
}

#[test]
fn the_attitude_error_is_a_navigation_frame_rotation() {
    let mut x = Nominal::<24>::zero();
    x.q = Quat::from_euler(0.3, -0.2, 1.0);
    let mut dx = [0.0; 24];
    dx[2] = 0.1; // about NED down
    let mut y = x;
    y.inject(&dx);
    let yaw = |q: Quat| q.to_euler().z;
    assert!((yaw(y.q) - yaw(x.q) - 0.1).abs() < 1e-5);
    let back = y.error_from(&x);
    assert!((back[2] - 0.1).abs() < 1e-6 && back[0].abs() < 1e-6);
}

#[test]
fn the_filter_sees_the_generated_magnetic_model_not_a_placeholder() {
    let t = &magmodel::table::DECLINATION_CDEG;
    assert_eq!(
        3 * core::mem::size_of_val(t),
        4218,
        "three 19 x 37 tables of i16"
    );
    // A real field everywhere on the Earth, the neutral value off it.
    for (lat, lon) in [
        (0, 0),
        (900_000_000, 1_800_000_000),
        (-900_000_000, -1_800_000_000),
    ] {
        let m = magmodel::lookup(lat, lon);
        assert!(m.is_known() && m.declination_rad.is_finite());
        assert!(m.strength_gauss > 0.2 && m.strength_gauss < 0.7);
    }
    for (lat, lon) in [(i32::MAX, 0), (0, i32::MIN)] {
        assert!(!magmodel::lookup(lat, lon).is_known());
    }
}

#[test]
fn ram_of_the_filter_state_per_set() {
    // Covariance N*N*4, state 16 + 4N, output predictor 48*32 + 64.
    for (n, b) in [
        (24, super::ram_bytes::<24>()),
        (22, super::ram_bytes::<22>()),
        (18, super::ram_bytes::<18>()),
        (16, super::ram_bytes::<16>()),
    ] {
        assert!(b >= 4 * n * n + 4 * n + 48 * 32, "N={n}: {b} B");
    }
    let _ = ATT;
}

#[test]
fn a_steady_roll_in_a_hover_predicts_no_horizontal_velocity() {
    // Rolling at 1 rad/s with the thrust holding the weight, 10 ms periods:
    // the delta velocity is in each period's end frame, as the
    // down-sampler gives it.
    const G: f32 = 9.806_65;
    let dt = 0.01;
    let mut x = Nominal::<16>::zero();
    let dth = Vec3::new(dt, 0.0, 0.0);
    let mut q_true = Quat::IDENTITY;
    for _ in 0..100 {
        q_true = q_true.compose(Quat::from_rotvec(dth)).normalize();
        let d = ImuDelta {
            dtheta_rad: dth,
            dvel_mps: q_true.rotate_inv(Vec3::new(0.0, 0.0, -G * dt)),
            dt_s: dt,
        };
        x = predict_state(&x, &d);
    }
    let v = x.vel_ned_mps();
    assert!(
        v.x.abs() < 1e-3 && v.y.abs() < 1e-3 && v.z.abs() < 1e-3,
        "{v:?}"
    );
}
