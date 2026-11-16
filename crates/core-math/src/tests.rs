// SPDX-License-Identifier: GPL-3.0-or-later
//! `core-math` unit tests.

use crate::ext::wrap_pi;
use crate::se23::{self, Se23, Tangent};
use crate::{Mat, Mat3, QuatExt, Vec3Ext, so3};
use core::f32::consts::PI;
use core_types::{Quat, Vec3};

fn close(a: f32, b: f32, tol: f32) -> bool {
    (a - b).abs() <= tol
}

fn v_close(a: Vec3, b: Vec3, tol: f32) -> bool {
    (a - b).max_abs() <= tol
}

fn m_close<const R: usize, const C: usize>(a: &Mat<R, C>, b: &Mat<R, C>, tol: f32) -> bool {
    (*a - *b).max_abs() <= tol
}

/// Deterministic pseudo-random test vectors (no external dependency).
struct Lcg(u32);
impl Lcg {
    fn f(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        #[allow(clippy::cast_precision_loss, reason = "test generator")]
        let u = (self.0 >> 8) as f32 / (1u32 << 24) as f32;
        2.0 * u - 1.0
    }
    fn v(&mut self, s: f32) -> Vec3 {
        Vec3::new(self.f() * s, self.f() * s, self.f() * s)
    }
    fn xi(&mut self, s: f32) -> Tangent {
        let mut x = [0.0; 9];
        for e in &mut x {
            *e = self.f() * s;
        }
        x
    }
}

// ------------------------------------------------------------------ Vec3/Quat

#[test]
fn zero_vector_normalization_does_not_produce_nan() {
    assert_eq!(Vec3::ZERO.try_normalize(), None);
    assert_eq!(Vec3::ZERO.normalize_or_zero(), Vec3::ZERO);
    assert_eq!(Vec3::new(f32::NAN, 0.0, 0.0).try_normalize(), None);
    let n = Vec3::new(3.0, 0.0, 4.0).normalize_or_zero();
    assert!(close(n.norm(), 1.0, 1e-6));
}

#[test]
fn corrupt_quaternion_normalization_returns_the_identity() {
    assert_eq!(Quat::new(0.0, 0.0, 0.0, 0.0).normalize(), Quat::IDENTITY);
    assert_eq!(
        Quat::new(f32::NAN, 1.0, 0.0, 0.0).normalize(),
        Quat::IDENTITY
    );
}

#[test]
fn quaternion_rotation_is_consistent_with_the_matrix() {
    let mut g = Lcg(7);
    for _ in 0..50 {
        let q = Quat::from_rotvec(g.v(3.0));
        let v = g.v(10.0);
        assert!(v_close(q.rotate(v), q.to_mat3().mul_v3(v), 1e-4));
        assert!(v_close(q.rotate_inv(q.rotate(v)), v, 1e-4));
        // Composite rotation: (q1⊗q2) v = q1 (q2 v).
        let q2 = Quat::from_rotvec(g.v(3.0));
        assert!(v_close(
            q.compose(q2).rotate(v),
            q.rotate(q2.rotate(v)),
            1e-4
        ));
    }
}

#[test]
fn yaw_ned_sign_convention() {
    // Positive yaw turns the nose from north to east (z down, right-handed).
    let q = Quat::from_euler(0.0, 0.0, PI / 2.0);
    assert!(v_close(
        q.rotate(Vec3::new(1.0, 0.0, 0.0)),
        Vec3::new(0.0, 1.0, 0.0),
        1e-6
    ));
}

#[test]
fn euler_round_trip() {
    let mut g = Lcg(11);
    for _ in 0..50 {
        let e = Vec3::new(g.f() * 3.0, g.f() * 1.4, g.f() * 3.0);
        let back = Quat::from_euler(e.x, e.y, e.z).to_euler();
        assert!(v_close(back, e, 1e-4), "{e:?} -> {back:?}");
    }
}

#[test]
fn matrix_to_quaternion_is_correct_in_every_branch() {
    // Shepperd's four branches: trace dominant, x, y, z dominant (≈π rotations).
    for phi in [
        Vec3::new(0.1, -0.2, 0.3),
        Vec3::new(3.1, 0.05, 0.0),
        Vec3::new(0.0, 3.1, 0.05),
        Vec3::new(0.05, 0.0, 3.1),
    ] {
        let q = Quat::from_rotvec(phi);
        let back = Quat::from_mat3(&q.to_mat3());
        assert!(q.angle_to(back) < 1e-3, "{phi:?}");
    }
}

#[test]
fn angle_wrapping() {
    assert!(close(wrap_pi(3.0 * PI / 2.0), -PI / 2.0, 1e-5));
    assert!(close(wrap_pi(-3.0 * PI / 2.0), PI / 2.0, 1e-5));
    assert!(close(wrap_pi(0.3), 0.3, 1e-7));
    assert_eq!(wrap_pi(f32::NAN), 0.0);
}

// --------------------------------------------------------------------- Mat

#[test]
fn out_of_bounds_index_returns_none() {
    let mut m = Mat::<2, 3>::ZERO;
    assert_eq!(m.get(2, 0), None);
    assert_eq!(m.get(0, 3), None);
    assert!(!m.set(5, 5, 1.0));
    assert!(m.set(1, 2, 4.0));
    assert_eq!(m.get(1, 2), Some(4.0));
    assert!(m.block::<2, 2>(0, 2).is_none());
    assert!(m.block::<1, 1>(usize::MAX, 0).is_none());
    assert!(!m.set_block(1, 1, &Mat::<2, 2>::IDENTITY));
    assert_eq!(m, Mat::from_rows([[0.0, 0.0, 0.0], [0.0, 0.0, 4.0]]));
}

#[test]
fn product_transpose_and_block() {
    let a = Mat::from_rows([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
    let b = Mat::from_rows([[1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]);
    assert_eq!(a * b, Mat::from_rows([[4.0, 5.0], [10.0, 11.0]]));
    assert_eq!(a.mul_transpose(&b.transpose()), a * b);
    assert_eq!((a * b).transpose(), b.transpose() * a.transpose());
    let mut c = Mat::<4, 4>::ZERO;
    assert!(c.set_block(1, 2, &Mat::<2, 2>::IDENTITY));
    assert_eq!(c.block::<2, 2>(1, 2), Some(Mat::<2, 2>::IDENTITY));
    assert_eq!(c.trace(), 0.0);
    assert_eq!(c.get(2, 3), Some(1.0));
}

#[test]
fn cholesky_distinguishes_positive_definiteness() {
    let a = Mat::from_rows([[4.0, 2.0, 0.6], [2.0, 5.0, 1.0], [0.6, 1.0, 3.0]]);
    let l = a.cholesky().expect("positive definite");
    assert!(m_close(&l.mul_transpose(&l), &a, 1e-5));
    let singular = Mat::from_rows([[1.0, 1.0], [1.0, 1.0]]);
    assert!(singular.cholesky().is_none());
    let negative = Mat::<2, 2>::from_diagonal(&[1.0, -1e-6]);
    assert!(negative.cholesky().is_none());
    assert!(
        Mat::<2, 2>::from_diagonal(&[1.0, f32::NAN])
            .cholesky()
            .is_none()
    );
}

#[test]
fn symmetrization() {
    let mut a = Mat::from_rows([[1.0, 2.0], [2.5, 1.0]]);
    assert!(close(a.asymmetry(), 0.5, 1e-7));
    a.symmetrize();
    assert_eq!(a.asymmetry(), 0.0);
    assert_eq!(a.get(0, 1), Some(2.25));
}

#[test]
fn skew_is_the_cross_product() {
    let mut g = Lcg(3);
    for _ in 0..20 {
        let (a, b) = (g.v(5.0), g.v(5.0));
        assert!(v_close(Mat3::skew(a).mul_v3(b), a.cross(b), 1e-5));
    }
}

// --------------------------------------------------------------------- SO(3)

#[test]
fn so3_exp_matches_the_quaternion() {
    let mut g = Lcg(5);
    for _ in 0..50 {
        let phi = g.v(3.0);
        assert!(m_close(
            &so3::exp(phi),
            &Quat::from_rotvec(phi).to_mat3(),
            2e-6 * 10.0
        ));
    }
}

#[test]
fn so3_exp_log_identity() {
    let mut g = Lcg(13);
    // Small, medium and close-to-π angles.
    for s in [1e-6, 1e-3, 0.1, 1.0, 1.8] {
        for _ in 0..30 {
            let phi = g.v(s);
            let back = so3::log(&so3::exp(phi));
            assert!(
                v_close(back, phi, 1e-5 + 1e-5 * phi.norm()),
                "{phi:?} -> {back:?}"
            );
        }
    }
    // Around π: the sign is ambiguous, but the rotation must be the same.
    let phi = Vec3::new(0.0, 0.0, PI - 1e-4);
    let r = so3::exp(phi);
    assert!(m_close(&so3::exp(so3::log(&r)), &r, 1e-4));
}

#[test]
fn so3_exp_is_orthogonal_with_determinant_one() {
    let mut g = Lcg(17);
    for _ in 0..30 {
        let r = so3::exp(g.v(3.0));
        assert!(m_close(&(r.transpose() * r), &Mat3::IDENTITY, 1e-5));
        assert!(close(r.det(), 1.0, 1e-5));
    }
}

/// `Exp(φ + δ) ≈ Exp(J_l(φ)δ)·Exp(φ)`: compares the left Jacobian with the numerical derivative.
/// Each column is a separate δ direction.
#[test]
fn left_jacobian_matches_the_numerical_derivative() {
    let mut g = Lcg(19);
    let h = 1e-3;
    for s in [0.01, 0.5, 2.0] {
        let phi = g.v(s);
        let r0 = so3::exp(phi);
        let jl = so3::left_jacobian(phi);
        for k in 0..3 {
            let mut d = [0.0; 3];
            d[k] = h;
            let r1 = so3::exp(phi + Vec3::from_array(d));
            // Left increment: Log(R1·R0ᵀ)/h, the k-th column of J_l.
            let col = so3::log(&(r1 * r0.transpose())) * (1.0 / h);
            let expected_col = Vec3::new(jl.m[0][k], jl.m[1][k], jl.m[2][k]);
            assert!(
                v_close(col, expected_col, 2e-3),
                "s={s} k={k}: {col:?} vs {expected_col:?}"
            );
        }
    }
}

#[test]
fn left_jacobian_inverse_is_really_the_inverse() {
    let mut g = Lcg(23);
    for s in [1e-5, 0.05, 0.19, 0.21, 1.0, 2.5] {
        let phi = g.v(s);
        let p = so3::left_jacobian(phi) * so3::left_jacobian_inv(phi);
        assert!(m_close(&p, &Mat3::IDENTITY, 1e-4), "s={s}");
    }
}

#[test]
fn small_angle_coefficients_are_continuous_at_the_series_threshold() {
    // There must be no jump at the series/closed-form transition.
    let a = so3::left_jacobian(Vec3::new(0.0, 0.0, 0.199_99));
    let b = so3::left_jacobian(Vec3::new(0.0, 0.0, 0.200_01));
    assert!(m_close(&a, &b, 1e-4));
    let a = so3::left_jacobian_inv(Vec3::new(0.0, 0.199_99, 0.0));
    let b = so3::left_jacobian_inv(Vec3::new(0.0, 0.200_01, 0.0));
    assert!(m_close(&a, &b, 1e-4));
}

// -------------------------------------------------------------------- SE₂(3)

fn se_close(a: &Se23, b: &Se23, tol: f32) -> bool {
    m_close(&a.rot, &b.rot, tol) && v_close(a.vel, b.vel, tol) && v_close(a.pos, b.pos, tol)
}

#[test]
fn se23_exp_log_identity() {
    let mut g = Lcg(29);
    for s in [1e-4, 0.1, 1.0, 1.7] {
        for _ in 0..20 {
            let xi = g.xi(s);
            let back = Se23::exp(&xi).log();
            for (a, b) in back.iter().zip(xi.iter()) {
                assert!(close(*a, *b, 2e-5 + 2e-5 * s), "{xi:?} -> {back:?}");
            }
        }
    }
}

#[test]
fn se23_inverse_and_associativity() {
    let mut g = Lcg(31);
    for _ in 0..20 {
        let x = Se23::exp(&g.xi(2.0));
        let y = Se23::exp(&g.xi(2.0));
        let z = Se23::exp(&g.xi(2.0));
        assert!(se_close(&x.compose(&x.inverse()), &Se23::IDENTITY, 1e-5));
        assert!(se_close(&x.inverse().compose(&x), &Se23::IDENTITY, 1e-5));
        // Associativity.
        let a = x.compose(&y).compose(&z);
        let b = x.compose(&y.compose(&z));
        assert!(se_close(&a, &b, 1e-4));
    }
}

#[test]
fn se23_adjoint_definition() {
    // X·Exp(ξ)·X⁻¹ = Exp(Ad_X·ξ).
    let mut g = Lcg(37);
    for _ in 0..20 {
        let x = Se23::exp(&g.xi(1.5));
        let xi = g.xi(0.5);
        let lhs = x.compose(&Se23::exp(&xi)).compose(&x.inverse());
        let rhs = Se23::exp(&x.adjoint().mul_vec(&xi));
        assert!(se_close(&lhs, &rhs, 1e-4));
    }
}

#[test]
fn se23_exp_small_angle_first_order() {
    // For small ξ Exp(ξ) ≈ I + ξ^: the velocity and position blocks are directly ν, ρ.
    let xi = se23::join(
        Vec3::new(1e-5, -2e-5, 3e-5),
        Vec3::new(0.1, 0.2, 0.3),
        Vec3::new(-1.0, 2.0, -3.0),
    );
    let x = Se23::exp(&xi);
    assert!(v_close(x.vel, Vec3::new(0.1, 0.2, 0.3), 1e-5));
    assert!(v_close(x.pos, Vec3::new(-1.0, 2.0, -3.0), 1e-4));
    assert!(x.is_finite());
}
