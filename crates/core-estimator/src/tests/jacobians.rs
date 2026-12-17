// SPDX-License-Identifier: BSD-3-Clause
//! Numerical verification of the Jacobians: the error dynamics, the GNSS,
//! velocity and drag rows against numeric derivatives.

use super::*;

// ------------------------------------------------------- Jacobian verification

/// `ξ = Log(X̂·X⁻¹)` and the bias error.
fn error_state(est: &Nav, truth: &Nav) -> [f32; N] {
    let eta = est.group().compose(&truth.group().inverse()).log();
    let mut e = [0.0; N];
    e[..9].copy_from_slice(&eta);
    let (zg, za) = (est.bg - truth.bg, est.ba - truth.ba);
    e[IBG..IBG + 3].copy_from_slice(&zg.to_array());
    e[IBA..IBA + 3].copy_from_slice(&za.to_array());
    e
}

/// Builds an estimate that deviates from the true state by `ξ`: `X̂ = Exp(ξ)·X`.
fn perturbed(truth: &Nav, xi: &[f32; N]) -> Nav {
    let mut tan = [0.0; 9];
    tan.copy_from_slice(&xi[..9]);
    let x: Se23 = Se23::exp(&tan).compose(&truth.group());
    Nav {
        q: Quat::from_mat3(&x.rot),
        v: x.vel,
        p: x.pos,
        bg: truth.bg + Vec3::new(xi[IBG], xi[IBG + 1], xi[IBG + 2]),
        ba: truth.ba + Vec3::new(xi[IBA], xi[IBA + 1], xi[IBA + 2]),
    }
}

#[test]
fn error_dynamics_jacobian_matches_the_numerical_derivative() {
    // Velocity and position far from zero: so the v̂^R̂ and p̂^R̂ terms get tested.
    let truth = Nav {
        q: Quat::from_euler(0.3, -0.2, 1.1),
        v: Vec3::new(3.0, -2.0, 1.0),
        p: Vec3::new(5.0, -3.0, -10.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.1, 0.05, -0.08),
    };
    let gyro = Vec3::new(0.4, -0.3, 0.2);
    let accel = Vec3::new(0.5, 0.2, -9.0);
    let g = Vec3::new(0.0, 0.0, G);
    let dt = 1e-3;
    let eps = 1e-2;
    for k in 0..N {
        let mut xi0 = [0.0; N];
        xi0[k] = eps;
        let est = perturbed(&truth, &xi0);
        let phi = nav::transition(&est, g, dt);
        let predicted = phi.mul_vec(&xi0);
        // The real sensor (with the real biases) feeds both trajectories.
        let t1 = nav::propagate(&truth, gyro, accel, g, dt);
        let e1 = nav::propagate(&est, gyro, accel, g, dt);
        let measured = error_state(&e1, &t1);
        for i in 0..N {
            // Derivative comparison: (ξ(dt) - ξ0)/dt ≈ A·ξ0.
            let d_measured = (measured[i] - xi0[i]) / dt;
            let d_predicted = (predicted[i] - xi0[i]) / dt;
            let tol = 0.02 + 0.05 * d_predicted.abs();
            assert!(
                (d_measured - d_predicted).abs() < tol,
                "column {k}, row {i}: numerical {d_measured}, analytic {d_predicted}"
            );
        }
    }
}

#[test]
fn gnss_jacobians_match_the_numerical_derivative() {
    let truth = Nav {
        q: Quat::from_euler(-0.2, 0.1, 2.0),
        v: Vec3::new(4.0, 1.0, -0.5),
        p: Vec3::new(20.0, -8.0, -15.0),
        ..Nav::ZERO
    };
    let eps = 1e-3;
    for k in 0..9 {
        let mut xi = [0.0; N];
        xi[k] = eps;
        let est = perturbed(&truth, &xi);
        let rp = est.p - truth.p;
        let rv = est.v - truth.v;
        for i in 0..3 {
            let hp = dot(&pos_row(&est, i), &xi);
            let hv = dot(&vel_row(&est, i), &xi);
            assert!((rp.to_array()[i] - hp).abs() < 2e-4, "position k={k} i={i}");
            assert!((rv.to_array()[i] - hv).abs() < 2e-4, "velocity k={k} i={i}");
        }
    }
}

#[test]
fn numerical_jacobian_matches_the_analytic_velocity_row() {
    use core_math::QuatExt;
    let nav = Nav {
        q: Quat::from_euler(0.3, -0.2, 1.1).normalize(),
        v: Vec3::new(2.0, -1.0, 0.5),
        p: Vec3::new(10.0, -4.0, -3.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.1, -0.05, 0.02),
    };
    let num = numeric_rows(&nav, |x| x.v.to_array());
    for (i, row) in num.iter().enumerate() {
        let analytic = vel_row(&nav, i);
        for j in 0..N {
            assert!(
                (row[j] - analytic[j]).abs() < 5e-3,
                "row {i} column {j}: {} / {}",
                row[j],
                analytic[j]
            );
        }
    }
}

/// The analytic drag rows equal the numeric derivative of the prediction,
/// in a tilted, turned, moving state with biases.
#[test]
fn drag_jacobian_matches_the_numeric_derivative() {
    let nav = Nav {
        q: Quat::from_euler(0.2, -0.15, 1.1),
        v: Vec3::new(4.0, -2.0, 0.5),
        p: Vec3::new(10.0, 5.0, -20.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.1, -0.05, 0.02),
    };
    let k = 0.35;
    let num = numeric_rows(&nav, |x| drag_prediction(x, k));
    let analytic = drag_rows(&nav, k);
    for (a, n) in analytic.iter().zip(num.iter()) {
        for j in 0..N {
            assert!(
                (a[j] - n[j]).abs() < 2e-2,
                "column {j}: {} vs {}",
                a[j],
                n[j]
            );
        }
    }
}
