// SPDX-License-Identifier: BSD-3-Clause
//! The covariance prediction: the block-sparse product and the in-place
//! process noise equal the dense ones, and predicting every fourth sample
//! matches every sample (ADR-0012).

use super::*;

fn some_nav() -> Nav {
    Nav {
        q: Quat::from_euler(0.3, -0.2, 1.1),
        v: Vec3::new(4.0, -1.5, 0.7),
        p: Vec3::new(120.0, -35.0, -18.0),
        bg: Vec3::new(0.01, -0.02, 0.005),
        ba: Vec3::new(0.05, 0.0, -0.03),
    }
}

/// A full, symmetric, positive covariance with every entry non-zero.
fn dense_cov() -> nav::Cov {
    let mut p = nav::Cov::ZERO;
    for i in 0..N {
        for j in 0..N {
            #[allow(clippy::cast_precision_loss, reason = "small indices")]
            let v = 0.01 * ((i * 7 + j * 3) % 11) as f32 + if i == j { 1.0 } else { 0.0 };
            p.m[i][j] = v;
            p.m[j][i] = v;
        }
    }
    p
}

#[test]
fn block_sparse_covariance_prediction_equals_the_dense_product() {
    let x = some_nav();
    let g = Vec3::new(0.0, 0.0, 9.806_65);
    let p = dense_cov();
    for dt in [0.001, 0.004, 0.02] {
        let phi = nav::transition(&x, g, dt);
        let dense = phi.mul_mat(&p).mul_transpose(&phi);
        let sparse = nav::propagate_cov(&p, &nav::transition_blocks(&x, g, dt));
        for i in 0..N {
            for j in 0..N {
                let (a, b) = (dense.m[i][j], sparse.m[i][j]);
                assert!(
                    (a - b).abs() <= 1e-5 * (1.0 + a.abs()),
                    "dt {dt} [{i}][{j}] {a} vs {b}"
                );
            }
        }
    }
}

#[test]
fn in_place_process_noise_equals_the_dense_q() {
    let x = some_nav();
    let (qg, qa, qbg, qba, dt) = (3e-6, 2e-4, 1e-10, 4e-8, 0.001);
    let mut p = dense_cov();
    let expected = p + nav::process_noise(&x, qg, qa, qbg, qba, dt);
    nav::add_process_noise(&mut p, &x, qg, qa, qbg, qba, dt);
    for i in 0..N {
        for j in 0..N {
            let (a, b) = (expected.m[i][j], p.m[i][j]);
            assert!(
                (a - b).abs() <= 1e-6 * (1.0 + a.abs()),
                "[{i}][{j}] {a} vs {b}"
            );
        }
    }
}

// ------------------------------------------------ rate split (ADR-0012)

/// Same accelerating, turning flight with the covariance predicted every
/// sample and every fourth: the decimated filter tracks as well and its
/// covariance stays within a few percent of the per-sample one.
#[test]
fn covariance_every_fourth_sample_matches_every_sample() {
    let run = |k: u8| {
        let mut sc = Scenario::new(
            Quat::IDENTITY,
            Vec3::new(0.003, 0.0, -0.002),
            Vec3::ZERO,
            true,
        );
        let mut est = Estimator::new(EstimatorConfig {
            cov_every_n_imu: k,
            ..cfg()
        });
        sc.run(&mut est, 5000);
        for _ in 0..10_000 {
            let _ = sc.step(
                &mut est,
                Vec3::new(0.1, -0.05, 0.2),
                Vec3::new(1.0, 0.3, 0.0),
            );
        }
        (est, sc)
    };
    let (one, _) = run(1);
    let (four, sc) = run(4);
    assert!((four.nav.v - sc.truth.v).max_abs() < 0.3);
    assert!(heading_error(&four, &sc.truth) < 0.03);
    let (d1, d4) = (one.covariance().diagonal(), four.covariance().diagonal());
    for i in 0..N {
        let rel = (d4[i] - d1[i]).abs() / d1[i].max(1e-12);
        assert!(rel < 0.05, "state {i}: {} vs {}", d4[i], d1[i]);
    }
    assert!(four.covariance().cholesky().is_some());
}
