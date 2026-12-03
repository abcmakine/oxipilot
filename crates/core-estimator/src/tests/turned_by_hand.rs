// SPDX-License-Identifier: BSD-3-Clause
//! A board turned hard by hand on the bench, then put down (Cube Orange,
//! 2026-12-01, CO16): no GNSS, rates up to 670 deg/s. Afterwards the
//! estimate believed it moved at 10 m/s, the zero-velocity update was
//! refused by the gate, the velocity grew to 108 m/s and the filter
//! restarted silently; the yaw rate read -1.6 deg/s at rest and the tilt
//! was 13 degrees off.

use super::*;
use core_math::QuatExt;

/// Hand motion: rates up to about 4 rad/s on every axis and a back and
/// forth of about 3 m/s² (zero mean velocity).
fn hand_motion(k: u64) -> (Vec3, Vec3) {
    #[allow(clippy::cast_precision_loss, reason = "test time")]
    let t = k as f32 * 1e-3;
    let omega = Vec3::new(
        4.0 * libm::sinf(1.3 * t),
        3.0 * libm::sinf(2.1 * t + 1.0),
        4.0 * libm::sinf(0.9 * t + 2.0),
    );
    let a = Vec3::new(
        3.0 * libm::cosf(1.7 * t),
        3.0 * libm::cosf(2.3 * t + 0.5),
        1.5 * libm::cosf(3.1 * t),
    );
    (omega, a)
}

fn bench() -> (Scenario, Estimator) {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    sc.gnss_off = true;
    let mut est = Estimator::new(EstimatorConfig::default());
    est.set_ground_hint(true);
    sc.run(&mut est, 3000);
    assert!(est.is_initialized());
    (sc, est)
}

/// Angle between the estimated and the true down direction, rad (any
/// attitude; Euler angles mislead near 90 degrees of pitch).
fn tilt_error(est: &Estimator, truth: &Nav) -> f32 {
    let down = Vec3::new(0.0, 0.0, 1.0);
    let e = est.nav.q.rotate_inv(down);
    let t = truth.q.rotate_inv(down);
    libm::acosf(e.dot(t).clamp(-1.0, 1.0))
}

/// Steps with the vehicle still; the number of restarts reported.
fn still(sc: &mut Scenario, est: &mut Estimator, n: u32) -> u32 {
    let mut restarts = 0;
    for _ in 0..n {
        restarts += u32::from(sc.step(est, Vec3::ZERO, Vec3::ZERO).diverged);
    }
    restarts
}

#[test]
fn at_rest_a_large_velocity_error_is_removed_not_refused() {
    let (mut sc, mut est) = bench();
    // What the hand turning left behind.
    est.nav.v = Vec3::new(4.0, 10.0, 0.0);
    let restarts = still(&mut sc, &mut est, 3000);
    assert_eq!(restarts, 0);
    assert!(est.nav.v.norm() < 0.3, "velocity {:?}", est.nav.v);
    // And it stays there.
    let restarts = still(&mut sc, &mut est, 60_000);
    assert_eq!(restarts, 0);
    assert!(est.nav.v.norm() < 0.3, "velocity {:?}", est.nav.v);
}

#[test]
fn a_gyro_bias_learned_wrong_is_relearned_at_rest_without_a_compass() {
    let (mut sc, mut est) = bench();
    sc.mag_off = true;
    // 1.6 deg/s wrong about z, as after the hand turning; with no compass
    // nothing else observes it.
    est.nav.bg.z += 0.028;
    let restarts = still(&mut sc, &mut est, 10_000);
    assert_eq!(restarts, 0);
    let err = (est.nav.bg - sc.truth.bg).norm();
    assert!(err < 0.003, "gyro bias error {err} rad/s");
}

#[test]
fn turned_hard_by_hand_then_put_down_the_estimate_settles_at_once() {
    let (mut sc, mut est) = bench();
    // A gyro reading 1 % high: what a hard turn by hand integrates into
    // a tilt error the white gyro noise does not cover.
    sc.gyro_scale_err = 0.01;
    let mut restarts = 0;
    let mut worst_ba = 0.0f32;
    for _ in 0..60_000 {
        let (omega, a) = hand_motion(sc.k);
        restarts += u32::from(sc.step(&mut est, omega, a).diverged);
        worst_ba = worst_ba.max(est.nav.ba.max_abs());
    }
    // The motion leaves the truth with some velocity: stop it.
    sc.truth.v = Vec3::ZERO;
    restarts += still(&mut sc, &mut est, 5000);
    assert_eq!(restarts, 0, "the filter restarted");
    assert!(worst_ba <= 0.4 + 1e-6, "accel bias reached {worst_ba}");
    let tilt = tilt_error(&est, &sc.truth);
    assert!(tilt < 0.035, "tilt error {} deg", tilt.to_degrees());
    assert!(est.nav.v.norm() < 0.3, "velocity {:?}", est.nav.v);
}

#[test]
fn a_restart_is_reported_with_its_reason_and_counted() {
    let (mut sc, mut est) = bench();
    est.nav.v = Vec3::new(f32::NAN, 0.0, 0.0);
    let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
    assert!(rep.diverged);
    assert_eq!(rep.restart, Some(RestartReason::NotFinite));
    assert_eq!(est.restarts(), 1);
    // The count survives the restart itself.
    sc.run(&mut est, 3000);
    est.nav.p = Vec3::new(2e6, 0.0, 0.0);
    let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
    assert_eq!(rep.restart, Some(RestartReason::Position));
    assert_eq!(est.restarts(), 2);
}
