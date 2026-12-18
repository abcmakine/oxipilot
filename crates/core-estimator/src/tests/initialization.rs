// SPDX-License-Identifier: BSD-3-Clause
//! Initialisation and yaw alignment: the start when still, with or
//! without a compass, and how GNSS and a late compass act on the yaw.

use super::*;

// -------------------------------------------------------------- initialization

#[test]
fn starts_when_still_with_correct_tilt_and_yaw() {
    let q = Quat::from_euler(0.1, -0.05, 1.0);
    let mut sc = Scenario::new(q, Vec3::new(0.004, -0.003, 0.002), Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 150);
    assert!(
        !est.is_initialized(),
        "must not start before the window fills"
    );
    sc.run(&mut est, 100);
    assert!(est.is_initialized());
    assert!(
        heading_error(&est, &sc.truth) < 2e-3,
        "{}",
        heading_error(&est, &sc.truth)
    );
    assert!((est.nav.bg - sc.truth.bg).max_abs() < 1e-5);
    let f = est.state(sc.t()).flags;
    assert!(f.attitude_valid && f.heading_valid && f.initialized);
}

#[test]
fn does_not_start_while_moving() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    for _ in 0..1000 {
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, 1.0), Vec3::ZERO);
    }
    assert!(!est.is_initialized());
    assert!(!est.state(sc.t()).flags.supports_attitude_control());
}

#[test]
fn initialization_without_a_magnetometer_has_invalid_heading_and_valid_tilt() {
    let mut est = Estimator::new(cfg());
    for k in 0..300u64 {
        let t = Timestamp::from_micros(k * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
    }
    let f = est.state(Timestamp::from_micros(300_000)).flags;
    assert!(f.initialized && f.attitude_valid);
    assert!(!f.heading_valid);
    assert!(!f.horizontal_position_valid && !f.vertical_valid);
}

/// The yaw of the estimate, rad.
fn est_yaw(est: &Estimator) -> f32 {
    est.nav.q.to_euler().z
}

/// A board on the bench without a compass: still, a small tilt, a gyro
/// bias, sensor noise, the barometer, no GNSS, on the ground.
fn no_compass_bench(yaw_true: f32) -> (Scenario, Estimator) {
    let q = Quat::from_euler(0.04, -0.03, yaw_true);
    let bg = Vec3::new(0.004, -0.003, 0.002);
    let ba = Vec3::new(0.05, -0.04, 0.08);
    let mut sc = Scenario::new(q, bg, ba, true);
    sc.mag_off = true;
    sc.gnss_off = true;
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    (sc, est)
}

#[test]
fn without_a_compass_the_yaw_starts_at_zero_and_only_the_gyro_moves_it() {
    // Bench, 2026-11-27: each boot of a board without a compass reported
    // another yaw. PX4's EKF2 starts at a yaw of about zero and, with no
    // heading source, only integrates the gyro.
    for yaw_true in [-2.5, 0.0, 1.3] {
        let (mut sc, mut est) = no_compass_bench(yaw_true);
        sc.run(&mut est, 300);
        assert!(est.is_initialized());
        let start = est_yaw(&est);
        assert!(start.abs() < 1e-3, "start yaw {start}");
        // What the gyro alone turns the yaw by: the rest of the gyro bias
        // the start window's mean left (the vehicle does not turn; at this
        // tilt the body z is the world z within 0.1 %).
        let mut by_gyro = 0.0;
        #[allow(clippy::cast_precision_loss, reason = "test constant")]
        let dt = DT_US as f32 * 1e-6;
        for k in 1..=60_000u32 {
            by_gyro += (sc.truth.bg.z - est.nav.bg.z) * dt;
            let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
            if k % 1000 == 0 {
                // Beyond the gyro, nothing turns it: the barometer, the
                // zero-velocity and fixed-position pseudo-measurements
                // turned it by 0.05 rad in 60 s and 0.15 rad in 100 s
                // before (2026-11-27).
                let other = wrap_pi(est_yaw(&est) - start) - by_gyro;
                assert!(
                    other.abs() < 0.003,
                    "yaw {} from {start}, {by_gyro} of it the gyro's, at {} s",
                    est_yaw(&est),
                    k / 1000
                );
            }
        }
        // The gyro's own part stays small.
        assert!(by_gyro.abs() < 0.05, "{by_gyro}");
        let f = est.state(sc.t()).flags;
        assert!(f.attitude_valid && !f.heading_valid);
        assert!(!est.yaw_aligned());
    }
}

#[test]
fn a_compass_at_the_start_aligns_the_yaw_at_once() {
    let q = Quat::from_euler(0.02, -0.01, 2.0);
    let mut sc = Scenario::new(q, Vec3::ZERO, Vec3::ZERO, false);
    sc.gnss_off = true;
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 300);
    assert!(est.yaw_aligned());
    assert!(est.state(sc.t()).flags.heading_valid);
    assert!(heading_error(&est, &sc.truth) < 2e-3);
}

#[test]
fn a_compass_that_starts_late_resets_the_yaw_to_its_heading_and_aligns_it() {
    let (mut sc, mut est) = no_compass_bench(1.3);
    sc.run(&mut est, 5000);
    assert!(est.is_initialized() && !est.yaw_aligned());
    assert!(est_yaw(&est).abs() < 0.01);
    sc.mag_off = false;
    let mut reset = None;
    for _ in 0..20 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        if rep.heading_reset {
            reset = Some(rep.heading_delta_rad);
        }
    }
    // The core turns its held heading by the reported change.
    let d = reset.expect("the first compass sample resets the yaw");
    assert!((d - 1.3).abs() < 0.05, "change {d}");
    assert!(est.yaw_aligned());
    assert!(est.state(sc.t()).flags.heading_valid);
    assert!(
        wrap_pi(est_yaw(&est) - 1.3).abs() < 0.05,
        "{}",
        est_yaw(&est)
    );
}

#[test]
fn without_a_compass_gnss_at_rest_does_not_turn_the_heading() {
    let q = Quat::from_euler(0.03, 0.02, 0.9);
    let mut sc = Scenario::new(q, Vec3::new(0.003, 0.002, -0.001), Vec3::ZERO, true);
    sc.mag_off = true;
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    sc.run(&mut est, 2000);
    let start = est_yaw(&est);
    sc.run(&mut est, 30_000);
    // The gyro bias left after the start window is under 1e-3 rad/s here.
    assert!(wrap_pi(est_yaw(&est) - start).abs() < 0.03);
    assert!(!est.yaw_aligned());
    let f = est.state(sc.t()).flags;
    assert!(f.horizontal_position_valid && !f.heading_valid);
}

#[test]
fn without_a_compass_gnss_in_motion_corrects_the_heading_but_does_not_align_it() {
    // PX4's EKF2: GNSS aiding while moving makes the heading observable
    // (it is corrected), but only a heading source, or its yaw estimator
    // (GNSS velocity against the IMU, not here), sets `yaw_align`; the
    // position modes stay unavailable.
    let q = Quat::from_euler(0.0, 0.0, 0.9);
    let mut sc = Scenario::new(q, Vec3::ZERO, Vec3::ZERO, false);
    sc.mag_off = true;
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    assert!(est.is_initialized() && !est.yaw_aligned());
    for k in 0..20_000u32 {
        // Accelerate north and west in turn, then back (enough not to
        // look still): a heading error shows in the GNSS velocity.
        let a = match (k / 1000) % 4 {
            0 => Vec3::new(3.0, 0.0, 0.0),
            1 => Vec3::new(0.0, -3.0, 0.0),
            2 => Vec3::new(-3.0, 0.0, 0.0),
            _ => Vec3::new(0.0, 3.0, 0.0),
        };
        let _ = sc.step(&mut est, Vec3::ZERO, a);
    }
    let err = heading_error(&est, &sc.truth);
    assert!(err < 0.1, "heading error {err}");
    assert!(!est.yaw_aligned());
    let f = est.state(sc.t()).flags;
    assert!(!f.heading_valid && !f.supports_position_control());
    assert!(f.horizontal_position_valid);
}
