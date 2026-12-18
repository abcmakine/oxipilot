// SPDX-License-Identifier: BSD-3-Clause
//! The magnetometer: a disturbed or invalid reading is refused, and a
//! heading refused for long is reset.

use super::*;

#[test]
fn a_disturbed_magnetometer_is_rejected_and_does_not_turn_the_heading() {
    // Roadmap D2: "rejected when inconsistent". A field turned by 60
    // degrees for 2 s (a power lead or steel next to the compass) is
    // refused by the innovation gate; the heading follows the gyro and no
    // reset happens before the 5 s limit.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    sc.mag_disturbance = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.05));
    let mut resets = 0;
    for _ in 0..2000 {
        resets += u32::from(sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).heading_reset);
    }
    assert_eq!(resets, 0);
    assert!(
        heading_error(&est, &sc.truth) < 0.05,
        "heading moved to the disturbance: {}",
        heading_error(&est, &sc.truth)
    );
    // The field is clean again: nothing to undo.
    sc.mag_disturbance = Quat::IDENTITY;
    sc.run(&mut est, 2000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    assert!(est.state(sc.t()).flags.heading_valid);
}

#[test]
fn a_non_finite_or_zero_magnetometer_reading_does_not_enter_the_filter() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    for bad in [
        Vec3::new(f32::NAN, 0.0, 0.3),
        Vec3::ZERO,
        Vec3::new(f32::INFINITY, 0.0, 0.0),
    ] {
        sc.mag_override = Some(bad);
        for _ in 0..500 {
            assert!(!sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).heading_reset);
        }
    }
    assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
    assert!(heading_error(&est, &sc.truth) < 0.05);
}

#[test]
fn heading_resets_when_the_magnetometer_is_rejected_continuously() {
    use core_math::QuatExt;
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    // Heading is off by 90° (e.g. wrong initialization next to an iron structure before takeoff).
    // On the ground: with GNSS, a reset needs the vehicle at rest there.
    est.set_ground_hint(true);
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.57))
        .compose(est.nav.q)
        .normalize();
    let mut resets = 0;
    for _ in 0..4900 {
        resets += u32::from(sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).heading_reset);
    }
    assert_eq!(resets, 0, "must not reset before 5 s have passed");
    assert!(
        heading_error(&est, &sc.truth) > 1.0,
        "the gate cannot correct a large error"
    );
    for _ in 0..300 {
        let before = est.nav.q.to_euler().z;
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        resets += u32::from(rep.heading_reset);
        if rep.heading_reset {
            // The reported change is the yaw's own (about -90 degrees here),
            // within the gyro's drift over one step.
            let moved = wrap_pi(est.nav.q.to_euler().z - before);
            assert!((moved - rep.heading_delta_rad).abs() < 0.01, "{moved}");
            assert!((rep.heading_delta_rad + 1.57).abs() < 0.2);
        } else {
            assert!(rep.heading_delta_rad == 0.0);
        }
    }
    assert_eq!(resets, 1);
    assert!(
        heading_error(&est, &sc.truth) < 0.1,
        "heading {}",
        heading_error(&est, &sc.truth)
    );
    assert!(est.covariance().cholesky().is_some());
    assert!(est.state(sc.t()).flags.supports_attitude_control());
}
