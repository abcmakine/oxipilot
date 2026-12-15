// SPDX-License-Identifier: BSD-3-Clause
//! A compass that repeats one reading (the PX4 comparison's finding 002:
//! frozen for 12 s in a hover, the heading pinned while the vehicle turned
//! at 3 deg/s, the turn learned as gyro bias).

use super::*;

/// A GNSS-aided vehicle in a hover, its compass frozen at its current
/// reading while it turns at `rate` rad/s for `ms`; returns the worst
/// heading error and the worst z gyro bias error seen.
fn frozen_while_turning(sc: &mut Scenario, est: &mut Estimator, rate: f32, ms: u32) -> (f32, f32) {
    sc.mag_override = Some(sc.truth.q.rotate_inv(field()));
    let (mut worst_h, mut worst_b) = (0.0_f32, 0.0_f32);
    for _ in 0..ms {
        let _ = sc.step(est, Vec3::new(0.0, 0.0, rate), Vec3::ZERO);
        worst_h = worst_h.max(heading_error(est, &sc.truth));
        worst_b = worst_b.max((est.nav.bg.z - sc.truth.bg.z).abs());
    }
    (worst_h, worst_b)
}

fn hover() -> (Scenario, Estimator) {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::new(0.0, 0.0, 0.003), Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 8000);
    assert!(heading_error(&est, &sc.truth) < 0.03);
    (sc, est)
}

#[test]
fn a_frozen_compass_does_not_move_the_gyro_bias() {
    let (mut sc, mut est) = hover();
    // 3 deg/s for 12 s, as in the finding: 36 degrees turned.
    let (worst_h, worst_b) = frozen_while_turning(&mut sc, &mut est, 0.052, 12_000);
    assert!(est.mag_frozen());
    assert!(worst_b < 0.01, "gyro z bias off by {worst_b} rad/s");
    // Before the freeze is found the reading holds the heading back by at
    // most the detection turn; after it the gyro carries it, drifting by
    // what its bias estimate is off (the finding: up to 36 degrees).
    assert!(worst_h < 0.1, "heading error up to {worst_h}");
    let e = heading_error(&est, &sc.truth);
    assert!(e < 0.06, "heading error {e}");
}

#[test]
fn a_frozen_compass_is_reported_and_its_heading_undone() {
    let (mut sc, mut est) = hover();
    sc.mag_override = Some(sc.truth.q.rotate_inv(field()));
    let (mut inconsistent, mut resets) = (0, 0);
    for _ in 0..5000 {
        let rep = sc.step(&mut est, Vec3::new(0.0, 0.0, 0.052), Vec3::ZERO);
        inconsistent += u32::from(rep.mag_inconsistent);
        resets += u32::from(rep.heading_reset);
    }
    assert_eq!(inconsistent, 1, "announced once");
    assert_eq!(resets, 1, "the yaw is turned back to the gyro's once");
}

#[test]
fn a_healthy_compass_after_a_frozen_one_keeps_the_heading_in_a_hover() {
    let (mut sc, mut est) = hover();
    let _ = frozen_while_turning(&mut sc, &mut est, 0.052, 12_000);
    sc.mag_override = None;
    let mut worst = 0.0_f32;
    for _ in 0..20_000 {
        let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        worst = worst.max(heading_error(&est, &sc.truth));
    }
    assert!(!est.mag_frozen(), "its changing readings thaw it");
    assert!(worst < 0.1, "heading error up to {worst}");
    assert!(heading_error(&est, &sc.truth) < 0.03);
    assert!((est.nav.bg.z - sc.truth.bg.z).abs() < 0.005);
}

#[test]
fn a_noiseless_compass_on_a_still_vehicle_is_not_frozen() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 20_000);
    assert!(!est.mag_frozen());
}
