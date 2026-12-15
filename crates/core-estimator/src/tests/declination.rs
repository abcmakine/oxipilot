// SPDX-License-Identifier: BSD-3-Clause
//! The heading is true, not magnetic (the PX4 comparison's finding 001:
//! about 3.7 degrees off at the SIH origin with the declination left 0).

use super::*;

#[test]
fn the_first_gnss_position_turns_a_magnetic_heading_to_true() {
    // Nothing configured: the compass aligns the yaw to magnetic north,
    // then the model's declination at the GNSS origin turns it to true.
    let mut sc = Scenario::new(
        Quat::from_euler(0.0, 0.0, 0.7),
        Vec3::ZERO,
        Vec3::ZERO,
        true,
    );
    let mut est = Estimator::new(EstimatorConfig::default());
    let decl = magmodel::lookup(LAT0, LON0).declination_rad;
    assert!(decl.abs() > 0.05, "the test needs a declination: {decl}");
    let mut delta = None;
    for _ in 0..3000 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        if rep.heading_reset {
            assert!(delta.is_none(), "one turn");
            delta = Some(rep.heading_delta_rad);
        }
    }
    let d = delta.expect("the declination's turn is reported");
    assert!((d - decl).abs() < 1e-4, "turned by {d}, declination {decl}");
    assert!((est.declination_rad() - decl).abs() < 1e-6);
    let e = heading_error(&est, &sc.truth);
    assert!(e < 0.02, "heading error {e}");
}

#[test]
fn without_gnss_the_configured_declination_is_used() {
    let mut sc = Scenario::new(
        Quat::from_euler(0.0, 0.0, -2.0),
        Vec3::ZERO,
        Vec3::ZERO,
        true,
    );
    sc.gnss_off = true;
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 3000);
    assert!((est.declination_rad() - cfg().mag_declination_rad).abs() < 1e-6);
    assert!(heading_error(&est, &sc.truth) < 0.02);
}

#[test]
fn the_declination_follows_a_long_flight_only_past_a_degree() {
    let mut d = crate::declination::Declination::new(0.0);
    assert!(d.on_position(LAT0, LON0).is_some());
    let at_origin = d.rad();
    // 50 m away: not looked up again.
    assert_eq!(d.on_position(LAT0 + 4500, LON0), None);
    // 0.5 degree east: looked up, but the change is under a degree.
    assert_eq!(d.on_position(LAT0, LON0 + 5_000_000), None);
    assert!((d.rad() - at_origin).abs() < 1e-6);
    // 20 degrees west: well over a degree; applied.
    let change = d.on_position(LAT0, LON0 - 200_000_000).expect("applied");
    assert!(change.abs() > crate::declination::APPLY_CHANGE_RAD);
    assert!((d.rad() - (at_origin + change)).abs() < 1e-5);
}

#[test]
fn a_position_off_the_globe_keeps_the_declination() {
    let mut d = crate::declination::Declination::new(0.03);
    assert_eq!(d.on_position(i32::MAX, i32::MAX), None);
    assert!((d.rad() - 0.03).abs() < 1e-9);
    assert!(!d.field().is_known());
}
