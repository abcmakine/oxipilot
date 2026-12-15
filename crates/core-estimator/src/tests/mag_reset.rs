// SPDX-License-Identifier: BSD-3-Clause
//! The compass resets the heading only when it is believable (bench
//! 2026-12-01: an uncalibrated Cube Orange compass, refused for 5 s, moved
//! a good heading by 47 and 229 degrees while the board was turned by hand
//! and set down).

use super::*;
use core_math::QuatExt;

/// Counts of what the steps reported.
#[derive(Default)]
struct Seen {
    resets: u32,
    inconsistent: u32,
    worst_error: f32,
}

fn steps(sc: &mut Scenario, est: &mut Estimator, omega: Vec3, n: u32, seen: &mut Seen) {
    for _ in 0..n {
        let rep = sc.step(est, omega, Vec3::ZERO);
        seen.resets += u32::from(rep.heading_reset);
        seen.inconsistent += u32::from(rep.mag_inconsistent);
        seen.worst_error = seen.worst_error.max(heading_error(est, &sc.truth));
    }
}

/// A board turned by hand: yaw both ways, rolled and pitched on the way.
fn turned_by_hand(sc: &mut Scenario, est: &mut Estimator, seen: &mut Seen) {
    for (omega, ms) in [
        (Vec3::new(0.0, 0.0, 0.6), 6000),
        (Vec3::new(0.3, 0.0, 0.0), 1000),
        (Vec3::new(0.0, 0.0, -0.8), 5000),
        (Vec3::new(-0.3, 0.3, 0.0), 1000),
        (Vec3::new(0.0, 0.0, 0.5), 8000),
        (Vec3::new(0.0, -0.3, 0.0), 1000),
        (Vec3::new(0.0, 0.0, -0.4), 9000),
    ] {
        steps(sc, est, omega, ms, seen);
    }
}

#[test]
fn an_uncalibrated_compass_does_not_move_a_good_heading_while_turned_and_set_down() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(heading_error(&est, &sc.truth) < 0.05);
    // A hard iron offset larger than the Earth's horizontal field (0.26 G
    // here): the measured heading is mostly the offset's.
    sc.mag_offset_body = Vec3::new(0.35, -0.25, 0.05);
    let mut seen = Seen::default();
    turned_by_hand(&mut sc, &mut est, &mut seen);
    // Set down, still, for 15 s: a steady wrong reading at rest.
    steps(&mut sc, &mut est, Vec3::ZERO, 15_000, &mut seen);
    assert_eq!(seen.resets, 0, "the compass snapped the heading");
    assert_eq!(seen.inconsistent, 1, "reported once");
    assert!(est.mag_distrusted());
    // Only samples inside the gate moved it, each a little.
    assert!(
        seen.worst_error < 0.5,
        "heading error up to {}",
        seen.worst_error
    );
}

#[test]
fn a_drifted_heading_with_a_consistent_compass_is_corrected_after_the_turn_not_during_it() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // The heading is 90 degrees off, and the compass was distrusted
    // earlier (a disturbance while turning): a steady reading at rest
    // would not be believed, a turn it follows is.
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.57))
        .compose(est.nav.q)
        .normalize();
    est.mag_distrusted = true;
    // Turned by hand on the ground.
    est.set_ground_hint(true);
    let mut seen = Seen::default();
    steps(&mut sc, &mut est, Vec3::new(0.0, 0.0, 0.4), 6000, &mut seen);
    assert_eq!(seen.resets, 0, "no snap while turning at 23 deg/s");
    assert!(heading_error(&est, &sc.truth) > 1.0);
    let mut delta = None;
    for _ in 0..3000 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        if rep.heading_reset {
            assert!(delta.is_none(), "one reset");
            delta = Some(rep.heading_delta_rad);
        }
    }
    let d = delta.expect("the compass followed the turn: the heading is reset");
    assert!((d + 1.57).abs() < 0.2, "change {d}");
    assert!(!est.mag_distrusted());
    assert!(
        heading_error(&est, &sc.truth) < 0.1,
        "heading {}",
        heading_error(&est, &sc.truth)
    );
}

#[test]
fn a_steady_compass_never_shown_wrong_still_corrects_a_heading_at_rest() {
    // No turn, no evidence against the compass: a steady reading over the
    // window resets a heading 90 degrees off (a start next to steel).
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, -1.57))
        .compose(est.nav.q)
        .normalize();
    est.set_ground_hint(true);
    let mut seen = Seen::default();
    steps(&mut sc, &mut est, Vec3::ZERO, 6000, &mut seen);
    assert_eq!(seen.resets, 1);
    assert!(heading_error(&est, &sc.truth) < 0.1);
}

#[test]
fn a_distrusted_compass_is_not_fused_until_it_follows_a_turn() {
    // PX4's `mag_fault`: a compass shown wrong is left out, not only kept
    // from resetting the heading; a turn it follows takes it back.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    est.set_ground_hint(true);
    est.mag_distrusted = true;
    // The bench without a GNSS fix (with one, the GNSS position moves the
    // yaw a little at rest through the position's attitude coupling).
    sc.gnss_off = true;
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, 0.1))
        .compose(est.nav.q)
        .normalize();
    let mut seen = Seen::default();
    steps(&mut sc, &mut est, Vec3::ZERO, 5000, &mut seen);
    assert_eq!(seen.resets, 0);
    let e = heading_error(&est, &sc.truth);
    assert!(e > 0.09, "the distrusted compass moved the heading: {e}");
    // Turned 140 degrees by hand: the compass follows, it is believed
    // again and fuses.
    steps(&mut sc, &mut est, Vec3::new(0.0, 0.0, 0.4), 6000, &mut seen);
    steps(&mut sc, &mut est, Vec3::ZERO, 3000, &mut seen);
    assert!(!est.mag_distrusted());
    let e = heading_error(&est, &sc.truth);
    assert!(e < 0.05, "{e}");
}

#[test]
fn in_flight_with_gnss_a_disturbed_compass_is_reported_not_believed() {
    // A field turned by 60 degrees (steel, a power lead) is steady, so it
    // looks consistent; with GNSS aiding and the vehicle in the air the
    // velocity keeps the heading (PX4 stops the compass instead of
    // resetting to it), and the refusal is reported once.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.mag_disturbance = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.05));
    let mut seen = Seen::default();
    steps(&mut sc, &mut est, Vec3::ZERO, 12_000, &mut seen);
    assert_eq!(seen.resets, 0);
    assert_eq!(seen.inconsistent, 1);
    // The 60 degrees never reach the heading.
    assert!(seen.worst_error < 0.08, "{}", seen.worst_error);
}

#[test]
fn in_flight_without_gnss_a_consistent_compass_corrects_a_drifted_heading() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    sc.gnss_off = true;
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, 1.2))
        .compose(est.nav.q)
        .normalize();
    let mut seen = Seen::default();
    steps(&mut sc, &mut est, Vec3::ZERO, 6000, &mut seen);
    assert_eq!(seen.resets, 1);
    assert!(heading_error(&est, &sc.truth) < 0.1);
}

/// A GNSS-aided hover whose heading drifted by `off` rad while the compass
/// was silent for 3 s; then the compass comes back, its reading plus
/// `offset_body`. Returns what the next 12 s reported.
fn hover_compass_back(off: f32, offset_body: Vec3) -> (Scenario, Estimator, Seen) {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.mag_off = true;
    sc.run(&mut est, 3000);
    est.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, off))
        .compose(est.nav.q)
        .normalize();
    sc.mag_off = false;
    sc.mag_offset_body = offset_body;
    let mut seen = Seen::default();
    steps(&mut sc, &mut est, Vec3::ZERO, 12_000, &mut seen);
    (sc, est, seen)
}

#[test]
fn in_a_gnss_hover_a_compass_back_after_silence_corrects_a_drifted_heading() {
    // DL-new-hover: in a hover the GNSS velocity cannot see the heading; a
    // compass that agrees with the world model resets it.
    let (sc, est, seen) = hover_compass_back(0.8, Vec3::ZERO);
    assert_eq!(seen.resets, 1);
    assert!(heading_error(&est, &sc.truth) < 0.1);
}

#[test]
fn in_a_gnss_hover_a_compass_unlike_the_model_does_not_reset_the_heading() {
    // A hard iron offset of 0.15 G: the strength and the inclination are
    // off the model's, the heading is kept and the refusal reported.
    let (_, _, seen) = hover_compass_back(0.0, Vec3::new(0.0, 0.15, -0.1));
    assert_eq!(seen.resets, 0);
    assert_eq!(seen.inconsistent, 1);
}
