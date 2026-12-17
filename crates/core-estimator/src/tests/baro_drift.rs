// SPDX-License-Identifier: BSD-3-Clause
//! A barometer whose offset drifts (the PX4 comparison's finding 005: to
//! 120 Pa, about 10 m, in a hover; the GNSS height refused for good and,
//! once the offset ended, the barometer too).

use super::*;

/// A GNSS-aided vehicle at rest whose barometer offset goes to `to_m`
/// over `ramp_ms` and is held for `hold_ms`; returns whether a height
/// reset was reported.
fn drift(sc: &mut Scenario, est: &mut Estimator, to_m: f32, ramp_ms: u32, hold_ms: u32) -> bool {
    let from = sc.baro_offset_m;
    let mut reset = false;
    for k in 0..ramp_ms + hold_ms {
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let f = (k.min(ramp_ms) as f32 / ramp_ms.max(1) as f32).min(1.0);
        sc.baro_offset_m = from + (to_m - from) * f;
        let rep = sc.step(est, Vec3::ZERO, Vec3::ZERO);
        reset |= rep.pos_reset_ned_m.is_some_and(|d| d.z.abs() > 1.0);
    }
    reset
}

/// Ten seconds at rest; with `noise` the GNSS frame's height (the origin
/// is one fix) is off the truth by up to a metre and a half.
fn hovering(noise: bool) -> (Scenario, Estimator) {
    let mut sc = Scenario::new(
        Quat::from_euler(0.0, 0.0, 0.4),
        Vec3::ZERO,
        Vec3::ZERO,
        noise,
    );
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 10_000);
    assert!(est.nav.p.z.abs() < 1.0, "{}", est.nav.p.z);
    (sc, est)
}

#[test]
fn a_drifting_barometer_does_not_pull_the_height_away_from_a_healthy_gnss_for_good() {
    let (mut sc, mut est) = hovering(true);
    // The barometer reads 10 m higher over 20 s and stays there.
    let reset = drift(&mut sc, &mut est, 10.0, 20_000, 20_000);
    assert!(reset, "the height was reset to GNSS");
    let e = est.nav.p.z - sc.truth.p.z;
    assert!(e.abs() < 1.5, "height error {e}");
    assert!(
        (est.baro_bias_m() - 10.0).abs() < 2.0,
        "{}",
        est.baro_bias_m()
    );
    assert!(est.state(sc.t()).flags.vertical_valid);
}

#[test]
fn after_a_refused_barometer_the_height_recovers_from_gnss() {
    let (mut sc, mut est) = hovering(false);
    // The finding's sequence: the offset reaches 10 m in 24 s, the
    // estimate follows the barometer and the GNSS height is refused; then
    // the offset ends at once and the barometer is refused too.
    let _ = drift(&mut sc, &mut est, 10.0, 24_000, 0);
    let _ = drift(&mut sc, &mut est, 0.0, 1, 12_000);
    let e = est.nav.p.z - sc.truth.p.z;
    assert!(e.abs() < 0.5, "height error {e}");
    assert!(est.nav.v.z.abs() < 0.5, "{}", est.nav.v.z);
    // The barometer fuses again: its offset, held still, keeps the height.
    let _ = drift(&mut sc, &mut est, 0.0, 1, 10_000);
    let e = est.nav.p.z - sc.truth.p.z;
    assert!(e.abs() < 0.5, "height error {e}");
}

#[test]
fn a_barometer_and_gnss_that_agree_reset_the_height_before_it_lapses() {
    let (mut sc, mut est) = hovering(false);
    // A faster ramp (10 m in 8 s): the estimate follows the barometer and
    // the GNSS height is refused, but the 7 s GNSS height reset has not
    // come yet when the offset ends. The barometer and the GNSS height
    // then agree, and both are refused against the estimate.
    let _ = drift(&mut sc, &mut est, 10.0, 8_000, 0);
    assert!(
        (est.nav.p.z - sc.truth.p.z).abs() > 4.0,
        "the estimate followed the barometer"
    );
    sc.baro_offset_m = 0.0;
    let mut lapsed = false;
    let mut reset = false;
    for _ in 0..3_000 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        reset |= rep.pos_reset_ned_m.is_some_and(|d| d.z.abs() > 1.0);
        lapsed |= !est.state(sc.t()).flags.vertical_valid;
    }
    assert!(reset, "the height was reset");
    assert!(!lapsed, "the height stayed valid");
    let e = est.nav.p.z - sc.truth.p.z;
    assert!(e.abs() < 0.5, "height error {e}");
}
