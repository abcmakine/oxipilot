// SPDX-License-Identifier: BSD-3-Clause
use super::*;

fn ts(ms: u64) -> Timestamp {
    Timestamp::from_micros(ms * 1000)
}

#[test]
fn too_few_samples_give_no_verdict() {
    let mut w = MagWindow::EMPTY;
    for k in 0..5 {
        w.push(ts(k * 10), 1.0, 0.45, 1.0, 0.0);
    }
    assert_eq!(w.verdict(), Verdict::Unknown);
}

#[test]
fn a_steady_innovation_at_rest_is_consistent_but_untested() {
    let mut w = MagWindow::EMPTY;
    for k in 0..500 {
        w.push(ts(k * 10), 1.57, 0.45, 1.0, 0.3);
    }
    assert_eq!(w.verdict(), Verdict::Consistent { tested: false });
    assert!((w.mean_innovation() - 1.57).abs() < 1e-4);
    assert_eq!(w.age_us(ts(4990)), 4_990_000);
}

#[test]
fn a_steady_innovation_through_a_turn_tests_the_compass() {
    let mut w = MagWindow::EMPTY;
    for k in 0..500u16 {
        let yaw = wrap_pi(f32::from(k) * 0.01);
        w.push(ts(u64::from(k) * 10), -2.0, 0.45, 1.0, yaw);
    }
    assert_eq!(w.verdict(), Verdict::Consistent { tested: true });
}

#[test]
fn an_innovation_that_wanders_with_the_heading_is_inconsistent() {
    let mut w = MagWindow::EMPTY;
    for k in 0..500u16 {
        let yaw = f32::from(k) * 0.005;
        w.push(ts(u64::from(k) * 10), 0.8 * libm::sinf(yaw), 0.45, 1.0, yaw);
    }
    assert_eq!(w.verdict(), Verdict::Inconsistent);
}

#[test]
fn a_window_across_plus_minus_pi_does_not_split() {
    let mut w = MagWindow::EMPTY;
    for k in 0..100 {
        let r = if k % 2 == 0 { 3.13 } else { -3.13 };
        w.push(ts(k * 10), r, 0.45, 1.0, 0.0);
    }
    assert_eq!(w.verdict(), Verdict::Consistent { tested: false });
    assert!(w.mean_innovation().abs() > 3.1);
}

#[test]
fn a_field_strength_that_changes_or_is_not_the_earths_is_inconsistent() {
    let mut w = MagWindow::EMPTY;
    for k in 0..100u16 {
        w.push(
            ts(u64::from(k) * 10),
            0.5,
            0.3 + f32::from(k) * 0.003,
            1.0,
            0.0,
        );
    }
    assert_eq!(w.verdict(), Verdict::Inconsistent);
    let mut w = MagWindow::EMPTY;
    for k in 0..100 {
        w.push(ts(k * 10), 0.5, 1.6, 1.0, 0.0);
    }
    assert_eq!(w.verdict(), Verdict::Inconsistent);
}

#[test]
fn a_non_finite_innovation_is_never_consistent() {
    let mut w = MagWindow::EMPTY;
    for k in 0..100 {
        w.push(
            ts(k * 10),
            if k == 50 { f32::NAN } else { 0.5 },
            0.45,
            1.0,
            0.0,
        );
    }
    assert_eq!(w.verdict(), Verdict::Inconsistent);
}

#[test]
fn a_window_matches_the_model_only_within_its_strength_and_inclination() {
    let model = MagField {
        declination_rad: 0.1,
        inclination_rad: 1.0,
        strength_gauss: 0.48,
    };
    let fill = |s: f32, i: f32| {
        let mut w = MagWindow::EMPTY;
        for k in 0..20 {
            w.push(ts(k * 10), 0.5, s, i, 0.0);
        }
        w
    };
    assert!(fill(0.48, 1.0).matches_model(&model));
    assert!(fill(0.52, 1.1).matches_model(&model));
    assert!(!fill(0.60, 1.0).matches_model(&model), "strength 25% off");
    assert!(
        !fill(0.48, 1.3).matches_model(&model),
        "inclination 17 deg off"
    );
    assert!(
        !fill(0.48, 1.0).matches_model(&MagField::NEUTRAL),
        "no model"
    );
    assert!(!MagWindow::EMPTY.matches_model(&model), "no samples");
}
