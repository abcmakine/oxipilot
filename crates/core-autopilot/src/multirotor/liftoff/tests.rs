// SPDX-License-Identifier: BSD-3-Clause
use super::*;

const G: f32 = 9.806_65;
const DT: f32 = 0.02;

/// Feeds a logged series (tenths of deg/s at 50 Hz); returns the time of
/// the first lift-off cue, s from the series' start.
fn first_lift(series: &[u16]) -> Option<f32> {
    let mut c = MotionCue::new();
    for (i, v) in series.iter().enumerate() {
        let w = (f32::from(*v) * 0.1).to_radians();
        c.update(DT, Vec3::new(w, 0.0, 0.0), G);
        if c.lifting() {
            #[allow(clippy::cast_precision_loss, reason = "short series")]
            return Some(i as f32 * DT);
        }
    }
    None
}

#[test]
fn the_logged_ground_runs_are_not_a_lift_off() {
    assert_eq!(first_lift(&super::flight1::GROUND_RUN_34A), None);
    assert_eq!(first_lift(&super::flight1::GROUND_RUN_34B), None);
}

#[test]
fn flight_35s_lift_off_is_seen_within_a_second() {
    // The series starts at 15.6 s; airborne from about 19.5 s.
    let at = first_lift(&super::flight1::FLIGHT_35).map(|s| 15.6 + s);
    assert!(at.is_some_and(|t| (19.4..20.5).contains(&t)), "{at:?}");
}

#[test]
fn flight_37s_lift_off_is_seen_within_a_second() {
    // The series starts at 9.0 s; airborne from about 12.45 s.
    let at = first_lift(&super::flight1::FLIGHT_37).map(|s| 9.0 + s);
    assert!(at.is_some_and(|t| (12.4..13.2).contains(&t)), "{at:?}");
}

#[test]
fn a_knock_is_not_a_lift_off() {
    // 40 ms at 100 deg/s (a hand on the frame), then still.
    let mut c = MotionCue::new();
    for i in 0..50 {
        let w = if i < 2 { 100f32.to_radians() } else { 0.0 };
        c.update(DT, Vec3::new(0.0, w, 0.0), G);
        assert!(!c.lifting(), "step {i}");
    }
}

#[test]
fn yaw_alone_is_not_rotation() {
    let mut c = MotionCue::new();
    for _ in 0..100 {
        c.update(DT, Vec3::new(0.0, 0.0, 3.0), G);
    }
    assert!(!c.lifting() && !c.rotating());
}

#[test]
fn free_fall_needs_its_hold_time() {
    let mut c = MotionCue::new();
    for _ in 0..10 {
        c.update(DT, Vec3::ZERO, 0.5);
    }
    assert!(!c.free_fall());
    for _ in 0..10 {
        c.update(DT, Vec3::ZERO, 0.5);
    }
    assert!(c.free_fall());
    c.update(DT, Vec3::ZERO, G);
    assert!(!c.free_fall());
}

#[test]
fn nan_readings_and_steps_change_nothing() {
    let mut c = MotionCue::new();
    for _ in 0..100 {
        c.update(DT, Vec3::new(f32::NAN, f32::NAN, 0.0), f32::NAN);
        c.update(f32::NAN, Vec3::new(5.0, 5.0, 0.0), 0.0);
        c.update(-1.0, Vec3::new(5.0, 5.0, 0.0), 0.0);
    }
    assert_eq!(c, MotionCue::new());
}
