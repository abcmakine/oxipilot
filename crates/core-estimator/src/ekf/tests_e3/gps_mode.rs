// SPDX-License-Identifier: BSD-3-Clause
//! `GPS_MODE`: dead reckoning marks a drifting receiver faulty, auto
//! resets to the receiver.

use super::*;

#[test]
fn gps_mode_dead_reckoning_marks_a_drifting_receiver_faulty_instead_of_resetting() {
    let mut cfg = Config::EKF2;
    cfg.gps_mode = GnssMode::DeadReckoning;
    let mut r = Rig::new(cfg);
    r.run(13.0);
    assert!(r.st().gnss_pos);
    let count0 = r.f.status().resets.pos_ne_count;
    r.gnss_offset = Vec3::new(1000.0, 0.0, 0.0);
    r.run(7.5);
    let s = r.st();
    assert_eq!(
        r.f.status().resets.pos_ne_count,
        count0,
        "no reset while the velocity fuses"
    );
    assert!(s.gnss_fault && !s.gnss_pos && !s.gnss_vel, "{s:?}");
    assert!(r.f.output().pos_ned_m.x.abs() < 5.0);
    // The faulty receiver no longer aids: dead reckoning for its time,
    // counted from a second before the velocity stopped (EKF2 holds the
    // time of the last aiding one second back while aided).
    r.run(3.0);
    assert!(r.st().horizontal_position_valid, "{:?}", r.st());
    r.run(1.5);
    assert!(!r.st().horizontal_position_valid);
    // A receiver that agrees again is fused, not reset to, and the fault
    // clears.
    r.gnss_offset = Vec3::ZERO;
    r.run(1.0);
    let s = r.st();
    assert!(s.gnss_pos && !s.gnss_fault, "{s:?}");
    assert_eq!(r.f.status().resets.pos_ne_count, count0);
}

#[test]
fn gps_mode_auto_resets_to_the_receiver_without_a_fault() {
    let mut r = Rig::started();
    r.gnss_offset = Vec3::new(1000.0, 0.0, 0.0);
    r.run(7.5);
    let s = r.st();
    assert!(s.gnss_pos && s.gnss_vel && !s.gnss_fault, "{s:?}");
    assert!((r.f.output().pos_ned_m.x - 1000.0).abs() < 3.0);
}
