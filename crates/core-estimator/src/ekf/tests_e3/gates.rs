// SPDX-License-Identifier: BSD-3-Clause
//! The innovation gates of the GNSS velocity and position, and a receiver
//! that fails its checks.

use super::*;

#[test]
fn a_velocity_beyond_the_gate_is_refused_and_one_inside_it_fuses() {
    let mut r = Rig::started();
    // 0.5 m/s is inside 5 SD of about 0.3 m/s.
    r.gnss_vel_offset = Vec3::new(0.5, 0.0, 0.0);
    r.run(0.5);
    let s = r.st();
    assert!(s.gnss_vel_test_ratio[0] < 1.0, "{s:?}");
    // 3 m/s is far outside: refused, the estimate does not follow it.
    r.gnss_vel_offset = Vec3::new(3.0, 0.0, 0.0);
    r.run(1.0);
    let s = r.st();
    assert!(s.gnss_vel_test_ratio[0] > 1.0, "{s:?}");
    assert!(r.f.output().vel_ned_mps.x < 1.0);
    assert!(
        s.gnss_vel,
        "still the velocity source within the reset time"
    );
    // A vertical velocity alone outside its gate refuses the whole sample.
    r.gnss_vel_offset = Vec3::new(0.0, 0.0, 3.0);
    r.run(0.5);
    let s = r.st();
    assert!(s.gnss_vel_test_ratio[2] > 1.0 && s.gnss_vel_test_ratio[0] < 1.0);
    assert!(r.f.output().vel_ned_mps.z.abs() < 0.5);
}

#[test]
fn a_position_beyond_the_gate_is_refused() {
    let mut r = Rig::started();
    r.gnss_offset = Vec3::new(1.0, 0.0, 0.0);
    r.run(0.5);
    assert!(
        r.st().gnss_pos_test_ratio[0] < 1.0,
        "1 m is inside the gate"
    );
    r.gnss_offset = Vec3::new(15.0, 0.0, 0.0);
    r.run(1.0);
    assert!(r.st().gnss_pos_test_ratio[0] > 1.0);
    assert!(r.f.output().pos_ned_m.x < 2.0);
}

#[test]
fn a_receiver_failing_its_checks_is_not_used_and_stops_after_seven_seconds() {
    // Never good enough: never used.
    let mut r = Rig::new(Config::EKF2);
    r.nsats = 4;
    r.run(15.0);
    let s = r.st();
    assert!(!s.gnss_pos && !s.gnss_vel && !s.gnss_usable);
    assert!(!s.horizontal_position_valid);
    assert_eq!(
        r.f.status().gnss_check_fail_flags & CHECK_NSATS,
        CHECK_NSATS
    );
    // Used, then the quality drops: fusion goes on for 7 s, then stops.
    let mut r = Rig::started();
    r.nsats = 4;
    r.run(6.5);
    assert!(r.st().gnss_pos, "within the reset time");
    r.run(1.0);
    let s = r.st();
    assert!(!s.gnss_pos && !s.gnss_vel, "{s:?}");
}
