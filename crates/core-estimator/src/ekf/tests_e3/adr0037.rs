// SPDX-License-Identifier: BSD-3-Clause
//! ADR-0037's GNSS tests restated against the new filter: the position
//! reset, the refused position flown on the velocity, dead reckoning and
//! the accuracy check's hysteresis.

use super::*;

#[test]
fn adr0037_position_resets_when_gnss_is_rejected_continuously() {
    let mut r = Rig::started();
    let count0 = r.f.status().resets.pos_ne_count;
    // The GNSS solution jumps 1 km (a spoofed signal or a receiver fault).
    r.gnss_offset = Vec3::new(1000.0, 0.0, 0.0);
    r.run(6.8);
    assert_eq!(
        r.f.status().resets.pos_ne_count,
        count0,
        "no reset before 7 s"
    );
    assert!(r.f.output().pos_ne_m_x() < 5.0, "the gate refuses the jump");
    // The velocity still fuses, so the position stays valid on it.
    let s = r.st();
    assert!(s.horizontal_position_valid && s.gnss_vel, "{s:?}");
    let before = r.f.output().pos_ned_m;
    r.run(0.7);
    let st = r.f.status();
    assert_eq!(st.resets.pos_ne_count, count0 + 1, "one reset after 7 s");
    let d = st.resets.pos_ne_last_m;
    assert!((d[0] - 1000.0).abs() < 5.0, "the delta is the jump: {d:?}");
    // The output follows the reset by its delta.
    let moved = r.f.output().pos_ned_m - before;
    assert!((moved.x - d[0]).abs() < 1.0, "{moved:?} vs {d:?}");
    assert!((r.f.output().pos_ned_m.x - 1000.0).abs() < 3.0);
    assert!(!r.st().gnss_fault);
}

trait PosX {
    fn pos_ne_m_x(&self) -> f32;
}
impl PosX for crate::ekf::filter::Output {
    fn pos_ne_m_x(&self) -> f32 {
        self.pos_ned_m.x
    }
}

#[test]
fn adr0037_a_refused_position_is_flown_on_the_fused_velocity_with_a_growing_uncertainty() {
    let mut r = Rig::started();
    let before = r.st().eph_m;
    let count0 = r.f.status().resets.pos_ne_count;
    r.gnss_offset = Vec3::new(15.0, 0.0, 0.0);
    for _ in 0..60 {
        r.run(0.1);
        let s = r.st();
        assert!(
            s.horizontal_position_valid && s.horizontal_velocity_valid,
            "{s:?}"
        );
    }
    assert_eq!(
        r.f.status().resets.pos_ne_count,
        count0,
        "no reset within the reset time"
    );
    assert!(
        r.f.output().pos_ned_m.x.abs() < 3.0,
        "the jump is not followed"
    );
    assert!(r.st().eph_m > before, "{} vs {before}", r.st().eph_m);
}

#[test]
fn adr0037_without_any_gnss_the_position_is_valid_for_the_dead_reckoning_time_only() {
    let mut r = Rig::started();
    r.gnss_off = true;
    // The last fix was at most 0.1 s before; 4.8 s later still valid.
    r.run(4.8);
    let s = r.st();
    assert!(
        s.horizontal_position_valid && s.horizontal_velocity_valid,
        "{s:?}"
    );
    assert!(s.inertial_dead_reckoning);
    r.run(0.4);
    let s = r.st();
    assert!(
        !s.horizontal_position_valid && !s.horizontal_velocity_valid,
        "{s:?}"
    );
    assert!(s.dead_reckoning_exceeded);
    // A fix that fuses again makes it valid after the accuracy test's
    // second of passing (PX4's probation).
    r.gnss_off = false;
    r.run(0.6);
    assert!(!r.st().dead_reckoning_exceeded);
    assert!(!r.st().horizontal_position_valid, "probation");
    r.run(1.0);
    assert!(r.st().horizontal_position_valid);
}

#[test]
fn adr0037_a_receiver_whose_position_and_velocity_are_both_refused_is_dead_reckoned_then_reset() {
    // ADR-0037's one-second rule is replaced by EKF2's behaviour (ADR-0041
    // and the note in ADR-0037): the estimate is flown for the dead
    // reckoning time, then both are reset to the receiver after 7 s.
    let mut r = Rig::started();
    let st0 = r.f.status().resets;
    r.gnss_offset = Vec3::new(40.0, 0.0, 0.0);
    r.gnss_vel_offset = Vec3::new(5.0, 0.0, 0.0);
    r.run(0.8);
    assert!(r.st().horizontal_position_valid);
    r.run(3.7);
    let s = r.st();
    assert!(
        s.inertial_dead_reckoning && s.horizontal_position_valid,
        "{s:?}"
    );
    r.run(1.0);
    let s = r.st();
    assert!(
        !s.horizontal_position_valid && !s.horizontal_velocity_valid,
        "{s:?}"
    );
    r.run(2.0);
    let st = r.f.status().resets;
    assert_eq!(st.pos_ne_count, st0.pos_ne_count + 1, "{st:?}");
    assert!(st.vel_ne_count > st0.vel_ne_count, "{st:?}");
    assert!((st.pos_ne_last_m[0] - 40.0).abs() < 5.0, "{st:?}");
    assert!((st.vel_ne_last_mps[0] - 5.0).abs() < 1.0, "{st:?}");
}

#[test]
fn adr0037_the_position_accuracy_check_has_hysteresis() {
    let mut r = Rig::started();
    r.gnss_off = true;
    assert!(r.st().horizontal_position_valid);
    // Sets the horizontal position variance to sd^2 in total and runs one
    // period (eph is the root of the summed variances).
    let set_sd = |r: &mut Rig, sd: f32, s: f32| {
        let d = &mut r.f.delayed.d;
        d.p[POS][POS] = 0.5 * sd * sd;
        d.p[POS + 1][POS + 1] = 0.5 * sd * sd;
        let seq = r.f.correction.seq;
        while r.f.correction.seq == seq {
            r.step();
        }
        let mut t = 0.0;
        while t < s {
            let d = &mut r.f.delayed.d;
            d.p[POS][POS] = 0.5 * sd * sd;
            d.p[POS + 1][POS + 1] = 0.5 * sd * sd;
            r.step();
            t += 0.001;
        }
        r.st().horizontal_position_valid
    };
    // PX4's 5 m (`COM_POS_FS_EPH`, DL180; ADR-0037's 3 m before).
    assert!(
        set_sd(&mut r, 10.0, 0.0),
        "10 m is kept once valid (12.5 m limit)"
    );
    assert!(!set_sd(&mut r, 13.0, 0.0), "13 m is beyond the keep limit");
    assert!(
        !set_sd(&mut r, 6.0, 0.5),
        "6 m does not make it valid again"
    );
    assert!(
        !set_sd(&mut r, 4.0, 0.5),
        "under 5 m: after a second of passing"
    );
    assert!(set_sd(&mut r, 4.0, 0.7), "valid again");
}
