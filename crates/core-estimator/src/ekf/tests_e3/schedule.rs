// SPDX-License-Identifier: BSD-3-Clause
//! The start, the origin and the schedule: GNSS starts after the checks
//! and sets the origin, the delay is removed, the units keep their fusion
//! budget, and the same input gives the same estimate.

use super::*;

#[test]
fn gnss_starts_after_the_checks_with_the_tilt_and_yaw_aligned_and_sets_the_origin() {
    let mut r = Rig::new(Config::EKF2);
    r.run(9.0);
    let s = r.st();
    assert!(s.tilt_align, "fake position aligns the tilt: {s:?}");
    assert!(s.yaw_align);
    assert!(!s.gnss_pos && !s.gnss_vel, "before the 10 s of checks");
    assert!(s.origin.is_none());
    assert!(!s.horizontal_position_valid);
    r.run(4.0);
    let s = r.st();
    assert!(s.gnss_pos && s.gnss_vel, "{s:?}");
    assert!(
        !s.fake_pos && !s.valid_fake_pos,
        "GNSS replaces fake position"
    );
    let o = s.origin.expect("the origin is set");
    // Without a valid position the origin is the first fix.
    assert!((o.lat_1e7 - LAT0).abs() < 10 && (o.lon_1e7 - LON0).abs() < 10);
    assert!((o.alt_mm - ALT0_MM).abs() < 4000, "{}", o.alt_mm);
    assert!(s.horizontal_position_valid && s.horizontal_velocity_valid);
    assert!(s.global_position_valid);
    let out = r.f.output();
    assert!(out.pos_ned_m.max_abs() < 1.0, "{:?}", out.pos_ned_m);
    assert!(out.vel_ned_mps.max_abs() < 0.2, "{:?}", out.vel_ned_mps);
    assert_eq!(s.faults.negative_variance + s.faults.innovation_variance, 0);
}

#[test]
fn a_moving_vehicle_is_tracked_and_the_delay_is_removed() {
    let mut r = Rig::new(Config::EKF2);
    r.run(13.0);
    r.vel = Vec3::new(3.0, -2.0, 0.0);
    // A constant velocity needs no acceleration: the IMU stays the same.
    let start = r.pos;
    r.run(10.0);
    let out = r.f.output();
    let s = r.st();
    let o = s.origin.expect("origin");
    let truth = o.to_ned(
        fix(0, r.pos, Vec3::ZERO).lat_1e7,
        fix(0, r.pos, Vec3::ZERO).lon_1e7,
        ALT0_MM,
    );
    assert!(r.pos.x - start.x > 20.0);
    let e = Vec3::new(out.pos_ned_m.x - truth.x, out.pos_ned_m.y - truth.y, 0.0);
    // Velocity jumped from 0 to 3.6 m/s at once (no acceleration seen): the
    // filter follows within its gates.
    assert!(e.max_abs() < 1.0, "position error {e:?}");
    assert!(
        (out.vel_ned_mps - r.vel).max_abs() < 0.3,
        "{:?}",
        out.vel_ned_mps
    );
    assert!(s.horizontal_position_valid);
}

/// The units of the first period that fuses GNSS after the start, run by
/// hand one after the other.
fn gnss_period_units(cfg: Config) -> ([Unit; 16], usize) {
    let mut r = Rig::new(cfg);
    r.run(13.0);
    assert!(r.st().gnss_pos);
    let mut list = [Unit::Idle; 16];
    for _ in 0..400 {
        r.t_us += IMU_US;
        r.k += 1;
        r.f.on_imu(&crate::ekf::imu::ImuInput {
            t_us: r.t_us,
            dt_s: 1e-3,
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
            accel_clip: [false; 3],
        });
        if r.k.is_multiple_of(100) {
            let _ = r.f.push_gnss(&fix(r.t_us, Vec3::ZERO, Vec3::ZERO), GROUND);
        }
        let seq0 = r.f.correction.seq;
        let mut n = 0;
        while r.f.correction.seq == seq0 && n < list.len() {
            list[n] = r.f.run_delayed_unit();
            n += 1;
        }
        if list[..n].contains(&Unit::Fuse) {
            return (list, n);
        }
    }
    panic!("no GNSS period");
}

#[test]
fn every_unit_fuses_at_most_its_budget_and_a_gnss_period_fits_ten_steps() {
    // Run step by step: a period never needs more than its ten units.
    let mut r = Rig::started();
    let mut units = 0;
    let mut most = 0;
    let mut seq = r.f.correction.seq;
    for _ in 0..3000 {
        r.step();
        if r.last_unit != Unit::Idle {
            units += 1;
        }
        if r.f.correction.seq != seq {
            seq = r.f.correction.seq;
            most = most.max(units);
            units = 0;
        }
    }
    assert!(most <= 10, "a period needed {most} units");
    assert!(most >= 7, "GNSS periods were seen: {most}");
    assert_eq!(r.st().time_slip_us, 0);
    // One scalar per unit: the control unit fuses the first velocity axis,
    // four units the rest, in EKF2's order before the height; the height
    // unit fuses the barometer and queues the GNSS height (E3b), which one
    // more unit fuses (fake position does nothing while GNSS aids).
    let (list, n) = gnss_period_units(Config::EKF2);
    assert_eq!(
        &list[..n],
        &[
            Unit::Predict,
            Unit::Control,
            Unit::Fuse,
            Unit::Fuse,
            Unit::Fuse,
            Unit::Fuse,
            Unit::Height,
            Unit::Fuse
        ],
        "{:?}",
        &list[..n]
    );
    // Two scalars per unit (a 500 Hz loop): two fusion units.
    let mut cfg = Config::EKF2;
    cfg.fusions_per_unit = 2;
    let (list, n) = gnss_period_units(cfg);
    let fuses = list[..n].iter().filter(|u| **u == Unit::Fuse).count();
    assert_eq!(fuses, 2, "{:?}", &list[..n]);
    assert!(n <= 5, "fits a 500 Hz period: {:?}", &list[..n]);
}

#[test]
fn spreading_the_scalars_over_units_gives_the_same_estimate_as_fusing_them_together() {
    // The arithmetic is EKF2's whatever the schedule: the same sequence of
    // operations at the same horizon (ADR-0041 part 6).
    let run = |per_unit: u8| {
        let mut cfg = Config::EKF2;
        cfg.fusions_per_unit = per_unit;
        let mut r = Rig::new(cfg);
        r.run(16.0);
        r.f.delayed.d
    };
    assert_eq!(run(1), run(8));
}

#[test]
fn the_same_input_gives_the_same_estimate() {
    let run = || {
        let mut r = Rig::new(Config::EKF2);
        r.run(15.0);
        r.f.output()
    };
    assert_eq!(run(), run());
}
