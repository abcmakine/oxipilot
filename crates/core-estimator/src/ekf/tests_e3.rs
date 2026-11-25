// SPDX-License-Identifier: BSD-3-Clause
//! Tests of package E3 (ADR-0041 part 7): GNSS quality checks, position
//! and velocity fusion with their gates, the reset after 7 s, `GPS_MODE`,
//! and dead reckoning, with ADR-0037's tests restated against the new
//! filter.

use super::checks::{
    CHECK_EPH, CHECK_HDRIFT, CHECK_NSATS, CheckConfig, CheckContext, GnssChecks, GnssInput,
};
use super::covariance::GRAVITY_MPS2;
use super::filter::{Config, Ekf, Unit};
use super::gnss::GnssMode;
use super::reset::origin_at;
use super::state::{POS, VEL};
use core_math::QuatExt;
use core_math::ext::wrap_pi;
use core_types::Vec3;
use core_types::geo::LocalOrigin;

const IMU_US: u64 = 1_000;
const LAT0: i32 = 410_000_000;
const LON0: i32 = 290_000_000;
const ALT0_MM: i32 = 100_000;

/// ISA pressure at a height, Pa.
fn isa_pa(h_m: f32) -> f32 {
    101_325.0 * libm::powf(1.0 - 2.255_77e-5 * h_m, 5.255_88)
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations"
)]
fn ms(s: f32) -> u64 {
    (s * 1000.0) as u64
}

/// A receiver sample at the local position `ned` of the test's world.
#[allow(clippy::cast_possible_truncation, reason = "test positions are small")]
fn fix(t_us: u64, ned: Vec3, vel: Vec3) -> GnssInput {
    let o = LocalOrigin::new(LAT0, LON0, ALT0_MM);
    GnssInput {
        t_us,
        fix_type: 3,
        lat_1e7: LAT0 + libm::roundf(ned.x / o.m_per_lat) as i32,
        lon_1e7: LON0 + libm::roundf(ned.y / o.m_per_lon) as i32,
        alt_mm: ALT0_MM - libm::roundf(ned.z * 1000.0) as i32,
        vel_ned_mps: vel,
        hacc_m: 0.5,
        vacc_m: 0.8,
        sacc_mps: 0.2,
        nsats: 12,
        pdop: f32::NAN,
        spoofed: false,
        jammed: false,
    }
}

/// A vehicle at rest at the world's origin (or moving at `vel`), a 1 kHz
/// IMU, a 50 Hz barometer, a 10 Hz receiver and one delayed unit per step.
struct Rig {
    f: Ekf<24>,
    t_us: u64,
    k: u64,
    /// True position and velocity.
    pos: Vec3,
    vel: Vec3,
    /// What the receiver adds to the truth.
    gnss_offset: Vec3,
    gnss_vel_offset: Vec3,
    gnss_off: bool,
    /// The receiver's satellites (quality).
    nsats: u8,
    /// The heading was given to the filter.
    yaw_given: bool,
    /// Push system flags (in air, at rest) every 20 steps.
    flags: Option<(bool, bool)>,
    /// The unit the last step ran.
    last_unit: Unit,
}

impl Rig {
    fn new(cfg: Config) -> Self {
        Self {
            f: Ekf::new(cfg),
            t_us: 0,
            k: 0,
            pos: Vec3::ZERO,
            vel: Vec3::ZERO,
            gnss_offset: Vec3::ZERO,
            gnss_vel_offset: Vec3::ZERO,
            gnss_off: false,
            nsats: 12,
            yaw_given: false,
            flags: None,
            last_unit: Unit::Idle,
        }
    }

    fn step(&mut self) {
        self.t_us += IMU_US;
        self.k += 1;
        self.pos += self.vel * 1e-3;
        self.f.on_imu(&super::imu::ImuInput {
            t_us: self.t_us,
            dt_s: 1e-3,
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
            accel_clip: [false; 3],
        });
        if self.k.is_multiple_of(20) {
            self.f.push_baro(self.t_us, isa_pa(-self.pos.z));
            if let Some((in_air, at_rest)) = self.flags {
                self.f.push_system_flags(self.t_us, in_air, false, at_rest);
            }
        }
        if self.k.is_multiple_of(100) && !self.gnss_off {
            // The sample describes the truth 110 ms ago (the receiver's
            // delay, which the filter removes).
            let p = self.pos - self.vel * 0.110 + self.gnss_offset;
            let mut g = fix(self.t_us, p, self.vel + self.gnss_vel_offset);
            g.nsats = self.nsats;
            let ctx = CheckContext {
                armed: false,
                in_air: false,
                at_rest: self.flags.is_some_and(|f| f.1),
            };
            let _ = self.f.push_gnss(&g, ctx);
        }
        if !self.yaw_given && self.f.correction.status.initialised {
            self.f.align_yaw(0.0, 0.01);
            self.yaw_given = true;
        }
        self.last_unit = self.f.run_delayed_unit();
    }

    fn run(&mut self, s: f32) {
        for _ in 0..ms(s) {
            self.step();
        }
    }

    fn st(&self) -> super::filter::DelayedStatus {
        self.f.status().delayed
    }

    /// At rest with good GNSS until the position fuses and is valid.
    fn started() -> Self {
        let mut r = Self::new(Config::EKF2);
        r.run(13.0);
        let s = r.st();
        assert!(s.gnss_pos && s.gnss_vel, "{s:?}");
        assert!(s.horizontal_position_valid, "{s:?}");
        r
    }
}

// ---- the checks ----

fn good(t_us: u64) -> GnssInput {
    fix(t_us, Vec3::ZERO, Vec3::ZERO)
}

const GROUND: CheckContext = CheckContext {
    armed: false,
    in_air: false,
    at_rest: true,
};
const FLYING: CheckContext = CheckContext {
    armed: true,
    in_air: true,
    at_rest: false,
};

#[test]
fn a_receiver_is_used_only_after_ten_seconds_of_passing_the_strict_checks() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let mut first_pass = None;
    for k in 1..=150u64 {
        let t = k * 100_000;
        if c.run(&cfg, &good(t), GROUND) && first_pass.is_none() {
            first_pass = Some(t);
        }
    }
    // The first sample counts as a failure; 10 s later it passes.
    let t = first_pass.expect("passes");
    assert!((10_100_000..=10_300_000).contains(&t), "{t}");
}

#[test]
fn a_strict_failure_starts_the_ten_seconds_again() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let mut t = 0;
    let mut run = |c: &mut GnssChecks, g: &dyn Fn(u64) -> GnssInput, s: f32| {
        let mut last = false;
        for _ in 0..ms(s) / 100 {
            t += 100_000;
            last = c.run(&cfg, &g(t), GROUND);
        }
        last
    };
    assert!(!run(&mut c, &good, 8.0));
    let few = |t| GnssInput {
        nsats: 4,
        ..good(t)
    };
    assert!(!run(&mut c, &few, 0.5));
    assert_eq!(c.strict_failures(&cfg) & CHECK_NSATS, CHECK_NSATS);
    assert!(!run(&mut c, &good, 9.5), "the timer restarted");
    assert!(run(&mut c, &good, 1.0));
}

#[test]
fn in_flight_a_strict_failure_falls_back_to_the_relaxed_checks() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let mut t = 0;
    for _ in 0..120 {
        t += 100_000;
        let _ = c.run(&cfg, &good(t), GROUND);
    }
    assert!(c.passed);
    // In flight the accuracy degrades to 8 m: strict fails, relaxed passes.
    let poor = |t| GnssInput {
        hacc_m: 8.0,
        ..good(t)
    };
    t += 100_000;
    assert!(c.run(&cfg, &poor(t), FLYING), "relaxed passes");
    assert!(!c.strict);
    assert_eq!(c.strict_failures(&cfg) & CHECK_EPH, CHECK_EPH);
    // Beyond the relaxed limit (50 m) it fails, and passes again only
    // after a tenth of the required time (1 s).
    let bad = |t| GnssInput {
        hacc_m: 60.0,
        ..good(t)
    };
    t += 100_000;
    assert!(!c.run(&cfg, &bad(t), FLYING));
    t += 100_000;
    assert!(
        !c.run(&cfg, &poor(t), FLYING),
        "1 s of relaxed passing first"
    );
    for _ in 0..11 {
        t += 100_000;
        let _ = c.run(&cfg, &poor(t), FLYING);
    }
    assert!(c.passed);
    // Landed and disarmed, the strict set decides again.
    t += 100_000;
    assert!(!c.run(&cfg, &poor(t), GROUND));
}

#[test]
fn a_drifting_position_at_rest_fails_and_flying_clears_the_drift_checks() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let o = LocalOrigin::new(LAT0, LON0, ALT0_MM);
    // 0.5 m/s north while at rest on the ground.
    for k in 1..=200u64 {
        let t = k * 100_000;
        #[allow(clippy::cast_precision_loss, reason = "small")]
        let n = 0.5 * t as f32 * 1e-6;
        #[allow(clippy::cast_possible_truncation, reason = "small")]
        let g = GnssInput {
            lat_1e7: LAT0 + libm::roundf(n / o.m_per_lat) as i32,
            ..good(t)
        };
        let _ = c.run(&cfg, &g, GROUND);
    }
    assert!(!c.passed);
    assert_eq!(c.strict_failures(&cfg) & CHECK_HDRIFT, CHECK_HDRIFT);
    assert!(c.hdrift_mps > 0.1, "{}", c.hdrift_mps);
    let _ = c.run(&cfg, &good(20_100_000), FLYING);
    assert_eq!(c.strict_failures(&cfg) & CHECK_HDRIFT, 0);
    // A disabled check does not count.
    let cfg2 = CheckConfig {
        check_mask: CheckConfig::PX4.check_mask & !CHECK_NSATS,
        ..CheckConfig::PX4
    };
    let mut c = GnssChecks::new();
    let mut passed = false;
    for k in 1..=120u64 {
        let g = GnssInput {
            nsats: 3,
            ..good(k * 100_000)
        };
        passed = c.run(&cfg2, &g, GROUND);
    }
    assert!(passed);
}

// ---- start, origin, schedule ----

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
        r.f.on_imu(&super::imu::ImuInput {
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

// ---- gates ----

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

// ---- ADR-0037 restated ----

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
impl PosX for super::filter::Output {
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

// ---- GPS_MODE ----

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

// ---- resets ----

#[test]
fn a_heading_reset_turns_the_velocity_and_the_output_follows_it() {
    let mut r = Rig::started();
    r.vel = Vec3::new(2.0, 0.0, 0.0);
    r.run(3.0);
    r.gnss_off = true;
    let yaw0 = r.f.output().q.to_euler().z;
    r.f.align_yaw(0.5, 0.01);
    // Taken at the next period, reported with its correction.
    r.run(0.03);
    let st = r.f.status();
    assert!(
        (st.resets.yaw_last_rad - 0.5).abs() < 0.05,
        "{:?}",
        st.resets
    );
    let yaw = r.f.output().q.to_euler().z;
    assert!((wrap_pi(yaw - yaw0) - 0.5).abs() < 0.05, "{yaw} {yaw0}");
    // The velocity turned by the same angle.
    let v = r.f.output().vel_ned_mps;
    let ang = libm::atan2f(v.y, v.x);
    assert!((ang - 0.5).abs() < 0.1, "{v:?}");
}

#[test]
fn an_origin_set_while_the_position_is_valid_keeps_the_estimate_in_place() {
    let p = Vec3::new(12.0, -7.0, -3.0);
    let o = origin_at(LAT0, LON0, ALT0_MM, p);
    let back = o.to_ned(LAT0, LON0, ALT0_MM);
    assert!((back - p).max_abs() < 0.02, "{back:?}");
    // Longitude wrap.
    let o = origin_at(0, 1_799_999_999, 0, Vec3::new(0.0, -30.0, 0.0));
    let back = o.to_ned(0, 1_799_999_999, 0);
    assert!((back.y + 30.0).abs() < 0.05, "{back:?}");
}

#[test]
fn the_velocity_reset_after_seven_seconds_is_reported() {
    let mut r = Rig::started();
    let c0 = r.f.status().resets.vel_ne_count;
    r.gnss_vel_offset = Vec3::new(4.0, 0.0, 0.0);
    r.run(6.5);
    assert_eq!(r.f.status().resets.vel_ne_count, c0);
    r.run(1.0);
    let st = r.f.status().resets;
    assert!(st.vel_ne_count > c0, "{st:?}");
    assert!((st.vel_ne_last_mps[0] - 4.0).abs() < 0.5, "{st:?}");
    let _ = VEL;
}

#[test]
fn every_state_set_starts_gnss() {
    fn one<const N: usize>() {
        let mut f: Ekf<N> = Ekf::new(Config::EKF2);
        let mut t = 0u64;
        let mut given = false;
        for k in 1..=13_000u64 {
            t += IMU_US;
            f.on_imu(&super::imu::ImuInput {
                t_us: t,
                dt_s: 1e-3,
                gyro_rps: Vec3::ZERO,
                accel_mps2: Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
                accel_clip: [false; 3],
            });
            if k.is_multiple_of(20) {
                f.push_baro(t, isa_pa(0.0));
            }
            if k.is_multiple_of(100) {
                let _ = f.push_gnss(&good(t), GROUND);
            }
            if !given && f.correction.status.initialised {
                f.align_yaw(0.0, 0.01);
                given = true;
            }
            let _ = f.run_delayed_unit();
        }
        let s = f.status().delayed;
        assert!(
            s.gnss_pos && s.gnss_vel && s.horizontal_position_valid,
            "N={N}: {s:?}"
        );
    }
    one::<24>();
    one::<22>();
    one::<18>();
    one::<16>();
}
