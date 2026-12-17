// SPDX-License-Identifier: BSD-3-Clause
//! Tests of package E3 (ADR-0041 part 7): GNSS quality checks, position
//! and velocity fusion with their gates, the reset after 7 s, `GPS_MODE`,
//! and dead reckoning, with ADR-0037's tests restated against the new
//! filter.
//!
//! This file holds the test rig the tests share; the tests are in
//! `tests_e3/`, one file per topic.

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

mod adr0037;
mod checks;
mod gates;
mod gps_mode;
mod resets;
mod schedule;
