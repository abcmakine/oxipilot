// SPDX-License-Identifier: BSD-3-Clause
//! GNSS quality checks before a sample may be used (ADR-0041 part 2,
//! "GNSS position and velocity"; package E3), as PX4 runs them on every
//! receiver sample before EKF2 sees it (read 2026-11-25).
//!
//! **Two sets of checks run on every sample.** The *strict* set compares
//! the receiver's report with the `GNSS_REQ_*` thresholds: fix type,
//! satellites, PDOP, horizontal and vertical accuracy, speed accuracy,
//! spoofing and jamming, and, on the ground at rest, the drift of the
//! position and the speed (low-passed with 10 s). The *relaxed* set has
//! fixed limits: a 3D fix, accuracies under 50 m, speed accuracy under
//! 10 m/s, no spoofing or jamming.
//!
//! **Passing.** The sample is usable once the strict set has passed for
//! `GNSS_REQ_TIME` (10 s) without a failure: this is EKF2's 10 s start.
//! Once it has passed, a strict failure in flight falls back to the
//! relaxed set, which must pass for a tenth of that time (at least 1 s)
//! since the last relaxed failure. Disarmed on the ground the strict set
//! decides again. Seven seconds without a usable sample start the checks
//! over. Each check is enabled by its bit of `GNSS_CHECK`.
//!
//! **Not available here** (DL141): the core's fix carries no PDOP and no
//! spoofing or jamming report; [`GnssInput`] takes them (`NaN` and `false`
//! pass), and [`GnssInput::from_fix`] leaves them unknown.

use super::buffer::Stamped;
use core_types::geo::LocalOrigin;
use core_types::{GnssFix, GnssFixType, Vec3};

/// Too few satellites.
pub const CHECK_NSATS: u16 = 1;
/// Position dilution of precision too high.
pub const CHECK_PDOP: u16 = 2;
/// Horizontal position accuracy too low.
pub const CHECK_EPH: u16 = 4;
/// Vertical position accuracy too low.
pub const CHECK_EPV: u16 = 8;
/// Speed accuracy too low.
pub const CHECK_SACC: u16 = 16;
/// Horizontal position drift at rest too high.
pub const CHECK_HDRIFT: u16 = 32;
/// Vertical position drift at rest too high.
pub const CHECK_VDRIFT: u16 = 64;
/// Horizontal speed at rest too high.
pub const CHECK_HSPEED: u16 = 128;
/// Vertical speed at rest too high.
pub const CHECK_VSPEED: u16 = 256;
/// The receiver reports spoofing.
pub const CHECK_SPOOFED: u16 = 512;
/// Fix type too low.
pub const CHECK_FIX: u16 = 1024;
/// The receiver reports jamming.
pub const CHECK_JAMMED: u16 = 2048;
/// Every check.
pub const CHECK_ALL: u16 = 4095;

const DRIFT_CHECKS: u16 = CHECK_HDRIFT | CHECK_VDRIFT | CHECK_HSPEED | CHECK_VSPEED;
const RELAXED_CHECKS: u16 =
    CHECK_FIX | CHECK_EPH | CHECK_EPV | CHECK_SACC | CHECK_SPOOFED | CHECK_JAMMED;
/// Without a usable sample for this long the checks start over, us.
pub const PASS_TIMEOUT_US: u64 = 7_000_000;
/// Time constant of the drift filters at rest, s.
const DRIFT_FILTER_TAU_S: f32 = 10.0;

/// The thresholds (`GNSS_CHECK`, `GNSS_REQ_*`), PX4's names in the field
/// documentation and its defaults in [`CheckConfig::PX4`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CheckConfig {
    /// `GNSS_CHECK`: bit per check (the `CHECK_*` constants).
    pub check_mask: u16,
    /// `GNSS_REQ_NSATS`.
    pub req_nsats: u8,
    /// `GNSS_REQ_PDOP`.
    pub req_pdop: f32,
    /// `GNSS_REQ_EPH`, m.
    pub req_eph_m: f32,
    /// `GNSS_REQ_EPV`, m.
    pub req_epv_m: f32,
    /// `GNSS_REQ_SACC`, m/s.
    pub req_sacc_mps: f32,
    /// `GNSS_REQ_HDRIFT`, m/s.
    pub req_hdrift_mps: f32,
    /// `GNSS_REQ_VDRIFT`, m/s.
    pub req_vdrift_mps: f32,
    /// `GNSS_REQ_FIX` (3: 3D).
    pub req_fix: u8,
    /// `GNSS_REQ_TIME`, us: how long the strict checks must pass.
    pub req_time_us: u64,
}

impl CheckConfig {
    /// PX4's defaults.
    pub const PX4: Self = Self {
        check_mask: 2047,
        req_nsats: 6,
        req_pdop: 2.5,
        req_eph_m: 3.0,
        req_epv_m: 5.0,
        req_sacc_mps: 0.5,
        req_hdrift_mps: 0.1,
        req_vdrift_mps: 0.2,
        req_fix: 3,
        req_time_us: 10_000_000,
    };

    /// The enabled checks.
    #[must_use]
    pub const fn enabled(&self) -> u16 {
        self.check_mask & CHECK_ALL
    }

    /// How long a set must pass, us: the strict set `GNSS_REQ_TIME`, the
    /// relaxed set a tenth of it, at least 1 s.
    #[must_use]
    pub fn required_pass_us(&self, relaxed: bool) -> u64 {
        if relaxed {
            (self.req_time_us / 10).max(1_000_000)
        } else {
            self.req_time_us
        }
    }
}

/// One receiver sample as the checks and the filter take it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssInput {
    /// Time of the measurement (receiver delay not yet removed), us.
    pub t_us: u64,
    /// Fix type, PX4's numbers: 0..1 none, 2 2D, 3 3D, 4 differential,
    /// 5 RTK float, 6 RTK fixed.
    pub fix_type: u8,
    /// Latitude, 1e-7 degree.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub lon_1e7: i32,
    /// Height above the ellipsoid, mm.
    pub alt_mm: i32,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: Vec3,
    /// Horizontal position accuracy (1 SD), m.
    pub hacc_m: f32,
    /// Vertical position accuracy (1 SD), m.
    pub vacc_m: f32,
    /// Speed accuracy (1 SD), m/s.
    pub sacc_mps: f32,
    /// Satellites used.
    pub nsats: u8,
    /// Position dilution of precision (`NaN`: not reported, passes).
    pub pdop: f32,
    /// The receiver reports spoofing.
    pub spoofed: bool,
    /// The receiver reports jamming.
    pub jammed: bool,
}

impl GnssInput {
    /// The input from a core fix, at the fix's time; PDOP, spoofing and
    /// jamming are not reported by the core's fix.
    #[must_use]
    pub fn from_fix(f: &GnssFix) -> Self {
        let fix_type = match f.fix_type {
            GnssFixType::NoFix => 0,
            GnssFixType::Fix2d => 2,
            GnssFixType::Fix3d => 3,
            GnssFixType::Dgps => 4,
            GnssFixType::RtkFloat => 5,
            GnssFixType::RtkFixed => 6,
        };
        Self {
            t_us: f.t.as_micros(),
            fix_type,
            lat_1e7: f.lat_1e7,
            lon_1e7: f.lon_1e7,
            alt_mm: f.alt_mm,
            vel_ned_mps: f.vel_ned_mps,
            hacc_m: f.h_acc_m,
            vacc_m: f.v_acc_m,
            sacc_mps: f.s_acc_mps,
            nsats: f.satellites,
            pdop: f32::NAN,
            spoofed: false,
            jammed: false,
        }
    }
}

impl Stamped for GnssInput {
    fn t_us(&self) -> u64 {
        self.t_us
    }
}

/// What the vehicle is doing, for the checks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CheckContext {
    /// Armed.
    pub armed: bool,
    /// Airborne.
    pub in_air: bool,
    /// At rest (the land detector's at-rest state).
    pub at_rest: bool,
}

/// The checks' state for one receiver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssChecks {
    /// Failed strict checks of the last sample (every bit, enabled or not).
    pub strict_fail_flags: u16,
    /// Failed relaxed checks of the last sample.
    pub relaxed_fail_flags: u16,
    /// Filtered horizontal drift at rest, m/s (`NaN`: not computed).
    pub hdrift_mps: f32,
    /// Filtered vertical drift at rest, m/s.
    pub vdrift_mps: f32,
    /// Filtered horizontal speed at rest, m/s.
    pub hspeed_mps: f32,
    /// The last sample passed.
    pub passed: bool,
    /// The strict set decided the last sample.
    pub strict: bool,
    /// The strict set passed for its whole required time.
    pub passed_strict: bool,
    prev: Option<(i32, i32, i32, u64)>,
    deriv_filt: Vec3,
    vel_ne_filt: [f32; 2],
    vel_d_filt: f32,
    time_last_fail_us: u64,
    time_last_pass_us: u64,
    initial_strict_passed: bool,
}

impl Default for GnssChecks {
    fn default() -> Self {
        Self::new()
    }
}

fn set(flags: &mut u16, check: u16, failed: bool) {
    if failed {
        *flags |= check;
    } else {
        *flags &= !check;
    }
}

/// `v` above `lim`, or not a number (a missing accuracy fails).
fn above(v: f32, lim: f32) -> bool {
    v.is_nan() || v > lim
}

fn timed_out(t_us: u64, now_us: u64, timeout_us: u64) -> bool {
    t_us == 0 || t_us + timeout_us < now_us
}

impl GnssChecks {
    /// Nothing seen: the first sample counts as a failure.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            strict_fail_flags: 0,
            relaxed_fail_flags: 0,
            hdrift_mps: f32::NAN,
            vdrift_mps: f32::NAN,
            hspeed_mps: f32::NAN,
            passed: false,
            strict: true,
            passed_strict: false,
            prev: None,
            deriv_filt: Vec3::ZERO,
            vel_ne_filt: [0.0; 2],
            vel_d_filt: 0.0,
            time_last_fail_us: 0,
            time_last_pass_us: 0,
            initial_strict_passed: false,
        }
    }

    /// The enabled strict failures.
    #[must_use]
    pub fn strict_failures(&self, cfg: &CheckConfig) -> u16 {
        self.strict_fail_flags & cfg.enabled()
    }

    /// Runs both sets on a sample; `true` if it may be used.
    pub fn run(&mut self, cfg: &CheckConfig, g: &GnssInput, ctx: CheckContext) -> bool {
        let now = g.t_us;
        if self.time_last_pass_us != 0 && timed_out(self.time_last_pass_us, now, PASS_TIMEOUT_US) {
            self.passed = false;
            self.time_last_pass_us = 0;
            self.time_last_fail_us = 0;
            self.reset_drift_filters();
        }
        if self.time_last_fail_us == 0 {
            self.time_last_fail_us = now;
        }
        if !ctx.armed && !ctx.in_air {
            self.initial_strict_passed = false;
        }
        let strict_pass = self.run_strict(cfg, g, ctx);
        let relaxed_pass = self.run_relaxed(cfg, g);
        self.passed_strict =
            strict_pass && timed_out(self.time_last_fail_us, now, cfg.required_pass_us(false));
        self.passed = false;
        self.strict = true;
        if self.passed_strict {
            self.initial_strict_passed = true;
            self.passed = true;
        } else if self.initial_strict_passed {
            self.strict = false;
            if relaxed_pass {
                self.passed = timed_out(self.time_last_fail_us, now, cfg.required_pass_us(true));
            } else {
                self.time_last_fail_us = now;
            }
        } else if !strict_pass {
            self.time_last_fail_us = now;
        }
        self.prev = Some((g.lat_1e7, g.lon_1e7, g.alt_mm, now));
        if self.passed {
            self.time_last_pass_us = now;
        }
        self.passed
    }

    fn run_relaxed(&mut self, cfg: &CheckConfig, g: &GnssInput) -> bool {
        let f = &mut self.relaxed_fail_flags;
        set(f, CHECK_FIX, g.fix_type < 3);
        set(f, CHECK_EPH, above(g.hacc_m, 50.0));
        set(f, CHECK_EPV, above(g.vacc_m, 50.0));
        set(f, CHECK_SACC, above(g.sacc_mps, 10.0));
        set(f, CHECK_SPOOFED, g.spoofed);
        set(f, CHECK_JAMMED, g.jammed);
        *f & RELAXED_CHECKS & cfg.enabled() == 0
    }

    fn run_strict(&mut self, cfg: &CheckConfig, g: &GnssInput, ctx: CheckContext) -> bool {
        let f = &mut self.strict_fail_flags;
        set(f, CHECK_FIX, g.fix_type < cfg.req_fix);
        set(f, CHECK_NSATS, g.nsats < cfg.req_nsats);
        set(f, CHECK_PDOP, g.pdop > cfg.req_pdop);
        set(f, CHECK_EPH, above(g.hacc_m, cfg.req_eph_m));
        set(f, CHECK_EPV, above(g.vacc_m, cfg.req_epv_m));
        set(f, CHECK_SACC, above(g.sacc_mps, cfg.req_sacc_mps));
        set(f, CHECK_SPOOFED, g.spoofed);
        set(f, CHECK_JAMMED, g.jammed);
        self.run_on_ground(cfg, g, ctx);
        self.strict_fail_flags & cfg.enabled() == 0
    }

    #[allow(clippy::cast_precision_loss, reason = "sample intervals are small")]
    fn run_on_ground(&mut self, cfg: &CheckConfig, g: &GnssInput, ctx: CheckContext) {
        if ctx.in_air {
            // Passed while flying; on the ground and moving the last result
            // before the movement is kept.
            self.strict_fail_flags &= !DRIFT_CHECKS;
            self.reset_drift_filters();
            return;
        }
        if !ctx.at_rest {
            self.reset_drift_filters();
            return;
        }
        let (dn, de, dd, dt) = match self.prev {
            Some((lat, lon, alt, t)) => {
                let d = LocalOrigin::new(lat, lon, alt).to_ned(g.lat_1e7, g.lon_1e7, g.alt_mm);
                let dt = (g.t_us.saturating_sub(t) as f32 * 1e-6).clamp(0.001, DRIFT_FILTER_TAU_S);
                (d.x, d.y, d.z, dt)
            }
            None => (0.0, 0.0, 0.0, 0.001),
        };
        let k = dt / DRIFT_FILTER_TAU_S;
        let lim = Vec3::new(cfg.req_hdrift_mps, cfg.req_hdrift_mps, cfg.req_vdrift_mps) * 10.0;
        let rate = Vec3::new(dn, de, dd) * (1.0 / dt);
        let filt = rate * k + self.deriv_filt * (1.0 - k);
        self.deriv_filt = Vec3::new(
            filt.x.clamp(-lim.x, lim.x),
            filt.y.clamp(-lim.y, lim.y),
            filt.z.clamp(-lim.z, lim.z),
        );
        let fl = &mut self.strict_fail_flags;
        self.hdrift_mps = libm::sqrtf(
            self.deriv_filt.x * self.deriv_filt.x + self.deriv_filt.y * self.deriv_filt.y,
        );
        set(fl, CHECK_HDRIFT, self.hdrift_mps > cfg.req_hdrift_mps);
        self.vdrift_mps = self.deriv_filt.z.abs();
        set(fl, CHECK_VDRIFT, self.vdrift_mps > cfg.req_vdrift_mps);
        let hl = 10.0 * cfg.req_hdrift_mps;
        let vn = g.vel_ned_mps.x.clamp(-hl, hl);
        let ve = g.vel_ned_mps.y.clamp(-hl, hl);
        self.vel_ne_filt[0] = vn * k + self.vel_ne_filt[0] * (1.0 - k);
        self.vel_ne_filt[1] = ve * k + self.vel_ne_filt[1] * (1.0 - k);
        self.hspeed_mps = libm::sqrtf(
            self.vel_ne_filt[0] * self.vel_ne_filt[0] + self.vel_ne_filt[1] * self.vel_ne_filt[1],
        );
        set(fl, CHECK_HSPEED, self.hspeed_mps > cfg.req_hdrift_mps);
        let vl = 10.0 * cfg.req_vdrift_mps;
        let vd = g.vel_ned_mps.z.clamp(-vl, vl);
        self.vel_d_filt = vd * k + self.vel_d_filt * (1.0 - k);
        set(fl, CHECK_VSPEED, self.vel_d_filt.abs() > cfg.req_vdrift_mps);
    }

    fn reset_drift_filters(&mut self) {
        self.vel_ne_filt = [0.0; 2];
        self.vel_d_filt = 0.0;
        self.deriv_filt = Vec3::ZERO;
        self.hdrift_mps = f32::NAN;
        self.vdrift_mps = f32::NAN;
        self.hspeed_mps = f32::NAN;
    }
}
