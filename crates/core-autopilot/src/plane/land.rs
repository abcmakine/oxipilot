// SPDX-License-Identifier: BSD-3-Clause
//! The plane's landing (ADR-0060 PN3), as PX4's fixed-wing auto landing
//! (its behaviour and defaults, not its code):
//!
//! - **Straight** (a mission's Land item, which has no point of its own):
//!   the touchdown point is ahead on the course flown when the item
//!   starts, as far as the glide slope `FW_LND_ANG` needs from the height
//!   there; the approach is the leg from the item's start to it, and the
//!   height target is the glide slope's at the distance still to go,
//!   never above the plane's own height (below the slope it flies level
//!   until it meets it, PX4's rule).
//! - **Circular** (Land mode; PX4 lands so when no approach is planned):
//!   a circle of `NAV_LOITER_RAD` around the point where Land began,
//!   sinking at the glide slope's rate at the trim airspeed.
//! - **The flare**, latched, from [`flare_height_m`] above the ground:
//!   the motor off, the track kept, the pitch from the sink rate
//!   ([`Flare`]): the sink it aims for falls with the height, from the
//!   sink at the flare's start to `FW_LND_FL_SINK` at the ground (an
//!   exponential flare; PX4 ramps its height rate between the same two
//!   over `FW_LND_FL_TIME`, and its pitch limits from the start's), and the
//!   pitch moves from the one at the start by the sink's error, more sink
//!   nose up, less (or a climb) nose down, so it does not balloon; at
//!   most `FW_LND_FL_PMAX`, at least `FW_LND_FL_PMIN` unless the start was
//!   lower.
//!
//! **The ground** (finding 008 of the PX4 comparison): home less
//! `FW_LND_HOME_AGL`. Home is where the plane was armed; a plane of this
//! class is thrown from the hand (ADR-0060 PN2), so home is the hand's
//! height, about 1.5 m above the ground, and a flare measured from home
//! started that much too high, floated for 9 s and touched down about
//! 100 m long. PX4 measures from the landing point's height, which is
//! home's when its home is on the ground; a mission's Land item here has
//! no height of its own. A downward range sensor, when it sees the
//! ground, gives the flare's height instead (PX4's terrain for the
//! flare).

use core_math::QuatExt as _;
use core_types::nav::SetpointKind;
use core_types::{FlightMode, State, Vec3};

use super::guidance;
use super::nav::{Demand, Vertical};
use super::params::FwLandParams;
use crate::Autopilot;

/// The flare's height also covers this long at the sink rate before it,
/// s (PX4's `FW_LND_FL_TIME` default; a constant here).
pub(crate) const FLARE_TIME_S: f32 = 1.0;

/// How much the flare raises the nose per m/s of sink above the sink it
/// aims for (and lowers it per m/s below), rad per m/s.
const FLARE_PITCH_PER_MPS: f32 = 0.15;

/// The slowest sink a flare plans with at its start, m/s: the time
/// constant of its sink stays finite.
const FLARE_MIN_SINK_MPS: f32 = 0.1;

/// The flare, from its start to the touchdown: what it began with.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Flare {
    /// The pitch at the start, rad.
    pub pitch0_rad: f32,
    /// The time constant of the sink it aims for, s: its height over the
    /// sink at the start.
    pub tau_s: f32,
}

impl Flare {
    /// Not flaring.
    pub(crate) const fn new() -> Self {
        Self {
            pitch0_rad: 0.0,
            tau_s: 1.0,
        }
    }

    /// A flare that starts `height_m` above the ground at the pitch
    /// `pitch_rad`, sinking at `sink_mps`. Non-finite values are taken as
    /// level and as the flare's lowest sink.
    pub(crate) fn start(pitch_rad: f32, height_m: f32, sink_mps: f32) -> Self {
        let sink = if sink_mps.is_finite() {
            sink_mps.max(FLARE_MIN_SINK_MPS)
        } else {
            FLARE_MIN_SINK_MPS
        };
        let h = if height_m.is_finite() {
            height_m.max(0.0)
        } else {
            0.0
        };
        Self {
            pitch0_rad: if pitch_rad.is_finite() {
                pitch_rad
            } else {
                0.0
            },
            tau_s: (h / sink).max(1e-3),
        }
    }
}

impl Default for Flare {
    fn default() -> Self {
        Self::new()
    }
}

/// Where a landing is.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(crate) enum Phase {
    /// Not landing (the next landing set point is set up afresh).
    #[default]
    Off,
    /// On the approach or the descending circle.
    Approach,
    /// Flaring, to the touchdown (latched until the landing ends).
    Flare,
}

/// The sink rate of the glide slope `FW_LND_ANG` at `speed_mps`, m/s.
#[must_use]
pub(crate) fn glide_sink_mps(p: &FwLandParams, speed_mps: f32) -> f32 {
    let s = if speed_mps.is_finite() {
        speed_mps.max(0.0)
    } else {
        0.0
    };
    s * libm::sinf(p.lnd_ang_deg.to_radians())
}

/// The height above the ground the flare starts at, m: `FW_LND_FLALT`,
/// or higher when the plane sinks fast ([`FLARE_TIME_S`] at `sink_mps`).
#[must_use]
pub(crate) fn flare_height_m(p: &FwLandParams, sink_mps: f32) -> f32 {
    let by_time = if sink_mps.is_finite() {
        FLARE_TIME_S * sink_mps.max(0.0)
    } else {
        0.0
    };
    p.flalt_m.max(by_time)
}

/// The sink the flare aims for `height_m` above the ground, m/s: the
/// height over the flare's time constant, at least `FW_LND_FL_SINK`.
#[must_use]
pub(crate) fn flare_sink_mps(p: &FwLandParams, f: &Flare, height_m: f32) -> f32 {
    let h = if height_m.is_finite() {
        height_m.max(0.0)
    } else {
        0.0
    };
    (h / f.tau_s.max(1e-3)).max(p.fl_sink_mps)
}

/// The flare's pitch `height_m` above the ground at the climb rate
/// `climb_mps` (up positive), rad: the start's pitch, raised by the sink
/// beyond [`flare_sink_mps`] and lowered by the sink short of it (a climb
/// lowers it most), within `FW_LND_FL_PMIN` (or the start's pitch when
/// lower) and `FW_LND_FL_PMAX`. A NaN climb rate is taken as the target
/// (no pull-up from a bad reading).
#[must_use]
pub(crate) fn flare_pitch_rad(p: &FwLandParams, f: &Flare, height_m: f32, climb_mps: f32) -> f32 {
    let target = flare_sink_mps(p, f, height_m);
    let err = if climb_mps.is_finite() {
        -climb_mps - target
    } else {
        0.0
    };
    let hi = p.fl_pmax_deg.to_radians();
    let lo = p.fl_pmin_deg.to_radians().min(f.pitch0_rad).min(hi);
    (f.pitch0_rad + FLARE_PITCH_PER_MPS * err).clamp(lo, hi)
}

/// The straight approach's touchdown point from `start` (north, east, m)
/// along `course_rad` (from north, clockwise) for `height_m` above the
/// ground on the glide slope `FW_LND_ANG`. A non-finite course or height,
/// or none, lands at `start`.
#[must_use]
pub(crate) fn touchdown_ne(
    p: &FwLandParams,
    start: [f32; 2],
    course_rad: f32,
    height_m: f32,
) -> [f32; 2] {
    let tan = libm::tanf(p.lnd_ang_deg.to_radians());
    if !(course_rad.is_finite() && height_m.is_finite() && height_m > 0.0 && tan > 1e-3) {
        return start;
    }
    let d = height_m / tan;
    [
        start[0] + d * libm::cosf(course_rad),
        start[1] + d * libm::sinf(course_rad),
    ]
}

/// The straight approach's height above the ground at `pos` on the glide
/// slope from `from` (entered `entry_m` above the ground) to `to`, m: the
/// slope's height at the distance along the leg still to fly, never above
/// the entry (and below zero past the touchdown point, as PX4's: the flare
/// comes first). A leg shorter than a metre gives zero.
#[must_use]
pub(crate) fn slope_height_m(pos: [f32; 2], from: [f32; 2], to: [f32; 2], entry_m: f32) -> f32 {
    let leg = [to[0] - from[0], to[1] - from[1]];
    let len = libm::sqrtf(leg[0] * leg[0] + leg[1] * leg[1]);
    if !(len >= 1.0 && entry_m.is_finite()) {
        return 0.0;
    }
    let to_go = ((to[0] - pos[0]) * leg[0] + (to[1] - pos[1]) * leg[1]) / len;
    let h = (to_go * entry_m / len).min(entry_m);
    if h.is_finite() { h } else { 0.0 }
}

impl Autopilot {
    /// One step of a landing whose set point is the triplet's `current`:
    /// a mission's Land item lands straight ahead, Land mode on a
    /// descending circle around its point; both flare from
    /// [`flare_height_m`].
    pub(crate) fn plane_landing(&mut self, st: &State, g: &guidance::Gains) -> Demand {
        let straight = self.mode == FlightMode::Mission;
        if self.plane.land == Phase::Off {
            self.plane.land = Phase::Approach;
            if straight {
                self.plane_approach(st);
            }
        }
        let p = self.params.fw_lnd;
        let ground = self.landing_ground_m();
        let height = st.altitude_m() - ground;
        let (cur, prev) = (self.nav.triplet.current, self.nav.triplet.previous);
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let to = [cur.pos_ned_m.x, cur.pos_ned_m.y];
        let from = [prev.pos_ned_m.x, prev.pos_ned_m.y];
        let on_leg = straight && prev.valid;
        let c = if on_leg {
            self.plane.circle_trim.reset();
            guidance::leg(pos, vel, from, to, g)
        } else {
            let r = if cur.loiter_radius_m.abs() > 0.0 {
                cur.loiter_radius_m
            } else {
                self.params.fw_nav.loiter_rad_m
            };
            let step = self.circle_trim_step();
            guidance::circle(pos, vel, to, r, g, step)
        };
        let sink = -st.climb_rate_mps();
        // The flare's height: the range sensor's when it sees the ground.
        let flare_h = self.ground_range_m().unwrap_or(height);
        if self.plane.land == Phase::Approach && flare_h < flare_height_m(&p, sink) {
            self.plane.land = Phase::Flare;
            self.plane.flare = Flare::start(st.att.to_euler().y, flare_h, sink);
        }
        if self.plane.land == Phase::Flare {
            self.plane.flare_pitch_rad =
                flare_pitch_rad(&p, &self.plane.flare, flare_h, st.climb_rate_mps());
            return Demand {
                roll_rad: c.roll_rad,
                alt_m: st.altitude_m(),
                vertical: Vertical::Flare,
            };
        }
        let alt_m = if on_leg {
            // On the slope, or level until it meets it (never a climb).
            let entry = prev.altitude_m() - ground;
            ground + slope_height_m(pos, from, to, entry).min(height)
        } else {
            // The glide slope's sink rate, as AltHold's height error.
            let rate = glide_sink_mps(&p, self.params.fw_att.airspd_trim_mps);
            st.altitude_m() - rate * self.params.fw_alt.alt_tc_s
        };
        Demand {
            roll_rad: c.roll_rad,
            alt_m,
            vertical: Vertical::Height,
        }
    }

    /// The height of the landing's ground, m, up positive (the
    /// estimator's local frame): home less `FW_LND_HOME_AGL`.
    fn landing_ground_m(&self) -> f32 {
        self.nav.home_alt_m - self.params.fw_lnd.home_agl_m.max(0.0)
    }

    /// Sets a straight approach up: `previous` the point and height where
    /// it begins, `current` the touchdown point on the ground, ahead on
    /// the course flown (the heading when too slow to have one).
    fn plane_approach(&mut self, st: &State) {
        let (vn, ve) = (st.vel_ned_mps.x, st.vel_ned_mps.y);
        let course = if vn * vn + ve * ve > 1.0 {
            libm::atan2f(ve, vn)
        } else {
            st.att.to_euler().z
        };
        let ground = self.landing_ground_m();
        let start = [st.pos_ned_m.x, st.pos_ned_m.y];
        let td = touchdown_ne(&self.params.fw_lnd, start, course, st.altitude_m() - ground);
        let from = self.nav.point(SetpointKind::Position, st.pos_ned_m, st);
        let land = self
            .nav
            .point(SetpointKind::Land, Vec3::new(td[0], td[1], -ground), st);
        self.nav.triplet.current = from;
        self.nav.set_current(land);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Group as _;

    const P: FwLandParams = FwLandParams::DEFAULT;

    #[test]
    fn the_glide_slope_sinks_at_its_angle() {
        // 5 degrees at 12 m/s: about 1.05 m/s.
        let s = glide_sink_mps(&P, 12.0);
        assert!((s - 12.0 * 5f32.to_radians().sin()).abs() < 1e-4, "{s}");
        assert_eq!(glide_sink_mps(&P, f32::NAN), 0.0);
        assert_eq!(glide_sink_mps(&P, -3.0), 0.0);
    }

    #[test]
    fn the_flare_starts_higher_when_sinking_fast() {
        assert_eq!(flare_height_m(&P, 0.2), P.flalt_m);
        assert!((flare_height_m(&P, 3.0) - 3.0).abs() < 1e-6);
        assert_eq!(flare_height_m(&P, f32::NAN), P.flalt_m);
    }

    #[test]
    fn the_flare_aims_for_a_sink_that_falls_with_the_height() {
        // Started 1 m up sinking at 1 m/s: 1 s.
        let f = Flare::start(0.05, 1.0, 1.0);
        assert!((flare_sink_mps(&P, &f, 1.0) - 1.0).abs() < 1e-6);
        assert!((flare_sink_mps(&P, &f, 0.5) - 0.5).abs() < 1e-6);
        // Near the ground: FW_LND_FL_SINK.
        assert_eq!(flare_sink_mps(&P, &f, 0.1), P.fl_sink_mps);
        assert_eq!(flare_sink_mps(&P, &f, f32::NAN), P.fl_sink_mps);
        // A start with no sink or a NaN one still has a finite constant.
        assert!(Flare::start(0.0, 1.0, 0.0).tau_s.is_finite());
        assert!(Flare::start(f32::NAN, f32::NAN, f32::NAN).tau_s.is_finite());
    }

    #[test]
    fn the_flare_raises_the_nose_with_the_sink_and_lowers_it_in_a_climb() {
        let pitch0 = 4f32.to_radians();
        let f = Flare::start(pitch0, 1.0, 1.0);
        let hi = P.fl_pmax_deg.to_radians();
        // On its sink: the start's pitch.
        assert!((flare_pitch_rad(&P, &f, 1.0, -1.0) - pitch0).abs() < 1e-6);
        // Sinking faster: nose up, more with more sink.
        let a = flare_pitch_rad(&P, &f, 0.5, -0.8);
        let b = flare_pitch_rad(&P, &f, 0.5, -1.2);
        assert!(pitch0 < a && a < b && b <= hi, "{a} {b}");
        // Never past the highest, whatever the sink.
        assert_eq!(flare_pitch_rad(&P, &f, 0.5, -50.0), hi);
        // Climbing: below the start's pitch, no balloon.
        assert!(flare_pitch_rad(&P, &f, 1.0, 0.3) < pitch0);
        // A bad reading is not a reason to pull up.
        assert!(flare_pitch_rad(&P, &f, 1.0, f32::NAN) <= pitch0);
    }

    #[test]
    fn the_flare_goes_below_its_lowest_pitch_only_from_a_lower_start() {
        let lo = P.fl_pmin_deg.to_radians();
        let f = Flare::start(lo + 0.05, 1.0, 1.0);
        assert_eq!(flare_pitch_rad(&P, &f, 1.0, 5.0), lo);
        let low = Flare::start(lo - 0.05, 1.0, 1.0);
        assert!((flare_pitch_rad(&P, &low, 1.0, 5.0) - (lo - 0.05)).abs() < 1e-6);
    }

    #[test]
    fn the_touchdown_point_is_ahead_on_the_course_at_the_slope() {
        // 30 m up at 5 degrees: about 343 m east.
        let td = touchdown_ne(&P, [100.0, 0.0], core::f32::consts::FRAC_PI_2, 30.0);
        let d = 30.0 / 5f32.to_radians().tan();
        assert!(
            (td[0] - 100.0).abs() < 1e-2 && (td[1] - d).abs() < 1e-2,
            "{td:?}"
        );
        assert_eq!(touchdown_ne(&P, [1.0, 2.0], f32::NAN, 30.0), [1.0, 2.0]);
        assert_eq!(touchdown_ne(&P, [1.0, 2.0], 0.0, -1.0), [1.0, 2.0]);
    }

    #[test]
    fn the_slope_height_falls_along_the_leg_and_never_rises_above_the_entry() {
        let (from, to) = ([0.0, 0.0], [0.0, 300.0]);
        assert!((slope_height_m([0.0, 0.0], from, to, 30.0) - 30.0).abs() < 1e-4);
        assert!((slope_height_m([5.0, 150.0], from, to, 30.0) - 15.0).abs() < 1e-4);
        // Before the entry: the entry's height.
        assert!((slope_height_m([0.0, -100.0], from, to, 30.0) - 30.0).abs() < 1e-4);
        // Past the touchdown point: below the ground (the flare is first).
        assert!(slope_height_m([0.0, 320.0], from, to, 30.0) < 0.0);
        // Not a leg.
        assert_eq!(slope_height_m([0.0, 0.0], from, from, 30.0), 0.0);
    }
}
