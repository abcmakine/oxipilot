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
//!   the motor off, the pitch from the sink rate within `FW_LND_FL_PMIN`
//!   .. `FW_LND_FL_PMAX` ([`flare_pitch_rad`]), the track kept. PX4 ramps
//!   its limits in over `FW_LND_FL_TIME`; here the attitude loop's time
//!   constant is the ramp.
//!
//! The ground is home's height: a plane has no terrain or distance sensor
//! here, and home is where it was armed (for a hand launch, the hand's
//! height, so the flare starts that much higher; PX4 takes the landing
//! point's height the same way).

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

/// How much the flare raises the nose per m/s of sink above
/// `FW_LND_FL_SINK`, rad per m/s.
const FLARE_PITCH_PER_MPS: f32 = 0.15;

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

/// The flare's pitch at the climb rate `climb_mps` (up positive), rad:
/// `FW_LND_FL_PMIN` at `FW_LND_FL_SINK` or less, raised with the sink
/// beyond it, at most `FW_LND_FL_PMAX`. A NaN climb rate is taken as the
/// target (the lowest pitch: no stall from a bad reading).
#[must_use]
pub(crate) fn flare_pitch_rad(p: &FwLandParams, climb_mps: f32) -> f32 {
    let (lo, hi) = (
        p.fl_pmin_deg.to_radians(),
        p.fl_pmax_deg.to_radians().max(p.fl_pmin_deg.to_radians()),
    );
    let excess = if climb_mps.is_finite() {
        (-climb_mps - p.fl_sink_mps).max(0.0)
    } else {
        0.0
    };
    (lo + FLARE_PITCH_PER_MPS * excess).clamp(lo, hi)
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
        let home = self.nav.home_alt_m;
        let height = st.altitude_m() - home;
        let (cur, prev) = (self.nav.triplet.current, self.nav.triplet.previous);
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let to = [cur.pos_ned_m.x, cur.pos_ned_m.y];
        let from = [prev.pos_ned_m.x, prev.pos_ned_m.y];
        let on_leg = straight && prev.valid;
        let c = if on_leg {
            guidance::leg(pos, vel, from, to, g)
        } else {
            let r = if cur.loiter_radius_m.abs() > 0.0 {
                cur.loiter_radius_m
            } else {
                self.params.fw_nav.loiter_rad_m
            };
            guidance::circle(pos, vel, to, r, g)
        };
        let sink = -st.climb_rate_mps();
        if self.plane.land == Phase::Approach && height < flare_height_m(&p, sink) {
            self.plane.land = Phase::Flare;
        }
        if self.plane.land == Phase::Flare {
            return Demand {
                roll_rad: c.roll_rad,
                alt_m: st.altitude_m(),
                vertical: Vertical::Flare,
            };
        }
        let alt_m = if on_leg {
            // On the slope, or level until it meets it (never a climb).
            let entry = prev.altitude_m() - home;
            home + slope_height_m(pos, from, to, entry).min(height)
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

    /// Sets a straight approach up: `previous` the point and height where
    /// it begins, `current` the touchdown point at home's height, ahead on
    /// the course flown (the heading when too slow to have one).
    fn plane_approach(&mut self, st: &State) {
        let (vn, ve) = (st.vel_ned_mps.x, st.vel_ned_mps.y);
        let course = if vn * vn + ve * ve > 1.0 {
            libm::atan2f(ve, vn)
        } else {
            st.att.to_euler().z
        };
        let home = self.nav.home_alt_m;
        let start = [st.pos_ned_m.x, st.pos_ned_m.y];
        let td = touchdown_ne(&self.params.fw_lnd, start, course, st.altitude_m() - home);
        let from = self.nav.point(SetpointKind::Position, st.pos_ned_m, st);
        let land = self
            .nav
            .point(SetpointKind::Land, Vec3::new(td[0], td[1], -home), st);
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
    fn the_flare_raises_the_nose_with_the_sink_within_its_limits() {
        let lo = P.fl_pmin_deg.to_radians();
        let hi = P.fl_pmax_deg.to_radians();
        // At the target sink or climbing: the lowest flare pitch.
        assert_eq!(flare_pitch_rad(&P, -P.fl_sink_mps), lo);
        assert_eq!(flare_pitch_rad(&P, 1.0), lo);
        // Sinking faster: nose up, more with more sink.
        let a = flare_pitch_rad(&P, -0.8);
        let b = flare_pitch_rad(&P, -1.2);
        assert!(lo < a && a < b && b <= hi, "{a} {b}");
        // Never past the highest, whatever the sink.
        assert_eq!(flare_pitch_rad(&P, -50.0), hi);
        // A bad reading is not a reason to pull up.
        assert_eq!(flare_pitch_rad(&P, f32::NAN), lo);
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
