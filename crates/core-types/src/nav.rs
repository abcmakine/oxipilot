// SPDX-License-Identifier: BSD-3-Clause
//! The navigator's output and a vehicle class's navigation profile
//! (ADR-0056 sections 3 and 4).
//!
//! The navigator tells a class where to be as a triplet of set points,
//! previous, current and next, as PX4's `position_setpoint_triplet`. Each
//! point is carried in both frames: local NED (what a class controls on)
//! and global (what the log, the telemetry and a long leg read without
//! `f32` loss). A class says how it navigates with a [`NavProfile`]; the
//! navigator never branches on the class.

use crate::geo::LocalOrigin;
use crate::state::State;
use crate::vec::Vec3;

/// What a set point asks of the class (PX4's set-point types without its
/// velocity type).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SetpointKind {
    /// Go to the point.
    Position,
    /// Stay at the point: hold it, or circle it at `loiter_radius_m`.
    Loiter,
    /// Climb from the ground to the point's height.
    Takeoff,
    /// Descend at the point to the ground; the height is not a target.
    Land,
    /// On the ground, nothing to do.
    Idle,
}

/// One set point of the triplet.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Setpoint {
    /// False: no target (the class does its own safe thing).
    pub valid: bool,
    /// What the class does at the point.
    pub kind: SetpointKind,
    /// False: "here", the point where the vehicle comes to rest (the
    /// class takes its own stop point).
    pub xy_valid: bool,
    /// Local NED, the estimator's origin, m (z down).
    pub pos_ned_m: Vec3,
    /// The same point, global latitude, 1e-7 degree (0 with longitude 0:
    /// not known, no origin).
    pub lat_1e7: i32,
    /// Global longitude, 1e-7 degree.
    pub lon_1e7: i32,
    /// Height on the origin's scale (the estimator's origin height plus
    /// the local height), mm.
    pub alt_amsl_mm: i32,
    /// Heading to hold, rad; NaN: the class chooses.
    pub yaw_rad: f32,
    /// Horizontal distance that counts as arrived, m.
    pub accept_radius_m: f32,
    /// Vertical distance that counts as arrived, m.
    pub alt_accept_m: f32,
    /// Loiter circle radius, m; negative: counter-clockwise (MAVLink's
    /// sign); 0: hold the point (a class that can stop).
    pub loiter_radius_m: f32,
    /// Ground speed wanted on the leg, m/s; NaN: the class's default.
    pub cruise_mps: f32,
}

impl Setpoint {
    /// No target.
    pub const INVALID: Self = Self {
        valid: false,
        kind: SetpointKind::Idle,
        xy_valid: false,
        pos_ned_m: Vec3::ZERO,
        lat_1e7: 0,
        lon_1e7: 0,
        alt_amsl_mm: 0,
        yaw_rad: f32::NAN,
        accept_radius_m: f32::NAN,
        alt_accept_m: f32::NAN,
        loiter_radius_m: 0.0,
        cruise_mps: f32::NAN,
    };

    /// A valid set point of `kind` at the local point `pos_ned_m`; its
    /// global point is converted with `origin` (none, or a point that is
    /// not finite: not known, zero). Radii and speed are the caller's.
    #[must_use]
    pub fn at_local(kind: SetpointKind, pos_ned_m: Vec3, origin: Option<LocalOrigin>) -> Self {
        let (lat_1e7, lon_1e7, alt_amsl_mm) = origin
            .and_then(|o| o.to_global(pos_ned_m))
            .unwrap_or((0, 0, 0));
        Self {
            valid: true,
            kind,
            xy_valid: true,
            pos_ned_m,
            lat_1e7,
            lon_1e7,
            alt_amsl_mm,
            ..Self::INVALID
        }
    }

    /// The point's height (up), m: the local z negated.
    #[must_use]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned_m.z
    }

    /// An estimator reset moved the estimate by `d` (NED, m): the local
    /// point moves with it (the class keeps the same place under the new
    /// estimate); the global point is a place and does not move. Only the
    /// axes asked for move (`xy`, `z`).
    pub fn follow_reset(&mut self, d: Vec3, xy: bool, z: bool) {
        if xy {
            self.pos_ned_m.x += d.x;
            self.pos_ned_m.y += d.y;
        }
        if z {
            self.pos_ned_m.z += d.z;
        }
    }
}

/// The navigator's output: the leg's start, the target, the one after.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SetpointTriplet {
    /// Where the leg to `current` starts (the target before), if any.
    pub previous: Setpoint,
    /// The target now.
    pub current: Setpoint,
    /// The target after `current`, if known.
    pub next: Setpoint,
}

impl SetpointTriplet {
    /// No targets.
    pub const NONE: Self = Self {
        previous: Setpoint::INVALID,
        current: Setpoint::INVALID,
        next: Setpoint::INVALID,
    };
}

/// How a Return ends for a class.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum ReturnEnd {
    /// It descends over home and lands.
    Land,
    /// It circles over home.
    Loiter,
}

/// What differs between vehicle classes for the navigator (ADR-0056
/// section 4): a class gives one, the navigator reads it and never the
/// class itself.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NavProfile {
    /// The class can stop and hover in place.
    pub can_hold_point: bool,
    /// The class lands vertically, where it is.
    pub lands_in_place: bool,
    /// Default horizontal acceptance radius, m (an item that gives one
    /// keeps its own).
    pub accept_radius_m: f32,
    /// Vertical acceptance, m.
    pub alt_accept_m: f32,
    /// The smallest loiter radius, m (0: holds a point).
    pub loiter_radius_min_m: f32,
    /// How its Return ends.
    pub return_end: ReturnEnd,
    /// Return has arrived over home within this distance, m ...
    pub return_arrive_radius_m: f32,
    /// ... and under this ground speed, m/s.
    pub return_arrive_speed_mps: f32,
}

/// The estimator's local origin, or none while it has none (latitude and
/// longitude both zero, as `State` gives it).
#[must_use]
pub fn estimator_origin(st: &State) -> Option<LocalOrigin> {
    if st.origin_lat_1e7 == 0 && st.origin_lon_1e7 == 0 {
        None
    } else {
        Some(LocalOrigin::new(
            st.origin_lat_1e7,
            st.origin_lon_1e7,
            st.origin_alt_mm,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_set_point_without_an_origin_has_no_global_point() {
        let s = Setpoint::at_local(SetpointKind::Loiter, Vec3::new(3.0, 4.0, -5.0), None);
        assert!(s.valid && s.xy_valid);
        assert_eq!((s.lat_1e7, s.lon_1e7, s.alt_amsl_mm), (0, 0, 0));
        assert_eq!(s.altitude_m(), 5.0);
    }

    #[test]
    fn a_reset_moves_the_local_point_and_not_the_global_one() {
        let o = LocalOrigin::new(410_000_000, 290_000_000, 100_000);
        let mut s = Setpoint::at_local(SetpointKind::Land, Vec3::new(10.0, -2.0, -8.0), Some(o));
        let global = (s.lat_1e7, s.lon_1e7, s.alt_amsl_mm);
        s.follow_reset(Vec3::new(1.5, -0.5, 0.25), true, true);
        assert_eq!(s.pos_ned_m, Vec3::new(11.5, -2.5, -7.75));
        assert_eq!((s.lat_1e7, s.lon_1e7, s.alt_amsl_mm), global);
    }

    #[test]
    fn a_reset_moves_only_the_axes_asked_for() {
        let mut s = Setpoint::at_local(SetpointKind::Position, Vec3::new(1.0, 2.0, -3.0), None);
        s.follow_reset(Vec3::new(1.0, 1.0, 1.0), true, false);
        assert_eq!(s.pos_ned_m, Vec3::new(2.0, 3.0, -3.0));
    }

    #[test]
    fn no_origin_is_latitude_and_longitude_zero() {
        let mut st = State::default();
        assert!(estimator_origin(&st).is_none());
        st.origin_lat_1e7 = 410_000_000;
        assert!(estimator_origin(&st).is_some());
    }
}
