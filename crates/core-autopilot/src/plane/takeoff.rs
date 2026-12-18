// SPDX-License-Identifier: BSD-3-Clause
//! The plane's take-off (ADR-0060 PN2): a hand or catapult launch, no
//! runway, as PX4's fixed-wing take-off with launch detection (its
//! behaviour and defaults, not its code).
//!
//! - **In the hand** (Takeoff mode, or a mission's take-off item, armed
//!   on the ground): the motor waits for the throw whatever
//!   `FW_LAUN_DETCN_ON` says ([`super::launch`]); the wings are held
//!   level and the nose at `FW_TKO_PITCH_MIN`.
//! - **The climb-out**: from the throw, the plane holds the line through
//!   the take-off point along its heading at the throw (PX4 takes the
//!   yaw at the launch), at `FW_THR_MAX`, the pitch at least
//!   `FW_TKO_PITCH_MIN`, AltHold's climb towards [`CLEARANCE_BUFFER_M`]
//!   above the take-off height so that it climbs through it. The bank is
//!   limited near the ground: none at the launch height, all of
//!   `FW_R_LIM` from [`LAUNCH_CLEAR_M`] above it (PX4's wing-tip guard).
//! - **At the height** the take-off is done as the shared navigator
//!   decides (half a metre under it): Takeoff becomes Hold circling the
//!   point reached, a mission goes on to its next item.

use core_math::QuatExt as _;
use core_types::State;

use super::guidance;
use super::nav::{Demand, Vertical};
use crate::Autopilot;

/// How far above the take-off height the climb-out aims, m, so that it
/// climbs through it rather than creeping up to it (PX4's clearance
/// altitude buffer, 10 m).
pub(crate) const CLEARANCE_BUFFER_M: f32 = 10.0;

/// The height above the launch at which the climb-out may bank by all of
/// `FW_R_LIM`, m (PX4's `FW_LAUN_CLR_ALT` default, 5 m; a constant here).
pub(crate) const LAUNCH_CLEAR_M: f32 = 5.0;

/// The length of the line the climb-out follows, m: the leg's far end.
const LINE_M: f32 = 1000.0;

/// The far end of the climb-out's line from `from` (north, east, m) along
/// `course_rad` (from north, clockwise). A non-finite course gives `from`
/// (no line: the guidance flies at the point).
#[must_use]
pub(crate) fn line_end(from: [f32; 2], course_rad: f32) -> [f32; 2] {
    if !course_rad.is_finite() {
        return from;
    }
    [
        from[0] + LINE_M * libm::cosf(course_rad),
        from[1] + LINE_M * libm::sinf(course_rad),
    ]
}

/// The bank allowed at `height_m` above the launch, rad: none on the
/// ground, rising to `r_lim_rad` at [`LAUNCH_CLEAR_M`]. A NaN height is
/// taken as on the ground.
#[must_use]
pub(crate) fn roll_limit_rad(height_m: f32, r_lim_rad: f32) -> f32 {
    let k = if height_m.is_finite() {
        (height_m / LAUNCH_CLEAR_M).clamp(0.0, 1.0)
    } else {
        0.0
    };
    k * r_lim_rad.abs()
}

impl Autopilot {
    /// One step of a take-off whose set point is the triplet's `current`
    /// (Takeoff mode, a mission's take-off item): in the hand, the launch
    /// attitude; from the throw, the climb-out along the line from the
    /// take-off point on the heading at the throw.
    pub(crate) fn plane_takeoff(&mut self, st: &State, g: &guidance::Gains) -> Demand {
        let cur = self.nav.triplet.current;
        if self.plane.launch.waiting() {
            self.plane.tko_course_rad = f32::NAN;
            return Demand {
                roll_rad: 0.0,
                alt_m: cur.altitude_m(),
                vertical: Vertical::Launch,
            };
        }
        if !self.plane.tko_course_rad.is_finite() {
            // The heading at the throw (or where an in-air take-off began).
            self.plane.tko_course_rad = st.att.to_euler().z;
        }
        let from = [cur.pos_ned_m.x, cur.pos_ned_m.y];
        let to = line_end(from, self.plane.tko_course_rad);
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let c = guidance::leg(pos, vel, from, to, g);
        let lim = roll_limit_rad(st.altitude_m() - self.nav.home_alt_m, g.r_lim_rad);
        Demand {
            roll_rad: c.roll_rad.clamp(-lim, lim),
            alt_m: cur.altitude_m() + CLEARANCE_BUFFER_M,
            vertical: Vertical::Climbout,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_line_runs_along_the_heading_at_the_throw() {
        let e = line_end([10.0, -5.0], core::f32::consts::FRAC_PI_2);
        assert!(
            (e[0] - 10.0).abs() < 1e-3 && (e[1] - 995.0).abs() < 1e-3,
            "{e:?}"
        );
        let n = line_end([0.0, 0.0], 0.0);
        assert!((n[0] - LINE_M).abs() < 1e-3 && n[1].abs() < 1e-3);
        assert_eq!(line_end([1.0, 2.0], f32::NAN), [1.0, 2.0]);
    }

    #[test]
    fn the_bank_opens_with_the_height_above_the_launch() {
        let lim = 45f32.to_radians();
        assert_eq!(roll_limit_rad(0.0, lim), 0.0);
        assert_eq!(roll_limit_rad(-1.0, lim), 0.0);
        assert!((roll_limit_rad(2.5, lim) - 0.5 * lim).abs() < 1e-6);
        assert_eq!(roll_limit_rad(20.0, lim), lim);
        assert_eq!(roll_limit_rad(f32::NAN, lim), 0.0);
    }
}
