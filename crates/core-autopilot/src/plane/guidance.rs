// SPDX-License-Identifier: BSD-3-Clause
//! The plane's lateral guidance (ADR-0060 section 3): a path, a straight
//! leg or a loiter circle, and the ground velocity give the bank to fly.
//!
//! The law is the shape of PX4's nonlinear path following guidance
//! (NPFG), written from its behaviour, not its code:
//!
//! - **The track error bound**: the ground speed times the time constant
//!   `NPFG_PERIOD · NPFG_DAMPING`. Off the path by that much or more, the
//!   plane flies straight at the path; on the path, along it; between,
//!   the look-ahead angle `π/2·(1 − e/bound)²` blends the two.
//! - **The bank**: the lateral acceleration that turns the ground velocity
//!   toward that bearing, `4π·NPFG_DAMPING / NPFG_PERIOD` times the
//!   velocity's cross product with the bearing (past 90° of error, the
//!   most), plus the acceleration the path's own curvature needs, faded in
//!   as the plane comes onto the path; the bank is `atan(a / g)` within
//!   `FW_R_LIM`.
//! - **The switch distance**: a third of the track error bound, the
//!   distance before a waypoint where the turn to the next leg must begin;
//!   the navigator's acceptance radius is at least that (PX4 takes the
//!   larger of it and `NAV_ACC_RAD`).
//!
//! **No wind estimate** (ADR-0052 D6): the velocity is the ground
//! velocity and the law steers the ground track, so the plane crabs into
//! a crosswind by itself; the curvature's term assumes still air, so a
//! circle in wind is held by the feedback alone (wider downwind, tighter
//! upwind, within a few metres in a light wind). A wind faster than the
//! plane is not detected. With a wind estimate later, the bearing is
//! turned into an airspeed heading (PX4's wind triangle) and the
//! curvature's term takes the air-relative speed.

use core::f32::consts::{FRAC_PI_2, PI};

/// Gravity, m/s².
const G_MPS2: f32 = 9.806_65;

/// Lowest ground speed the track error bound is scaled by, m/s: below it
/// the bound stays finite (PX4 bounds it the same way).
const MIN_SPEED_MPS: f32 = 1.0;

/// The fraction of the track error bound that is the switch distance
/// (PX4's default multiplier).
const SWITCH_FRACTION: f32 = 0.32;

/// The smallest effective radius of a curved path, m: no curvature past
/// it is asked for.
const MIN_RADIUS_M: f32 = 0.5;

/// A leg shorter than this is no leg: the plane flies at its end, m.
const MIN_LEG_M: f32 = 1.0;

/// The guidance's tuning.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Gains {
    /// The law's period, s (`NPFG_PERIOD`).
    pub period_s: f32,
    /// The law's damping ratio (`NPFG_DAMPING`).
    pub damping: f32,
    /// The largest bank, rad (`FW_R_LIM`).
    pub r_lim_rad: f32,
}

/// What the guidance asks for in one step.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Command {
    /// The bank, rad, right wing down positive.
    pub roll_rad: f32,
    /// The distance before a waypoint where the turn to the next leg
    /// begins, m.
    pub switch_m: f32,
}

/// A path at the closest point to the plane: its unit tangent (north,
/// east), the signed track error (m, positive when the plane is right of
/// the path) and the signed curvature (1/m, positive turning right).
#[derive(Clone, Copy, Debug)]
struct OnPath {
    tangent: [f32; 2],
    error_m: f32,
    curvature: f32,
}

fn finite2(v: [f32; 2]) -> bool {
    v[0].is_finite() && v[1].is_finite()
}

fn norm(v: [f32; 2]) -> f32 {
    libm::sqrtf(v[0] * v[0] + v[1] * v[1])
}

fn dot(a: [f32; 2], b: [f32; 2]) -> f32 {
    a[0] * b[0] + a[1] * b[1]
}

/// `a × b` (north, east): positive when `b` is clockwise of `a`, seen
/// from above.
fn cross(a: [f32; 2], b: [f32; 2]) -> f32 {
    a[0] * b[1] - a[1] * b[0]
}

/// The right-hand normal of `t`: `t` turned 90° clockwise.
const fn right_of(t: [f32; 2]) -> [f32; 2] {
    [-t[1], t[0]]
}

/// A neutral command: wings level, no switch distance.
const LEVEL: Command = Command {
    roll_rad: 0.0,
    switch_m: 0.0,
};

/// The time constant of the law, s.
fn time_const(g: &Gains) -> f32 {
    g.period_s.max(1e-3) * g.damping.clamp(1e-3, 1.0)
}

/// The track error bound at `speed`, m.
fn error_bound(speed: f32, g: &Gains) -> f32 {
    let tc = time_const(g);
    if speed > MIN_SPEED_MPS {
        speed * tc
    } else {
        0.5 * tc * (speed * speed + MIN_SPEED_MPS)
    }
}

/// The bank that follows `path` at ground velocity `vel`.
fn follow(path: OnPath, vel: [f32; 2], g: &Gains) -> Command {
    if !(finite2(vel) && finite2(path.tangent) && path.error_m.is_finite()) {
        return LEVEL;
    }
    let speed = norm(vel);
    let bound = error_bound(speed, g);
    let e_n = (path.error_m.abs() / bound).min(1.0);
    let look = FRAC_PI_2 * (e_n - 1.0) * (e_n - 1.0);
    let (sl, cl) = (libm::sinf(look), libm::cosf(look));
    // Toward the path: against the side the plane is on.
    let n = right_of(path.tangent);
    let side = if path.error_m < 0.0 { -1.0 } else { 1.0 };
    let bearing = [
        cl * -side * n[0] + sl * path.tangent[0],
        cl * -side * n[1] + sl * path.tangent[1],
    ];
    let p_gain = 4.0 * PI * g.damping.clamp(1e-3, 1.0) / g.period_s.max(1e-3);
    let c = cross(vel, bearing);
    let feedback = if dot(vel, bearing) < 0.0 {
        // Past 90° of error: the most the law asks for, toward the side
        // the bearing is on.
        p_gain * speed.copysign(c)
    } else {
        p_gain * c
    };
    // The curvature at the plane's distance from the path, faded in as
    // the plane comes onto it.
    let k = path.curvature;
    let k_here = if k == 0.0 {
        0.0
    } else {
        k / (1.0 - k * path.error_m).max(k.abs() * MIN_RADIUS_M)
    };
    let along = dot(vel, path.tangent).max(0.0);
    let feed_forward = sl * sl * speed * along * k_here;
    let accel = feedback + feed_forward;
    let lim = g.r_lim_rad.abs();
    let roll = libm::atanf(accel / G_MPS2).clamp(-lim, lim);
    Command {
        roll_rad: if roll.is_finite() { roll } else { 0.0 },
        switch_m: SWITCH_FRACTION * bound,
    }
}

/// Follows the straight leg from `from` to `to` (north, east, m) at
/// ground velocity `vel` from `pos`. A leg shorter than a metre is flown
/// straight at `to`.
pub(crate) fn leg(
    pos: [f32; 2],
    vel: [f32; 2],
    from: [f32; 2],
    to: [f32; 2],
    g: &Gains,
) -> Command {
    if !(finite2(pos) && finite2(to)) {
        return LEVEL;
    }
    let d = [to[0] - from[0], to[1] - from[1]];
    let len = norm(d);
    // NaN length: not a leg.
    if !finite2(from) || len.partial_cmp(&MIN_LEG_M).is_none_or(|o| o.is_lt()) {
        return direct(pos, vel, to, g);
    }
    let tangent = [d[0] / len, d[1] / len];
    let rel = [pos[0] - from[0], pos[1] - from[1]];
    follow(
        OnPath {
            tangent,
            error_m: dot(rel, right_of(tangent)),
            curvature: 0.0,
        },
        vel,
        g,
    )
}

/// Flies straight at `to` from `pos`: the leg from where the plane is.
pub(crate) fn direct(pos: [f32; 2], vel: [f32; 2], to: [f32; 2], g: &Gains) -> Command {
    let d = [to[0] - pos[0], to[1] - pos[1]];
    let len = norm(d);
    if len.partial_cmp(&MIN_LEG_M).is_none_or(|o| o.is_lt()) {
        // On the point (or NaN): nothing to steer by.
        return LEVEL;
    }
    follow(
        OnPath {
            tangent: [d[0] / len, d[1] / len],
            error_m: 0.0,
            curvature: 0.0,
        },
        vel,
        g,
    )
}

/// Circles `centre` (north, east, m) at `radius_m` from `pos`: positive
/// clockwise seen from above, negative counter-clockwise (MAVLink's
/// sign). A radius under a metre is taken as a metre.
pub(crate) fn circle(
    pos: [f32; 2],
    vel: [f32; 2],
    centre: [f32; 2],
    radius_m: f32,
    g: &Gains,
) -> Command {
    if !(finite2(pos) && finite2(centre) && radius_m.is_finite()) {
        return LEVEL;
    }
    let dir = if radius_m < 0.0 { -1.0 } else { 1.0 };
    let r = radius_m.abs().max(MIN_LEG_M);
    let rel = [pos[0] - centre[0], pos[1] - centre[1]];
    let d = norm(rel);
    // The outward unit vector; at the centre, any (north).
    let out = if d > 1e-3 {
        [rel[0] / d, rel[1] / d]
    } else {
        [1.0, 0.0]
    };
    // Clockwise: the outward vector turned 90° clockwise.
    let tangent = [-dir * out[1], dir * out[0]];
    follow(
        OnPath {
            tangent,
            // Right of a clockwise path is inside the circle.
            error_m: dir * (r - d),
            curvature: dir / r,
        },
        vel,
        g,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: Gains = Gains {
        period_s: 10.0,
        damping: 0.7,
        r_lim_rad: 0.87,
    };

    #[test]
    fn on_a_leg_and_along_it_the_wings_stay_level() {
        let c = leg([50.0, 0.0], [15.0, 0.0], [0.0, 0.0], [200.0, 0.0], &G);
        assert!(c.roll_rad.abs() < 1e-4, "{c:?}");
    }

    #[test]
    fn right_of_a_leg_the_plane_banks_left_back_to_it() {
        // Flying north, 30 m east of a northbound leg.
        let c = leg([50.0, 30.0], [15.0, 0.0], [0.0, 0.0], [200.0, 0.0], &G);
        assert!(c.roll_rad < -0.05, "{c:?}");
        // And to the left of it, right.
        let c = leg([50.0, -30.0], [15.0, 0.0], [0.0, 0.0], [200.0, 0.0], &G);
        assert!(c.roll_rad > 0.05, "{c:?}");
    }

    #[test]
    fn flying_away_from_the_path_asks_for_the_most_bank() {
        // Flying south on a northbound leg.
        let c = leg([50.0, 1.0], [-15.0, 0.0], [0.0, 0.0], [200.0, 0.0], &G);
        assert!(c.roll_rad.abs() > 0.5, "{c:?}");
        assert!(c.roll_rad.abs() <= G.r_lim_rad + 1e-6, "{c:?}");
    }

    #[test]
    fn on_a_clockwise_circle_the_bank_is_that_of_the_turn() {
        // 80 m north of the centre, flying east at 15 m/s: clockwise.
        let c = circle([80.0, 0.0], [0.0, 15.0], [0.0, 0.0], 80.0, &G);
        let want = libm::atanf(15.0 * 15.0 / 80.0 / G_MPS2);
        assert!((c.roll_rad - want).abs() < 0.01, "{c:?} {want}");
        // Counter-clockwise: flying west there, the bank is to the left.
        let c = circle([80.0, 0.0], [0.0, -15.0], [0.0, 0.0], -80.0, &G);
        assert!((c.roll_rad + want).abs() < 0.01, "{c:?}");
    }

    #[test]
    fn far_from_a_circle_the_plane_flies_at_it() {
        // 500 m south of the centre, flying north: straight on.
        let c = circle([-500.0, 0.0], [15.0, 0.0], [0.0, 0.0], 80.0, &G);
        assert!(c.roll_rad.abs() < 0.02, "{c:?}");
    }

    #[test]
    fn the_switch_distance_is_a_third_of_the_error_bound() {
        let c = leg([0.0, 0.0], [15.0, 0.0], [0.0, 0.0], [200.0, 0.0], &G);
        assert!((c.switch_m - 0.32 * 15.0 * 7.0).abs() < 0.01, "{c:?}");
    }

    #[test]
    fn nan_inputs_keep_the_wings_level() {
        let n = f32::NAN;
        let c = leg([n, 0.0], [15.0, 0.0], [0.0, 0.0], [200.0, 0.0], &G);
        assert_eq!(c, LEVEL);
        let c = circle([0.0, 0.0], [n, n], [0.0, 0.0], 80.0, &G);
        assert_eq!(c, LEVEL);
        let c = circle([0.0, 0.0], [15.0, 0.0], [0.0, 0.0], n, &G);
        assert_eq!(c, LEVEL);
    }

    #[test]
    fn a_degenerate_leg_is_flown_straight_at_its_end() {
        let a = leg([0.0, 0.0], [15.0, 0.0], [100.0, 0.0], [100.0, 0.0], &G);
        let b = direct([0.0, 0.0], [15.0, 0.0], [100.0, 0.0], &G);
        assert_eq!(a, b);
        assert!(a.roll_rad.abs() < 1e-4);
    }
}
