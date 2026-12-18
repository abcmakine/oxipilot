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
//! - **The circle's trim** ([`CircleTrim`]): the curvature's term assumes
//!   a coordinated turn, `g·tan(bank)`; an airframe that turns tighter or
//!   wider than that for its bank would hold its circle a few metres
//!   inside or outside, where the proportional term balances the
//!   difference (finding 007 of the PX4 comparison: 2.3 m inside an 80 m
//!   circle). A slow integrator of the circle's error, run only on the
//!   circle and flying along it, adds the lateral acceleration that
//!   difference needs, within [`TRIM_FRACTION`] of the turn's own. Its
//!   time constant is `NPFG_PERIOD`, so it is slower than the law it
//!   trims; it starts at zero on each new circle (centre, radius or mode).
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

/// The most the circle's trim adds or takes away, as a fraction of the
/// lateral acceleration of the turn (`v²/r`): an airframe that turns
/// half again as tight or wide as its bank says is past what it trims.
const TRIM_FRACTION: f32 = 0.5;

/// The circle's trim integrates only this close to the circle, as a
/// fraction of the track error bound (about 11 m at 16 m/s): on the way
/// in, the error is the approach's, not the airframe's.
const TRIM_NEAR: f32 = 0.1;

/// The circle's trim integrates only while the ground velocity is at
/// least this fraction along the circle (within about 25 degrees).
const TRIM_ALONG: f32 = 0.9;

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

/// The circle's trim (see the module's notes), kept between steps: the
/// circle it was learnt on and the lateral acceleration it adds, m/s²,
/// right positive.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct CircleTrim {
    /// The circle: centre north, east (m), signed radius (m) and a key
    /// of what flies it (the mode); a different one starts from zero.
    key: [f32; 4],
    /// The lateral acceleration it adds, m/s², right positive.
    accel_mps2: f32,
}

impl CircleTrim {
    /// No circle, nothing learnt.
    pub(crate) const fn new() -> Self {
        Self {
            key: [f32::NAN; 4],
            accel_mps2: 0.0,
        }
    }

    /// Forgets the circle: the next starts from zero.
    pub(crate) fn reset(&mut self) {
        *self = Self::new();
    }

    /// The trim's lateral acceleration, m/s², right positive.
    #[cfg(test)]
    pub(crate) const fn accel_mps2(&self) -> f32 {
        self.accel_mps2
    }
}

/// The circle's trim in one step: the trim, a key of what flies the
/// circle (another key starts it from zero) and the step, s.
pub(crate) struct TrimStep<'a> {
    /// The trim, kept between steps.
    pub trim: &'a mut CircleTrim,
    /// What flies the circle (the mode, as a number).
    pub key: f32,
    /// The step, s.
    pub dt_s: f32,
}

impl Default for CircleTrim {
    fn default() -> Self {
        Self::new()
    }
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

/// The bank that follows `path` at ground velocity `vel`, with the
/// lateral acceleration `trim_mps2` (right positive) added on the path
/// (faded in as the curvature's term is).
fn follow(path: OnPath, vel: [f32; 2], g: &Gains, trim_mps2: f32) -> Command {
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
    let trim = if trim_mps2.is_finite() {
        trim_mps2
    } else {
        0.0
    };
    let feed_forward = sl * sl * (speed * along * k_here + trim);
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
        0.0,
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
        0.0,
    )
}

/// Circles `centre` (north, east, m) at `radius_m` from `pos`: positive
/// clockwise seen from above, negative counter-clockwise (MAVLink's
/// sign). A radius under a metre is taken as a metre. `step` carries the
/// circle's trim, learnt on this circle (another centre, radius or key
/// starts it from zero).
pub(crate) fn circle(
    pos: [f32; 2],
    vel: [f32; 2],
    centre: [f32; 2],
    radius_m: f32,
    g: &Gains,
    step: TrimStep<'_>,
) -> Command {
    let TrimStep { trim, key, dt_s } = step;
    if !(finite2(pos) && finite2(centre) && radius_m.is_finite()) {
        trim.reset();
        return LEVEL;
    }
    let k = [centre[0], centre[1], radius_m, key];
    // Bitwise: the empty trim's NaN key matches no circle.
    if trim.key.map(f32::to_bits) != k.map(f32::to_bits) {
        *trim = CircleTrim {
            key: k,
            accel_mps2: 0.0,
        };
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
    // Right of a clockwise path is inside the circle.
    let error_m = dir * (r - d);
    learn_trim(trim, error_m, tangent, vel, r, g, dt_s);
    follow(
        OnPath {
            tangent,
            error_m,
            curvature: dir / r,
        },
        vel,
        g,
        trim.accel_mps2,
    )
}

/// One step of the circle's trim: near the circle and flying along it,
/// the error (right of the path positive) moves the trim against it at
/// `4π²/T³` (the law's stiffness `4π²/T²` over the time constant `T`,
/// `NPFG_PERIOD`), within [`TRIM_FRACTION`] of the turn's acceleration.
fn learn_trim(
    trim: &mut CircleTrim,
    error_m: f32,
    tangent: [f32; 2],
    vel: [f32; 2],
    radius_m: f32,
    g: &Gains,
    dt_s: f32,
) {
    let speed = norm(vel);
    if !(finite2(vel) && error_m.is_finite() && dt_s.is_finite() && dt_s > 0.0) {
        return;
    }
    let near = error_m.abs() < TRIM_NEAR * error_bound(speed, g);
    let along = speed > MIN_SPEED_MPS && dot(vel, tangent) >= TRIM_ALONG * speed;
    let lim = TRIM_FRACTION * speed * speed / radius_m.max(MIN_LEG_M);
    if near && along {
        let t = g.period_s.max(1e-3);
        let ki = 4.0 * PI * PI / (t * t * t);
        trim.accel_mps2 -= ki * error_m * dt_s;
    }
    let a = trim.accel_mps2.clamp(-lim, lim);
    trim.accel_mps2 = if a.is_finite() { a } else { 0.0 };
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: Gains = Gains {
        period_s: 10.0,
        damping: 0.7,
        r_lim_rad: 0.87,
    };

    /// A circle with a fresh trim that learns nothing.
    fn circ(pos: [f32; 2], vel: [f32; 2], c: [f32; 2], r: f32, g: &Gains) -> Command {
        let mut trim = CircleTrim::new();
        let step = TrimStep {
            trim: &mut trim,
            key: 0.0,
            dt_s: 0.0,
        };
        circle(pos, vel, c, r, g, step)
    }

    /// `n` steps of 0.01 s on the clockwise 80 m circle around the
    /// origin, `inside_m` inside it, flying along it at 15 m/s.
    fn learn(trim: &mut CircleTrim, inside_m: f32, key: f32, n: usize) -> Command {
        let mut c = LEVEL;
        for _ in 0..n {
            let step = TrimStep {
                trim: &mut *trim,
                key,
                dt_s: 0.01,
            };
            c = circle(
                [80.0 - inside_m, 0.0],
                [0.0, 15.0],
                [0.0, 0.0],
                80.0,
                &G,
                step,
            );
        }
        c
    }

    #[test]
    fn a_steady_error_inside_the_circle_trims_the_turn_wider() {
        let mut trim = CircleTrim::new();
        let first = learn(&mut trim, 2.0, 0.0, 1);
        let later = learn(&mut trim, 2.0, 0.0, 1000);
        // Inside a clockwise circle: less right bank as the trim grows.
        assert!(trim.accel_mps2() < -0.1, "{trim:?}");
        assert!(later.roll_rad < first.roll_rad, "{first:?} {later:?}");
        // Outside, the other way.
        let mut out = CircleTrim::new();
        learn(&mut out, -2.0, 0.0, 1000);
        assert!(out.accel_mps2() > 0.1, "{out:?}");
    }

    #[test]
    fn the_trim_is_bounded_by_half_the_turn() {
        let mut trim = CircleTrim::new();
        learn(&mut trim, 5.0, 0.0, 100_000);
        let lim = TRIM_FRACTION * 15.0 * 15.0 / 80.0;
        assert!((trim.accel_mps2() + lim).abs() < 1e-4, "{trim:?}");
    }

    #[test]
    fn far_from_the_circle_or_across_it_the_trim_learns_nothing() {
        let mut trim = CircleTrim::new();
        learn(&mut trim, 40.0, 0.0, 1000);
        assert_eq!(trim.accel_mps2(), 0.0);
        // On it but flying at the centre.
        let step = TrimStep {
            trim: &mut trim,
            key: 0.0,
            dt_s: 0.01,
        };
        circle([78.0, 0.0], [-15.0, 0.0], [0.0, 0.0], 80.0, &G, step);
        assert_eq!(trim.accel_mps2(), 0.0);
    }

    #[test]
    fn a_new_circle_or_mode_starts_the_trim_from_zero() {
        let mut trim = CircleTrim::new();
        learn(&mut trim, 2.0, 0.0, 1000);
        assert!(trim.accel_mps2() != 0.0);
        learn(&mut trim, 2.0, 1.0, 1);
        assert!(trim.accel_mps2().abs() < 0.01, "{trim:?}");
        learn(&mut trim, 2.0, 1.0, 1000);
        let step = TrimStep {
            trim: &mut trim,
            key: 1.0,
            dt_s: 0.0,
        };
        circle([0.0, 0.0], [0.0, 15.0], [10.0, 0.0], 80.0, &G, step);
        assert_eq!(trim.accel_mps2(), 0.0);
    }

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
        let c = circ([80.0, 0.0], [0.0, 15.0], [0.0, 0.0], 80.0, &G);
        let want = libm::atanf(15.0 * 15.0 / 80.0 / G_MPS2);
        assert!((c.roll_rad - want).abs() < 0.01, "{c:?} {want}");
        // Counter-clockwise: flying west there, the bank is to the left.
        let c = circ([80.0, 0.0], [0.0, -15.0], [0.0, 0.0], -80.0, &G);
        assert!((c.roll_rad + want).abs() < 0.01, "{c:?}");
    }

    #[test]
    fn far_from_a_circle_the_plane_flies_at_it() {
        // 500 m south of the centre, flying north: straight on.
        let c = circ([-500.0, 0.0], [15.0, 0.0], [0.0, 0.0], 80.0, &G);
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
        let c = circ([0.0, 0.0], [n, n], [0.0, 0.0], 80.0, &G);
        assert_eq!(c, LEVEL);
        let c = circ([0.0, 0.0], [15.0, 0.0], [0.0, 0.0], n, &G);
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
