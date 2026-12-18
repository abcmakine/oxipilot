// SPDX-License-Identifier: BSD-3-Clause
//! The plane's landed detection (ADR-0060 PN3), as PX4's fixed-wing land
//! detector (its behaviour and defaults, not its code): still for
//! [`TRIGGER`] is landed; any step that is not still is in the air at once.
//!
//! Still is: the ground speed under 0.7 of `LNDFW_VEL_XY_MAX` (PX4's
//! factor without an airspeed sensor), the climb rate within
//! `LNDFW_VEL_Z_MAX`, and, only when the ground velocity is not known,
//! no rotation (under [`ROT_MAX_RPS`], PX4's `LNDFW_ROT_MAX`). PX4
//! low-pass filters each value; here the time each must hold does that
//! (one timer, no filter state).
//!
//! Without a ground velocity a still reading keeps the verdict it has
//! (only a rotation or a climb says "in the air"): a plane gliding
//! straight in calm air has no rotation either, and landed in the air
//! would hand the estimator its ground hint. Such a plane is disarmed by
//! the pilot, as before PN3.
//!
//! A plane in the hand waiting for its throw is landed whatever it reads
//! (PX4 holds the landed state while it waits for the launch). Disarmed
//! is landed.

use core_types::{State, Timestamp};

use super::params::FwLandParams;
use crate::{Autopilot, Duration};

/// How long still must last to be landed (PX4's `LNDFW_TRIG_TIME`
/// default, 2 s; a constant here).
pub(crate) const TRIGGER: Duration = Duration::from_millis(2000);

/// The rotation still allows when the ground velocity is not known, rad/s
/// (PX4's `LNDFW_ROT_MAX`, 0.5 deg/s).
pub(crate) const ROT_MAX_RPS: f32 = 0.5 * core::f32::consts::PI / 180.0;

/// The share of `LNDFW_VEL_XY_MAX` a plane without an airspeed sensor may
/// move at and be still (PX4's).
const NO_AIRSPEED_SHARE: f32 = 0.7;

/// Whether `st` is still for a plane.
#[must_use]
pub(crate) fn still(st: &State, p: &FwLandParams) -> bool {
    let climb = st.climb_rate_mps();
    let level = climb.is_finite() && climb.abs() < p.vel_z_max_mps;
    if st.flags.horizontal_velocity_valid {
        let v_max = NO_AIRSPEED_SHARE * p.vel_xy_max_mps;
        let v2 = st.ground_speed_squared();
        level && v2.is_finite() && v2 < v_max * v_max
    } else {
        let w = st.gyro_rps;
        let w2 = w.x * w.x + w.y * w.y + w.z * w.z;
        level && w2.is_finite() && w2 < ROT_MAX_RPS * ROT_MAX_RPS
    }
}

impl Autopilot {
    /// One armed step of the plane's landed detection at `t`; `waiting`:
    /// the plane is in the hand waiting for its throw. The timer is the
    /// shared `landing_since` (the multirotor's touchdown timer, which a
    /// plane does not run).
    pub(crate) fn plane_landed(&mut self, t: Timestamp, st: &State, waiting: bool) {
        if waiting {
            self.landed = true;
            self.landing_since = None;
            return;
        }
        let still = still(st, &self.params.fw_lnd);
        let known = st.flags.horizontal_velocity_valid;
        (self.landed, self.landing_since) = next(self.landed, self.landing_since, t, still, known);
    }
}

/// The verdict after one step: `landed` and the time still began, from the
/// last ones, `still` at `t`, and whether the ground velocity is `known`.
#[must_use]
pub(crate) fn next(
    landed: bool,
    since: Option<Timestamp>,
    t: Timestamp,
    still: bool,
    known: bool,
) -> (bool, Option<Timestamp>) {
    if !still {
        return (false, None);
    }
    if landed || !known {
        return (landed, None);
    }
    let since = since.unwrap_or(t);
    if t >= since && t.duration_since(since) >= TRIGGER {
        (true, None)
    } else {
        (false, Some(since))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Group as _;
    use core_types::Vec3;

    const P: FwLandParams = FwLandParams::DEFAULT;

    fn state(v_n: f32, v_d: f32, gyro: f32, vel_valid: bool) -> State {
        let mut st = State {
            vel_ned_mps: Vec3::new(v_n, 0.0, v_d),
            gyro_rps: Vec3::new(gyro, 0.0, 0.0),
            ..State::default()
        };
        st.flags.horizontal_velocity_valid = vel_valid;
        st
    }

    #[test]
    fn slow_and_level_on_the_ground_is_still() {
        assert!(still(&state(0.0, 0.0, 0.0, true), &P));
        assert!(still(&state(3.0, 0.5, 2.0, true), &P));
    }

    #[test]
    fn flying_or_sinking_is_not_still() {
        // Cruise, a slow flight above 3.5 m/s, a sink.
        assert!(!still(&state(12.0, 0.0, 0.0, true), &P));
        assert!(!still(&state(4.0, 0.0, 0.0, true), &P));
        assert!(!still(&state(0.0, 1.5, 0.0, true), &P));
        // A NaN reading is not still.
        assert!(!still(&state(f32::NAN, 0.0, 0.0, true), &P));
        assert!(!still(&state(0.0, f32::NAN, 0.0, true), &P));
    }

    fn ms(v: u64) -> Timestamp {
        Timestamp::from_micros(v * 1000)
    }

    #[test]
    fn still_for_the_trigger_time_is_landed_and_one_moving_step_is_not() {
        let (mut landed, mut since) = (false, None);
        for k in 0..2000 {
            (landed, since) = next(landed, since, ms(k), true, true);
            assert!(!landed, "{k} ms");
        }
        (landed, since) = next(landed, since, ms(2000), true, true);
        assert!(landed);
        // One step that is not still: in the air at once.
        (landed, since) = next(landed, since, ms(2001), false, true);
        assert!(!landed && since.is_none());
        // A break in the stillness restarts the count.
        (landed, since) = next(landed, since, ms(3000), true, true);
        (landed, since) = next(landed, since, ms(4000), false, true);
        (landed, _) = next(landed, since, ms(5500), true, true);
        assert!(!landed);
    }

    #[test]
    fn without_a_ground_velocity_still_keeps_the_verdict() {
        // A straight glide in calm air does not become landed.
        let (mut landed, mut since) = (false, None);
        for k in 0..5000 {
            (landed, since) = next(landed, since, ms(k), true, false);
        }
        assert!(!landed);
        // Landed stays landed; a rotation lifts it.
        assert_eq!(next(true, None, ms(0), true, false), (true, None));
        assert_eq!(next(true, None, ms(0), false, false), (false, None));
    }

    #[test]
    fn without_a_ground_velocity_rotation_decides() {
        assert!(still(&state(30.0, 0.0, 0.0, false), &P));
        assert!(!still(&state(0.0, 0.0, 0.05, false), &P));
        assert!(!still(&state(0.0, 0.0, f32::NAN, false), &P));
    }
}
