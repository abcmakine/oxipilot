// SPDX-License-Identifier: BSD-3-Clause
//! The multirotor and the navigator (ADR-0056 sections 4 and 5): its
//! navigation profile, and how it takes the triplet's `current` as the
//! target of its position controller in Mission, Return, Land and the
//! failsafe's hold and landing.
//!
//! The position controller tracks its own target, `pos_sp_ne` and
//! `alt_sp` (PositionHold and the pilot modes write it directly). In the
//! navigator's modes the multirotor takes `current` into it when the
//! navigator sets a new point, as PX4's flight task takes the triplet
//! when it changes; its own adjustments in between (a stick nudge, the
//! brake to a stop point, a suspected touchdown) stand until the next
//! point. `previous` and `next` are not read until NV5.

use crate::*;
use core_types::nav::{NavProfile, ReturnEnd};

/// The multirotor's navigation profile: it holds a point and lands where
/// it is; today's numbers (`core-mission`'s default acceptance radius,
/// 1 m of height, Return's arrival within `RTL_ARRIVE_RADIUS_M` under
/// `RTL_ARRIVE_SPEED_MPS`).
pub(crate) const NAV_PROFILE: NavProfile = NavProfile {
    can_hold_point: true,
    lands_in_place: true,
    accept_radius_m: core_mission::DEFAULT_ACCEPT_RADIUS_M,
    alt_accept_m: 1.0,
    loiter_radius_min_m: 0.0,
    return_end: ReturnEnd::Land,
    return_arrive_radius_m: RTL_ARRIVE_RADIUS_M,
    return_arrive_speed_mps: RTL_ARRIVE_SPEED_MPS,
};

impl Autopilot {
    /// Takes the navigator's `current` point as the position target:
    /// horizontally when it has a point, and its height. An invalid set
    /// point leaves the target as it is.
    pub(crate) fn follow_current(&mut self) {
        let c = self.nav.triplet.current;
        if !c.valid {
            return;
        }
        if c.xy_valid {
            self.pos_sp_ne = [c.pos_ned_m.x, c.pos_ned_m.y];
        }
        self.alt_sp = c.altitude_m();
    }

    /// Takes only the horizontal point of `current` (Return's cruise to
    /// home keeps the climb's height).
    pub(crate) fn follow_current_xy(&mut self) {
        let c = self.nav.triplet.current;
        if c.valid && c.xy_valid {
            self.pos_sp_ne = [c.pos_ned_m.x, c.pos_ned_m.y];
        }
    }
}
