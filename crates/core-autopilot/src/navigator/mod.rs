// SPDX-License-Identifier: BSD-3-Clause
//! The vehicle-independent navigator (ADR-0056): where the vehicle should
//! be in the automatic modes. It owns home, the execution of the mission,
//! Return's phases and their targets (with its progress check's
//! measurement), and the point of a Land or a failsafe hold.
//!
//! It does not own the mode: commands, the RC switch, the failsafe and
//! the fence choose it, as before. The navigator is told what to do and
//! reports what happened (an item asks for Return, a waypoint has no
//! target, the mission is finished, Return is stalled); the `Autopilot`
//! turns the reports into events and mode changes, as PX4's commander
//! does with its navigator's results.
//!
//! Its output is the set-point triplet (ADR-0056 section 3, NV2):
//! previous, current and next, in `core_types::nav`. The class takes
//! `current` as its target when the navigator sets a new point
//! (`multirotor/navigation.rs`). What differs between classes reaches it
//! as a `NavProfile`, never as a branch on the class.

mod home;
mod land;
mod loiter;
mod mission;
mod reposition;
mod rtl;
mod takeoff;
#[cfg(test)]
mod tests;

pub(crate) use mission::ItemStart;
pub(crate) use reposition::GuidedTarget;

use super::*;
use core_types::nav::{
    NavProfile, ReturnEnd, Setpoint, SetpointKind, SetpointTriplet, estimator_origin,
};

/// The navigator's state: one per `Autopilot`.
#[derive(Clone, Debug)]
pub(crate) struct Navigator {
    /// The class's navigation profile (ADR-0056 section 4).
    pub(crate) profile: NavProfile,
    /// The output: where the class should be (previous, current, next).
    pub(crate) triplet: SetpointTriplet,
    /// Home position, local NED `[north, east]`, m. Recorded at arming (if the position is valid)
    /// or, while on the ground, when the position first becomes valid.
    pub(crate) home_ne: Option<[f32; 2]>,
    /// Home altitude (local), m.
    pub(crate) home_alt_m: f32,
    /// Return phase, the moment the phase started, and the return altitude.
    pub(crate) rtl_phase: RtlPhase,
    pub(crate) rtl_phase_since: Timestamp,
    pub(crate) rtl_alt_m: f32,
    /// Return's progress check: the last check, the height (climb) or the
    /// distance to home (cruise) then, and the count of bad seconds.
    pub(crate) rtl_check_t: Timestamp,
    pub(crate) rtl_check_ref: f32,
    pub(crate) rtl_bad_s: u8,
    /// The index of the mission item being flown.
    pub(crate) mis_index: usize,
    /// When the current waypoint was reached (hold timer).
    pub(crate) mis_reached: Option<Timestamp>,
    /// The last item is done; the vehicle holds where it is.
    pub(crate) mis_done: bool,
    /// The mission's ground speed from a `DO_CHANGE_SPEED` (item or
    /// command), m/s; NaN: the class's cruise speed. Cleared when a
    /// mission starts.
    pub(crate) mis_speed_mps: f32,
}

impl Navigator {
    /// No home, no mission progress, Return not started, no target; the
    /// class's `profile`.
    pub(crate) const fn new(profile: NavProfile) -> Self {
        Self {
            profile,
            triplet: SetpointTriplet::NONE,
            home_ne: None,
            home_alt_m: 0.0,
            rtl_phase: RtlPhase::Climb,
            rtl_phase_since: Timestamp::ZERO,
            rtl_alt_m: 0.0,
            rtl_check_t: Timestamp::ZERO,
            rtl_check_ref: f32::NAN,
            rtl_bad_s: 0,
            mis_index: 0,
            mis_reached: None,
            mis_done: false,
            mis_speed_mps: f32::NAN,
        }
    }

    /// Keeps the current target's height under the fence ceiling
    /// (`ceiling_m` above home), when there is one.
    pub(crate) fn under_ceiling(&mut self, ceiling_m: Option<f32>) {
        if let Some(c) = ceiling_m {
            let cur = &mut self.triplet.current;
            cur.pos_ned_m.z = -cur.altitude_m().min(self.home_alt_m + c);
        }
    }

    /// A set point of `kind` at the local point `pos_ned_m`, with the
    /// estimator's origin for its global point and the profile's radii.
    pub(crate) fn point(
        &self,
        kind: SetpointKind,
        pos_ned_m: Vec3,
        st: &core_types::State,
    ) -> Setpoint {
        let mut s = Setpoint::at_local(kind, pos_ned_m, estimator_origin(st));
        s.accept_radius_m = self.profile.accept_radius_m;
        s.alt_accept_m = self.profile.alt_accept_m;
        s.loiter_radius_m = self.profile.loiter_radius_min_m;
        s
    }

    /// `sp` is the target now; the one before is the leg's start, and
    /// the next is not known until the caller sets it.
    pub(crate) const fn set_current(&mut self, sp: Setpoint) {
        self.triplet.previous = self.triplet.current;
        self.triplet.current = sp;
        self.triplet.next = Setpoint::INVALID;
    }

    /// An estimator reset moved the estimate by `d`: the current target's
    /// local point moves with it on the axes asked for (a "here" point),
    /// its global point does not.
    pub(crate) fn follow_reset(&mut self, d: Vec3, xy: bool, z: bool) {
        self.triplet.current.follow_reset(d, xy, z);
    }
}
