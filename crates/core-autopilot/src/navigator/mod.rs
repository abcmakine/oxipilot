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
//! NV1 (a move only): the targets are still the class's own position set
//! point, `pos_sp_ne` and `alt_sp`, which the navigator writes through
//! the arguments of its calls; the triplet of ADR-0056 section 3 replaces
//! them in NV2.

mod home;
mod land;
mod loiter;
mod mission;
mod rtl;
mod takeoff;

pub(crate) use mission::ItemStart;

use super::*;

/// The navigator's state: one per `Autopilot`.
#[derive(Clone, Debug)]
pub(crate) struct Navigator {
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
}

impl Navigator {
    /// No home, no mission progress, Return not started.
    pub(crate) const fn new() -> Self {
        Self {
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
        }
    }

    /// Keeps a target height under the fence ceiling (`ceiling_m` above
    /// home), when there is one.
    pub(crate) fn under_ceiling(&self, ceiling_m: Option<f32>, alt_sp: &mut f32) {
        if let Some(c) = ceiling_m {
            *alt_sp = alt_sp.min(self.home_alt_m + c);
        }
    }
}
