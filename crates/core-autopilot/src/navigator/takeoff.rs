// SPDX-License-Identifier: BSD-3-Clause
//! The automatic take-off of a mission item: climb in place to a height
//! above home.

use super::*;

/// A take-off is done this far under its target height, m.
const TAKEOFF_DONE_BELOW_M: f32 = 0.5;

impl Navigator {
    /// A take-off item's target: at `from` (local NED, where the climb
    /// starts), `alt_m` above home.
    pub(crate) fn takeoff_point(&self, st: &core_types::State, from: Vec3, alt_m: f32) -> Setpoint {
        let p = Vec3::new(from.x, from.y, -(self.home_alt_m + alt_m));
        self.point(SetpointKind::Takeoff, p, st)
    }

    /// Whether the take-off has reached `alt_sp`, the height the class
    /// holds: [`TAKEOFF_DONE_BELOW_M`] under it, or half-way up from home
    /// for a take-off lower than twice that (a 0.3 m take-off is not done
    /// on the ground).
    pub(crate) fn takeoff_done(&self, st: &core_types::State, alt_sp: f32) -> bool {
        let below = TAKEOFF_DONE_BELOW_M.min(0.5 * (alt_sp - self.home_alt_m));
        st.altitude_m() >= alt_sp - below
    }
}
