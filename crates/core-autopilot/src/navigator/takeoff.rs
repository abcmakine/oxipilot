// SPDX-License-Identifier: BSD-3-Clause
//! The automatic take-off of a mission item: climb in place to a height
//! above home.

use super::*;

/// A take-off is done this far under its target height, m.
const TAKEOFF_DONE_BELOW_M: f32 = 0.5;

impl Navigator {
    /// The take-off item's target: here, `alt_m` above home.
    pub(crate) fn takeoff_target(
        &self,
        st: &core_types::State,
        alt_m: f32,
        pos_sp_ne: &mut [f32; 2],
        alt_sp: &mut f32,
    ) {
        *pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        *alt_sp = self.home_alt_m + alt_m;
    }

    /// Whether the take-off has reached its height.
    pub(crate) fn takeoff_done(st: &core_types::State, alt_sp: f32) -> bool {
        st.altitude_m() >= alt_sp - TAKEOFF_DONE_BELOW_M
    }
}
