// SPDX-License-Identifier: BSD-3-Clause
//! Hold at a point: the failsafe's hold before its action, which then
//! descends at the same point.

use super::*;

impl Navigator {
    /// The failsafe's point: where the vehicle is, at its present height.
    pub(crate) fn hold_here(st: &core_types::State, pos_sp_ne: &mut [f32; 2], alt_sp: &mut f32) {
        *pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        *alt_sp = st.altitude_m();
    }
}
