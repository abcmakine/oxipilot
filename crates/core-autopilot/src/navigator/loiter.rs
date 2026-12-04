// SPDX-License-Identifier: BSD-3-Clause
//! Hold at a point: the failsafe's hold before its action, which then
//! descends at the same point.

use super::*;

impl Navigator {
    /// The failsafe's point: where the vehicle is, at its present height.
    pub(crate) fn hold_here(&mut self, st: &core_types::State) {
        let sp = self.point(SetpointKind::Loiter, st.pos_ned_m, st);
        self.set_current(sp);
    }
}
