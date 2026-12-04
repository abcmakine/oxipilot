// SPDX-License-Identifier: BSD-3-Clause
//! Land at a point: today where the vehicle is (Land, a mission's Land
//! item; Return's descent lands at home; ADR-0056 NV4 adds a given point).

use super::*;

impl Navigator {
    /// Land's point: where the vehicle is, at its present height (the
    /// descent is the class's; the height is not a target).
    pub(crate) fn land_here(&mut self, st: &core_types::State) {
        let sp = self.point(SetpointKind::Land, st.pos_ned_m, st);
        self.set_current(sp);
    }
}
