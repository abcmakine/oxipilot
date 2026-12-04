// SPDX-License-Identifier: BSD-3-Clause
//! Land at a point: today where the vehicle is (Land, Return's descent
//! keeps home's point; ADR-0056 NV4 adds a given point).

use super::*;

impl Navigator {
    /// Land's point: where the vehicle is, at its present height (the
    /// descent is the class's).
    pub(crate) fn land_here(st: &core_types::State, pos_sp_ne: &mut [f32; 2], alt_sp: &mut f32) {
        *pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        *alt_sp = st.altitude_m();
    }
}
