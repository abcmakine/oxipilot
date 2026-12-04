// SPDX-License-Identifier: BSD-3-Clause
//! The fence plan in the core (ADR-0057 NP6): its storage, its upload and
//! its measure each step, handed to the compliance module.
//!
//! **How the plan reaches the core.** As the mission (NP1): the owner
//! lends the storage once ([`Autopilot::lend_fence_storage`], sized from
//! the MCU table's `[plans] fence`), and the platform passes the plan in
//! force as `Inputs::fence` whenever it changes and at boot, so the log has
//! it and a replay flies the same fence. The core copies it (with the
//! items' local positions beside them); it is in force from that step.
//! The link refuses a plan whose polygons are not whole before it is
//! acked; the core checks again and keeps the plan in force if one comes
//! all the same.

pub mod params;

use super::*;
use core_compliance::{PlanDistance, stop_distance_m};

impl Autopilot {
    /// Lends the fence plan its storage (ADR-0057 NP6): the owner sizes it
    /// from the MCU table (`[plans] fence`) and calls this once, before the
    /// first step; the plan is then empty. Without it only an empty plan is
    /// taken.
    pub fn lend_fence_storage(&mut self, storage: core_compliance::zones::Storage<'static>) {
        self.fence_plan.lend(storage);
    }

    /// The fence plan in force.
    #[must_use]
    pub const fn fence_plan(&self) -> &core_compliance::FencePlan<'static> {
        &self.fence_plan
    }

    /// Takes a new fence plan (whole or not at all).
    pub(crate) fn upload_fence(&mut self, items: &[core_types::FenceItem]) {
        // A refused plan leaves the one in force (the link refuses it
        // first; this is a replay or a corrupt medium).
        let _ = self.fence_plan.replace(items);
    }

    /// Where the vehicle stands against the fence plan's zones: placed
    /// for the estimator's origin, measured where the vehicle is and,
    /// with `GF_PREDICT`, where it would stop.
    #[inline(never)]
    pub(crate) fn fence_plan_distance(&mut self, st: &core_types::State) -> PlanDistance {
        self.fence_plan.place(st.origin_lat_1e7, st.origin_lon_1e7);
        if !self.fence_plan.has_zones() {
            return PlanDistance::NoZones;
        }
        let now = st
            .flags
            .supports_position_control()
            .then_some([st.pos_ned_m.x, st.pos_ned_m.y]);
        let p = now.unwrap_or([0.0; 2]);
        let stop = if self.params.fence.predict == 1 {
            let [vn, ve] = [st.vel_ned_mps.x, st.vel_ned_mps.y];
            let speed = libm::sqrtf(vn * vn + ve * ve);
            let d = stop_distance_m(
                self.params.position.jerk_max_mps3,
                self.params.position.acc_hor_mps2,
                speed,
            );
            if speed > 1e-3 && speed.is_finite() {
                [p[0] + vn / speed * d, p[1] + ve / speed * d]
            } else {
                p
            }
        } else {
            p
        };
        self.fence_plan.distance(now, stop)
    }
}
