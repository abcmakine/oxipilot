// SPDX-License-Identifier: BSD-3-Clause
//! Hold at a point: the failsafe's hold before its action (which then
//! descends at the same point), and the Hold mode's point (ADR-0057 NP4):
//! where it was selected, where a take-off ended, or where a reposition
//! sent it.

use super::*;

impl Navigator {
    /// The failsafe's point: where the vehicle is, at its present height.
    pub(crate) fn hold_here(&mut self, st: &core_types::State) {
        let sp = self.point(SetpointKind::Loiter, st.pos_ned_m, st);
        self.set_current(sp);
    }

    /// Hold's point `pos_ned_m` (local NED), flown at `cruise_mps` (NaN:
    /// the class's default), facing `yaw_rad` (NaN: the class keeps its
    /// heading). The leg starts where the vehicle is.
    pub(crate) fn hold_at(
        &mut self,
        st: &core_types::State,
        pos_ned_m: Vec3,
        cruise_mps: f32,
        yaw_rad: f32,
    ) {
        self.triplet.current = self.point(SetpointKind::Position, st.pos_ned_m, st);
        let mut sp = self.point(SetpointKind::Loiter, pos_ned_m, st);
        sp.cruise_mps = cruise_mps;
        sp.yaw_rad = yaw_rad;
        self.set_current(sp);
    }

    /// The take-off is done: its point becomes Hold's (PX4 loiters at the
    /// take-off point).
    pub(crate) const fn takeoff_to_hold(&mut self) {
        self.triplet.current.kind = SetpointKind::Loiter;
        self.triplet.next = Setpoint::INVALID;
    }
}
