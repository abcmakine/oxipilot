// SPDX-License-Identifier: BSD-3-Clause
//! The execution of the mission: the current item, its targets, when it
//! is done, the next item, the end. The stored mission and its checks are
//! `core-mission`'s; the upload and the start are the root `mission.rs`.

use super::*;

/// What starting an item asks of the `Autopilot`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum ItemStart {
    /// The targets are set (or the item has none to set).
    Targets,
    /// A waypoint without a local target (no origin): the failsafe.
    NoTarget,
    /// The item is a Return: Return's mode.
    Return,
}

impl Navigator {
    /// The stored mission was replaced: it starts again at its first item.
    pub(crate) const fn mission_replaced(&mut self) {
        self.mis_index = 0;
        self.mis_done = false;
    }

    /// The item being flown (none past the end).
    pub(crate) fn current_item(&self, mission: &Mission) -> Option<MissionItem> {
        if self.mis_done {
            None
        } else {
            mission.get(self.mis_index)
        }
    }

    /// Item `i` is the current one, not yet reached.
    pub(crate) const fn start_item(&mut self, i: usize) {
        self.mis_index = i;
        self.mis_reached = None;
        self.mis_done = false;
    }

    /// Sets the targets of the current item; what else it needs is
    /// returned.
    pub(crate) fn item_targets(
        &self,
        mission: &Mission,
        st: &core_types::State,
        pos_sp_ne: &mut [f32; 2],
        alt_sp: &mut f32,
    ) -> ItemStart {
        match mission.get(self.mis_index) {
            Some(MissionItem::Takeoff { alt_m }) => {
                self.takeoff_target(st, alt_m, pos_sp_ne, alt_sp);
                ItemStart::Targets
            }
            Some(MissionItem::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                ..
            }) => match core_mission::local_target(st, self.home_alt_m, lat_1e7, lon_1e7, alt_m) {
                Some(p) => {
                    *pos_sp_ne = [p.x, p.y];
                    *alt_sp = -p.z;
                    ItemStart::Targets
                }
                None => ItemStart::NoTarget,
            },
            Some(MissionItem::Land) => {
                *pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                ItemStart::Targets
            }
            Some(MissionItem::ReturnToLaunch) => ItemStart::Return,
            None => ItemStart::Targets,
        }
    }

    /// Whether `item`, the current one, is done: a take-off at its height,
    /// a waypoint reached and held for its time. Land ends on the ground
    /// (disarm), Return ends the mission in its own mode; nothing to
    /// advance, nor past the end.
    pub(crate) fn item_done(
        &mut self,
        t: Timestamp,
        item: Option<MissionItem>,
        st: &core_types::State,
        pos_sp_ne: [f32; 2],
        alt_sp: f32,
    ) -> bool {
        match item {
            Some(MissionItem::Takeoff { .. }) => Self::takeoff_done(st, alt_sp),
            Some(MissionItem::Waypoint {
                hold_s,
                accept_radius_m,
                ..
            }) => {
                let dn = st.pos_ned_m.x - pos_sp_ne[0];
                let de = st.pos_ned_m.y - pos_sp_ne[1];
                let there = libm::sqrtf(dn * dn + de * de)
                    < core_mission::accept_radius(accept_radius_m)
                    && (st.altitude_m() - alt_sp).abs() < 1.0;
                if there && self.mis_reached.is_none() {
                    self.mis_reached = Some(t);
                }
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "validated hold, at most an hour"
                )]
                let hold = Duration::from_micros((hold_s * 1e6) as i64);
                self.mis_reached
                    .is_some_and(|r| t.duration_since(r) >= hold)
            }
            Some(MissionItem::Land | MissionItem::ReturnToLaunch) | None => false,
        }
    }

    /// The item after the current one, or none: the mission is finished
    /// and the vehicle holds where it is.
    pub(crate) const fn next_item(&mut self, len: usize) -> Option<usize> {
        let next = self.mis_index + 1;
        if next < len {
            Some(next)
        } else {
            self.mis_done = true;
            None
        }
    }
}
