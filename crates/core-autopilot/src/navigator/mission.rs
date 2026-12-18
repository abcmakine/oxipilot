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

    /// A `DO_CHANGE_SPEED` (item or command): a positive ground speed is
    /// the mission's from now on, and the point being flown to's; not
    /// positive or NaN (MAVLink's -1) changes nothing.
    pub(crate) fn change_speed(&mut self, speed_mps: f32) {
        if speed_mps > 0.0 && speed_mps.is_finite() {
            self.mis_speed_mps = speed_mps;
            self.triplet.current.cruise_mps = speed_mps;
        }
    }

    /// A mission starts: its speed is the class's until a
    /// `DO_CHANGE_SPEED` changes it.
    pub(crate) const fn mission_started(&mut self) {
        self.mis_speed_mps = f32::NAN;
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

    /// Sets the triplet of the current item (its target as `current`, the
    /// item after it as `next`); what else it needs is returned. An item
    /// out of range gives an invalid set point (the class keeps its own);
    /// a waypoint without a local target (no origin) an invalid one and
    /// [`ItemStart::NoTarget`]; a Return item leaves the triplet to
    /// Return's start.
    pub(crate) fn item_targets(&mut self, mission: &Mission, st: &core_types::State) -> ItemStart {
        let Some(item) = mission.get(self.mis_index) else {
            self.set_current(Setpoint::INVALID);
            return ItemStart::Targets;
        };
        if item == MissionItem::ReturnToLaunch {
            return ItemStart::Return;
        }
        if let MissionItem::ChangeSpeed { speed_mps } = item {
            // Not a point: the vehicle keeps going where it was going, at
            // the new speed from here on.
            self.change_speed(speed_mps);
            return ItemStart::Targets;
        }
        // The item starts here, at the height of the target before it
        // (what a Land item keeps: the step the item before ends on still
        // holds that height).
        let from = Vec3::new(
            st.pos_ned_m.x,
            st.pos_ned_m.y,
            self.triplet.current.pos_ned_m.z,
        );
        let mut sp = self.item_setpoint(item, st, from);
        sp.cruise_mps = self.mis_speed_mps;
        self.set_current(sp);
        self.triplet.next = self
            .mis_index
            .checked_add(1)
            .and_then(|i| mission.get(i))
            .map_or(Setpoint::INVALID, |n| {
                self.item_setpoint(n, st, sp.pos_ned_m)
            });
        if sp.valid {
            ItemStart::Targets
        } else {
            ItemStart::NoTarget
        }
    }

    /// The set point of `item` started at `from` (local NED: where the
    /// vehicle is when it starts, at the height of the target before; a
    /// Land keeps that height, which the class does not descend to). A
    /// waypoint keeps its own global point
    /// and acceptance radius (the profile's when it gives none); without
    /// an origin it has no target. A Return item's points are made when
    /// Return starts: none here.
    fn item_setpoint(&self, item: MissionItem, st: &core_types::State, from: Vec3) -> Setpoint {
        match item {
            MissionItem::Takeoff { alt_m } => self.takeoff_point(st, from, alt_m),
            MissionItem::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                hold_s,
                accept_radius_m,
            } => match core_mission::local_target(st, self.home_alt_m, lat_1e7, lon_1e7, alt_m) {
                Some(p) => {
                    // A class that cannot stop waits on a circle around a
                    // waypoint with a hold time (ADR-0060: PX4's
                    // LOITER_TIME until the loiter items, NV4).
                    let kind = if hold_s > 0.0 && !self.profile.can_hold_point {
                        SetpointKind::Loiter
                    } else {
                        SetpointKind::Position
                    };
                    let mut sp = self.point(kind, p, st);
                    sp.lat_1e7 = lat_1e7;
                    sp.lon_1e7 = lon_1e7;
                    sp.accept_radius_m = self.accept_radius(accept_radius_m);
                    sp
                }
                None => Setpoint::INVALID,
            },
            MissionItem::Land => self.point(SetpointKind::Land, from, st),
            MissionItem::ReturnToLaunch | MissionItem::ChangeSpeed { .. } => Setpoint::INVALID,
        }
    }

    /// An item's acceptance radius: its own, or the profile's when it
    /// gives none (not positive).
    fn accept_radius(&self, r: f32) -> f32 {
        if r > 0.0 {
            r
        } else {
            self.profile.accept_radius_m
        }
    }

    /// Whether `item`, the current one, is done: a take-off at its height,
    /// a waypoint reached and held for its time. Land ends on the ground
    /// (disarm), Return ends the mission in its own mode; nothing to
    /// advance, nor past the end. Measured against the point the class
    /// holds (`pos_sp_ne`, `alt_sp`): `current` unless the class moved
    /// its target off it since (today's measure; ADR-0056 NV5 revisits).
    pub(crate) fn item_done(
        &mut self,
        t: Timestamp,
        item: Option<MissionItem>,
        st: &core_types::State,
        pos_sp_ne: [f32; 2],
        alt_sp: f32,
    ) -> bool {
        match item {
            Some(MissionItem::Takeoff { .. }) => self.takeoff_done(st, alt_sp),
            Some(MissionItem::Waypoint {
                hold_s,
                accept_radius_m,
                ..
            }) => {
                let dn = st.pos_ned_m.x - pos_sp_ne[0];
                let de = st.pos_ned_m.y - pos_sp_ne[1];
                let cur = &self.triplet.current;
                // A circle is reached at its radius (PX4's fixed-wing
                // loiter items).
                let circle = if cur.kind == SetpointKind::Loiter {
                    cur.loiter_radius_m.abs()
                } else {
                    0.0
                };
                let near = libm::sqrtf(dn * dn + de * de)
                    < self.accept_radius(accept_radius_m) + circle
                    || (cur.kind == SetpointKind::Position && self.passed(st, pos_sp_ne));
                let there = near && (st.altitude_m() - alt_sp).abs() < self.profile.alt_accept_m;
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
            // Applied when it started.
            Some(MissionItem::ChangeSpeed { .. }) => true,
            Some(MissionItem::Land | MissionItem::ReturnToLaunch) | None => false,
        }
    }

    /// Whether a class that cannot stop has flown past `to` on the leg
    /// from `previous` (PX4's fixed-wing rule: the leg's direction and the
    /// vector from its end to the vehicle point the same way); a class
    /// that holds a point never has.
    fn passed(&self, st: &core_types::State, to: [f32; 2]) -> bool {
        let prev = &self.triplet.previous;
        if self.profile.can_hold_point || !prev.valid {
            return false;
        }
        let leg = [to[0] - prev.pos_ned_m.x, to[1] - prev.pos_ned_m.y];
        let beyond = [st.pos_ned_m.x - to[0], st.pos_ned_m.y - to[1]];
        leg[0] * leg[0] + leg[1] * leg[1] >= 1.0 && leg[0] * beyond[0] + leg[1] * beyond[1] > 0.0
    }

    /// The item after the current one, or none: the mission is finished
    /// and the vehicle holds the last target (`current` becomes a Loiter
    /// at the same point, nothing after it).
    pub(crate) const fn next_item(&mut self, len: usize) -> Option<usize> {
        let next = self.mis_index + 1;
        if next < len {
            Some(next)
        } else {
            self.mis_done = true;
            self.triplet.current.kind = SetpointKind::Loiter;
            self.triplet.next = Setpoint::INVALID;
            None
        }
    }
}
