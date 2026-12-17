// SPDX-License-Identifier: BSD-3-Clause
//! Mission upload, start and progress.

use super::*;
use navigator::ItemStart;

impl Autopilot {
    /// Replaces the stored mission (atomic); not while it is being flown.
    pub(crate) fn upload_mission(
        &mut self,
        t: Timestamp,
        items: &[MissionItem],
        events: &mut EventQueue,
    ) {
        let result = if self.mode == FlightMode::Mission {
            Err(MissionError::Busy)
        } else {
            self.mission.replace(items)
        };
        match result {
            Ok(()) => {
                self.nav.mission_replaced();
                events.push(
                    t,
                    Event::MissionAccepted {
                        count: u16::try_from(items.len()).unwrap_or(u16::MAX),
                    },
                );
            }
            Err(reason) => events.push(t, Event::MissionRejected { reason }),
        }
    }

    /// Lends the mission its storage (ADR-0057 NP1): the owner sizes it
    /// from the MCU table (`[plans] mission`) and calls this once, before
    /// the first step; the mission is then empty. Without it only an empty
    /// mission is taken (an upload is refused as too many items).
    pub fn lend_mission_storage(&mut self, storage: core_mission::Storage<'static>) {
        self.mission.lend(storage);
        self.nav.mission_replaced();
    }

    /// Stored mission (ground station download, tests).
    #[must_use]
    pub const fn mission(&self) -> &Mission<'static> {
        &self.mission
    }

    /// Index of the item being flown.
    #[must_use]
    pub const fn mission_index(&self) -> usize {
        self.nav.mis_index
    }

    pub(crate) fn current_item(&self) -> Option<MissionItem> {
        self.nav.current_item(&self.mission)
    }

    /// Enters Mission at item `from` if everything an autonomous flight
    /// needs is there.
    pub(crate) fn start_mission(&mut self, t: Timestamp, from: usize, events: &mut EventQueue) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        let first = self.mission.get(from);
        if !self.attitude_ok(t) {
            reject(events, RejectReason::EstimatorNotReady);
        } else if !self.mode.allows_armed() {
            reject(events, RejectReason::NotArmed);
        } else if self.mode == FlightMode::Mission {
            reject(events, RejectReason::AlreadyInState);
        } else if first.is_none() {
            reject(events, RejectReason::OutOfRange);
        } else if !self.can_return(t) {
            reject(events, RejectReason::MissingSensorForMode);
        } else if self.fence_forced || !self.fence_step.verdict.geofence.allows_autonomous() {
            reject(events, RejectReason::ComplianceDenied);
        } else if self.landed && !matches!(first, Some(MissionItem::Takeoff { .. })) {
            // PX4: a mission started on the ground must begin with a take-off.
            reject(events, RejectReason::OutOfRange);
        } else {
            if self.manual_throttle() {
                // Frozen since the last height mode: not this flight's hover.
                self.climb_ctrl.reset();
            }
            self.vel_ctrl.reset();
            self.stick_acc = StickAccelerationXy::new();
            self.landing_since = None;
            self.idle_since = None;
            self.set_mode(t, FlightMode::Mission, events);
            self.nav.mission_started();
            self.begin_item(t, from, events);
        }
    }

    /// Starts item `i`: the navigator sets its targets; a waypoint
    /// without a target is the failsafe, a Return item Return's mode.
    pub(crate) fn begin_item(&mut self, t: Timestamp, i: usize, events: &mut EventQueue) {
        self.nav.start_item(i);
        events.push(
            t,
            Event::MissionItemStarted {
                index: u16::try_from(i).unwrap_or(u16::MAX),
            },
        );
        let st = self.estimator.state(t);
        match self.nav.item_targets(&self.mission, &st) {
            ItemStart::Targets => {}
            ItemStart::NoTarget => self.enter_failsafe(t, false, events),
            ItemStart::Return => self.enter_return(t, events),
        }
        // The class flies the target under the fence ceiling (an invalid
        // one, an item out of range, leaves the class's own).
        self.nav.under_ceiling(self.compliance.ceiling_m());
        self.follow_current();
    }

    /// Moves to the next item when the current one is done.
    pub(crate) fn advance_mission(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        events: &mut EventQueue,
    ) {
        let item = self.current_item();
        if !self.nav.item_done(t, item, st, self.pos_sp_ne, self.alt_sp) {
            return;
        }
        match self.nav.next_item(self.mission.len()) {
            Some(next) => self.begin_item(t, next, events),
            None => events.push(t, Event::MissionFinished),
        }
    }
}
