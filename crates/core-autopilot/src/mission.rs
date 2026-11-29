// SPDX-License-Identifier: BSD-3-Clause
//! Mission upload, start and progress.

use super::*;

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
                self.mis_index = 0;
                self.mis_done = false;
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

    /// Stored mission (ground station download, tests).
    #[must_use]
    pub const fn mission(&self) -> &Mission {
        &self.mission
    }

    /// Index of the item being flown.
    #[must_use]
    pub const fn mission_index(&self) -> usize {
        self.mis_index
    }

    pub(crate) fn current_item(&self) -> Option<MissionItem> {
        if self.mis_done {
            None
        } else {
            self.mission.get(self.mis_index)
        }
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
            self.vel_ctrl.reset();
            self.stick_acc = StickAccelerationXy::new();
            self.landing_since = None;
            self.idle_since = None;
            self.set_mode(t, FlightMode::Mission, events);
            self.begin_item(t, from, events);
        }
    }

    /// Sets the targets of item `i`.
    pub(crate) fn begin_item(&mut self, t: Timestamp, i: usize, events: &mut EventQueue) {
        self.mis_index = i;
        self.mis_reached = None;
        self.mis_done = false;
        events.push(
            t,
            Event::MissionItemStarted {
                index: u16::try_from(i).unwrap_or(u16::MAX),
            },
        );
        let st = self.estimator.state(t);
        match self.mission.get(i) {
            Some(MissionItem::Takeoff { alt_m }) => {
                self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                self.alt_sp = self.home_alt_m + alt_m;
            }
            Some(MissionItem::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                ..
            }) => match core_mission::local_target(&st, self.home_alt_m, lat_1e7, lon_1e7, alt_m) {
                Some(p) => {
                    self.pos_sp_ne = [p.x, p.y];
                    self.alt_sp = -p.z;
                }
                None => self.enter_failsafe(t, false, events),
            },
            Some(MissionItem::Land) => {
                self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
            }
            Some(MissionItem::ReturnToLaunch) => self.enter_return(t, events),
            None => {}
        }
        if let Some(c) = self.compliance.ceiling_m() {
            self.alt_sp = self.alt_sp.min(self.home_alt_m + c);
        }
    }

    /// Moves to the next item when the current one is done.
    pub(crate) fn advance_mission(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        events: &mut EventQueue,
    ) {
        let done = match self.current_item() {
            Some(MissionItem::Takeoff { .. }) => st.altitude_m() >= self.alt_sp - 0.5,
            Some(MissionItem::Waypoint {
                hold_s,
                accept_radius_m,
                ..
            }) => {
                let dn = st.pos_ned_m.x - self.pos_sp_ne[0];
                let de = st.pos_ned_m.y - self.pos_sp_ne[1];
                let there = libm::sqrtf(dn * dn + de * de)
                    < core_mission::accept_radius(accept_radius_m)
                    && (st.altitude_m() - self.alt_sp).abs() < 1.0;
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
            // Land ends on the ground (disarm), Return ends the mission in
            // its own mode; nothing to advance, nor past the end.
            Some(MissionItem::Land | MissionItem::ReturnToLaunch) | None => false,
        };
        if !done {
            return;
        }
        let next = self.mis_index + 1;
        if next < self.mission.len() {
            self.begin_item(t, next, events);
        } else {
            self.mis_done = true;
            events.push(t, Event::MissionFinished);
        }
    }
}
