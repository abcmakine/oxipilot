// SPDX-License-Identifier: BSD-3-Clause
//! Supervision between the estimate and the control: RC and estimate
//! loss, the end of a thrust hop, link loss and its return, height
//! loss. The tilt cut-off is in `guards.rs`.

use super::*;

impl Autopilot {
    /// RC loss and estimate loss transitions (only while armed).
    pub(crate) fn supervise(&mut self, t: Timestamp, events: &mut EventQueue) {
        let att_ok = self.attitude_ok(t);
        if !self.mode.allows_armed() {
            self.rc_lost = false;
            self.gcs_lost = false;
            return;
        }
        if self.imu_lost && self.estimator.imu_age_us(t) > IMU_LOSS_CUT_US {
            // Silent for too long to come back to a vehicle that flies.
            self.set_mode(t, FlightMode::Disarmed, events);
            return;
        }
        let rc_ok = self.rc_ok(t);
        self.rc_used |= rc_ok;
        // A supervising link lost or back in this step (acted on once).
        let (mut lost, mut back) = (false, false);
        if self.rc_used && !rc_ok && !self.rc_lost {
            self.rc_lost = true;
            events.push(t, Event::RcLost);
            lost = true;
        } else if rc_ok && self.rc_lost {
            self.rc_lost = false;
            events.push(t, Event::RcRestored);
            back = true;
        }
        if !self.rc_needed() {
            // RC_NEED 0: the ground station is the supervising link, with
            // the RC loss's structure (hold, then the action).
            let gcs_ok = self.gcs_ok(t);
            if !gcs_ok && !self.gcs_lost {
                self.gcs_lost = true;
                events.push(t, Event::GroundStationLost);
                lost = true;
            } else if gcs_ok && self.gcs_lost {
                self.gcs_lost = false;
                events.push(t, Event::GroundStationRestored);
                back = true;
            }
        }
        if lost {
            self.link_lost(t, events);
        } else if back {
            self.link_restored(t, events);
        }
        if self.mode == FlightMode::SafetyOverride
            && self.fs_hold
            && self.fs_since.is_some_and(|s| {
                t.duration_since(s) >= params::seconds(self.params.failsafe.hold_s)
            })
        {
            // Hold finished: action. PX4 order: Return; if that is impossible (no home or
            // position) Land in place; if there is no position either, Descend.
            self.fs_hold = false;
            if self.can_return(t) && !self.landed {
                self.enter_return(t, events);
            }
        }
        // The attitude is checked by its level, on every step: whatever way
        // a mode that needs it was entered, it is not flown without it.
        if !att_ok && self.hop.is_some_and(|h| h.ended().is_none()) {
            // A hop comes down on rate damping (its own branch); it
            // never starts a failsafe of its own.
            self.end_hop(t, HopEnd::AttitudeLost, events);
        }
        if !att_ok
            && self.hop.is_none()
            && self.mode != FlightMode::Manual
            && (is_operator_mode(self.mode)
                || matches!(
                    self.mode,
                    FlightMode::ReturnToLaunch | FlightMode::Mission | FlightMode::Land
                ))
        {
            // Attitude lost: descend without waiting.
            self.enter_failsafe(t, false, events);
        }
        // Manual (rate mode, as PX4 Acro) flies on the gyro alone and keeps
        // going without an attitude estimate. A silent gyro gives it no
        // torque (`control`) and, after IMU_LOSS_CUT_US, the disarm above,
        // as every other mode (PX4: stale rates after 1 s, DL267).
        let flags = self.estimator.state(t).flags;
        if self.home_ne.is_none() && flags.supports_position_control() {
            // There was no position at arming: the first valid position
            // becomes home. On the ground it is the take-off point; in the
            // air it is where the vehicle is now (said so), and the
            // horizontal fence acts from here. The vertical reference
            // stays the arming point in the air, so the ceiling does not
            // move up with it (ADR-0035 amendment).
            let st = self.estimator.state(t);
            self.home_ne = Some([st.pos_ned_m.x, st.pos_ned_m.y]);
            if self.landed {
                self.home_alt_m = st.altitude_m();
            } else {
                events.push(t, Event::HomeSetInAir);
            }
        }
        if matches!(self.mode, FlightMode::ReturnToLaunch | FlightMode::Mission)
            && !flags.supports_position_control()
        {
            // Position lost during Return: descend in place (without waiting).
            self.enter_failsafe(t, false, events);
        }
        if self.mode == FlightMode::PositionHold
            && !flags.supports_position_control()
            && flags.vertical_valid
        {
            // Horizontal position lost: if vertical is still available, fall back to altitude hold
            // (the operator flies horizontal with the stick), otherwise failsafe.
            // Same as PX4: Altitude if there is a height estimate, otherwise
            // Stabilized (the operator flies throttle and horizontal with the stick).
            self.alt_sp = self.estimator.state(t).altitude_m();
            self.set_mode(t, FlightMode::AltHold, events);
        }
        if matches!(self.mode, FlightMode::PositionHold | FlightMode::AltHold)
            && !flags.vertical_valid
        {
            // (PositionHold without a height has no position either.)
            self.height_lost(t, rc_ok, events);
        }
        if self.mode == FlightMode::Land && !flags.vertical_valid {
            // Height lost while landing: the failsafe's level, open-loop
            // descent (touchdown can no longer be detected).
            self.enter_failsafe(t, false, events);
        }
        self.supervise_battery(t, events);
        self.supervise_fence(t, events);
        self.supervise_return(t, events);
        self.supervise_tilt(t, att_ok, events);
    }

    /// Ends a running hop for `reason` (reported once; nothing without a
    /// hop or when it has already ended), HL1:
    /// - Counted on the ground (the level stayed under
    ///   [`HOP_AIRBORNE_HOVER_FRACTION`] of hover; a level, not a
    ///   measurement): its own ramp down to idle at the ramp-up rate, then
    ///   the disarm; nothing can fall.
    /// - Counted off the ground (`airborne`, even if the floor still holds
    ///   it), with an attitude and a vertical estimate: Land, as the
    ///   operator's "land here" (PX4 has no hop; its landing is the model):
    ///   a staged descent (`land_descent_mps`) on the climb controller, touchdown
    ///   detected and the thrust taken away before it is believed, then idle
    ///   with no torque and the rate integrator cleared, and the disarm.
    /// - It left, no vertical estimate: neither a descent rate nor a
    ///   touchdown can be known; its ramp down from at most the thrust that
    ///   sinks at [`HOP_DESCEND_ACCEL_MPS2`], hover to idle in no less than
    ///   [`HOP_DESCEND_S`], then the disarm.
    pub(crate) fn end_hop(&mut self, t: Timestamp, reason: HopEnd, events: &mut EventQueue) {
        let hover = self.hover.get();
        let idle = motor_idle(&self.params);
        let st = self.estimator.state(t);
        let can_land = st.flags.supports_attitude_control() && st.flags.vertical_valid;
        let Some(h) = self.hop.as_mut() else {
            return;
        };
        let (cap, rate) = if h.airborne {
            slow_ramp(hover, idle)
        } else {
            (f32::INFINITY, f32::INFINITY)
        };
        let land = h.airborne && can_land;
        if !h.end(t, reason, cap, rate) {
            return;
        }
        events.push(t, Event::ThrustHopEnded { reason });
        if land {
            // The hop has said why it ended; the mode change takes it.
            self.enter_land(t, events);
        }
    }

    /// Whether RC supervises flights (`RC_NEED` 1, the default) rather than
    /// the ground station.
    pub(crate) fn rc_needed(&self) -> bool {
        self.params.rc.need != 0
    }

    /// A ground-station heartbeat within [`GCS_TIMEOUT`] before `t`.
    pub(crate) fn gcs_ok(&self, t: Timestamp) -> bool {
        self.gcs_t
            .is_some_and(|at| t >= at && t.duration_since(at) <= GCS_TIMEOUT)
    }

    /// A supervising link (RC, or the ground station with `RC_NEED` 0) was
    /// lost: from a mode the operator flies, or Mission, the failsafe's
    /// Hold first (PX4: wait for the link to return), then the action.
    /// Land, Return and the failsafe itself carry on.
    pub(crate) fn link_lost(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.hop.is_some() {
            // A hop ramps down by itself: nothing to wait for.
            self.end_hop(t, HopEnd::LinkLost, events);
        } else if is_operator_mode(self.mode) || self.mode == FlightMode::Mission {
            self.enter_failsafe(t, true, events);
        }
    }

    /// A lost link came back: during the Hold, control goes back to the
    /// mode before it, once no supervising link is lost any more. Not
    /// without an attitude estimate, unless that mode was Manual (which
    /// flies on the gyro): the estimate's loss is acted on as it happens,
    /// and during the hold it happened in the failsafe, which keeps the
    /// vehicle.
    pub(crate) fn link_restored(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.mode == FlightMode::SafetyOverride
            && self.fs_hold
            && !self.fence_forced
            && !self.rc_lost
            && !self.gcs_lost
            && (self.fs_prior == FlightMode::Manual || self.attitude_ok(t))
        {
            let prior = self.fs_prior;
            self.fs_since = None;
            self.fs_hold = false;
            self.set_mode(t, prior, events);
        }
    }

    /// The height estimate went away in AltHold (or in PositionHold with
    /// the position): Stabilize while fresh RC frames give the pilot the
    /// throttle (PX4's fallback); without them Stabilize would idle the
    /// motors in the air (no stick is a stick at the bottom), so the
    /// failsafe's level descent instead (`RC_NEED` 0, a commanded hover).
    pub(crate) fn height_lost(&mut self, t: Timestamp, rc_ok: bool, events: &mut EventQueue) {
        if rc_ok {
            self.set_mode(t, FlightMode::Stabilize, events);
        } else {
            self.enter_failsafe(t, false, events);
        }
    }
}
