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
                    FlightMode::ReturnToLaunch
                        | FlightMode::Mission
                        | FlightMode::Land
                        | FlightMode::Hold
                        | FlightMode::Takeoff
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
        if self.nav.home_ne.is_none() && flags.supports_position_control() {
            // There was no position at arming: the first valid position
            // becomes home. On the ground it is the take-off point; in the
            // air it is where the vehicle is now (said so), and the
            // horizontal fence acts from here. The vertical reference
            // stays the arming point in the air, so the ceiling does not
            // move up with it (ADR-0035 amendment).
            let st = self.estimator.state(t);
            self.nav.home_at_first_position(&st, self.landed);
            if !self.landed {
                events.push(t, Event::HomeSetInAir);
            }
        }
        if matches!(
            self.mode,
            FlightMode::ReturnToLaunch
                | FlightMode::Mission
                | FlightMode::Hold
                | FlightMode::Takeoff
        ) && !flags.supports_position_control()
        {
            // Position lost during Return, a mission, Hold or Takeoff
            // (PX4: they need a position): descend in place (without
            // waiting).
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
    /// lost: from a mode the operator flies, Mission, Hold or Takeoff, the failsafe's
    /// Hold first (PX4: wait for the link to return), then the action.
    /// Land, Return and the failsafe itself carry on.
    pub(crate) fn link_lost(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.hop.is_some() {
            // A hop ramps down by itself: nothing to wait for.
            self.end_hop(t, HopEnd::LinkLost, events);
        } else if is_operator_mode(self.mode)
            || matches!(
                self.mode,
                FlightMode::Mission | FlightMode::Hold | FlightMode::Takeoff
            )
        {
            self.enter_failsafe(t, true, events);
        }
    }

    /// A lost link came back: during the Hold, control goes back to the
    /// mode before it, once no supervising link is lost any more. Not
    /// without an attitude estimate, unless that mode was Manual (which
    /// flies on the gyro): the estimate's loss is acted on as it happens,
    /// and during the hold it happened in the failsafe, which keeps the
    /// vehicle. Mission resumes the item it was on, with its own targets.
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
            if prior == FlightMode::Mission {
                // The hold replaced the item's targets: the item it was
                // on starts again (a waypoint would count as reached at
                // the hold point, a landing would never end).
                self.begin_item(t, self.nav.mis_index, events);
            }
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

    /// Angle between the body's z axis and the vertical, rad.
    pub(crate) fn tilt_rad(&self, t: Timestamp) -> f32 {
        let z = self
            .estimator
            .state(t)
            .att
            .rotate(Vec3::new(0.0, 0.0, 1.0))
            .z
            .clamp(-1.0, 1.0);
        libm::acosf(z)
    }
}

/// Whether the mode is one the operator flies with RC (falls to failsafe on RC/estimate loss).
const fn is_operator_mode(m: FlightMode) -> bool {
    m.is_operator()
}
