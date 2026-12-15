// SPDX-License-Identifier: BSD-3-Clause
//! Take-off and the thrust hop.

use crate::*;

impl Autopilot {
    /// `Command::Takeoff`: from the ground, armed, in Stabilize or AltHold
    /// with a height estimate, to the ground reference (`home_alt_m`,
    /// frozen at arming: `Outputs::height_m` reads zero there) plus `alt_m`
    /// (`TKO_ALT_MAX` when `alt_m` is NaN), at most the fence ceiling.
    ///
    /// With a horizontal position and home, and a geofence that allows
    /// automatic flight (what the Takeoff mode needs,
    /// [`Self::position_takeoff_refusal`]), it is the Takeoff mode's climb
    /// to that height: in place, the horizontal position held against the
    /// wind, then Hold there (PX4's NAV_TAKEOFF, DL-new-takeoffpos). Without them
    /// (indoors, no GNSS), AltHold with its height set point there: its
    /// own climb controller and landing detection fly it, the attitude
    /// held level (no sticks: centred), no horizontal position used; it
    /// stays in AltHold until another command.
    pub(crate) fn takeoff(&mut self, t: Timestamp, alt_m: f32, events: &mut EventQueue) {
        // No height given (MAVLink NaN): the take-off height (PX4
        // MIS_TAKEOFF_ALT's meaning, DL70).
        let alt_m = if alt_m.is_nan() {
            self.params.landing.takeoff_alt_max_m
        } else {
            alt_m
        };
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        if !self.attitude_ok(t) {
            reject(events, RejectReason::EstimatorNotReady);
        } else if !self.mode.allows_armed() {
            reject(events, RejectReason::NotArmed);
        } else if self.hop.is_some() {
            // A hop owns the thrust until it ends.
            reject(events, RejectReason::AlreadyInState);
        } else if !self.estimator.state(t).flags.vertical_valid {
            // No height: neither the target nor the climb can be known.
            reject(events, RejectReason::MissingSensorForMode);
        } else if !(alt_m.is_finite() && alt_m > 0.0) {
            reject(events, RejectReason::OutOfRange);
        } else if self.mode == FlightMode::SafetyOverride {
            reject(events, RejectReason::FailsafeActive);
        } else if !matches!(self.mode, FlightMode::Stabilize | FlightMode::AltHold) {
            reject(events, RejectReason::ModeUnsupportedForVehicle);
        } else if !self.landed {
            // Already flying: a height change is AltHold's (or a mission's).
            reject(events, RejectReason::AlreadyInState);
        } else if self.fence_forced {
            reject(events, RejectReason::ComplianceDenied);
        } else if self.position_takeoff_refusal(t).is_none() {
            // The fence ceiling clamps the point (`under_ceiling`).
            self.climb_in_place(t, alt_m, events);
        } else {
            let mut sp = self.nav.home_alt_m + alt_m;
            if let Some(c) = self.compliance.ceiling_m() {
                sp = sp.min(self.nav.home_alt_m + c);
            }
            let st = self.estimator.state(t);
            if self.mode != FlightMode::AltHold {
                self.yaw_sp = st.att.to_euler().z;
                self.set_mode(t, FlightMode::AltHold, events);
            }
            self.climb_ctrl.reset();
            self.alt_sp = sp;
            self.landing_since = None;
            self.idle_since = None;
            self.takeoff_pending = true;
            self.takeoff_ramp = Some(0.0);
        }
    }

    /// `Command::ThrustHop`: armed, landed, in Stabilize, a valid attitude,
    /// no failsafe, no hop running, the battery not critical, the fence
    /// not forcing an action, finite arguments with a ceiling above zero
    /// (clamped: [`hop::clamp_args`], the ceiling at most the bench
    /// profile's cap under it). No height estimate is used.
    pub(crate) fn thrust_hop(
        &mut self,
        t: Timestamp,
        ceiling: f32,
        ramp_s: f32,
        hold_s: f32,
        events: &mut EventQueue,
    ) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        let idle = motor_idle(&self.params);
        // No cap from the bench profile: the commanded ceiling is the limit.
        let args = hop::clamp_args(ceiling, ramp_s, hold_s, idle, 1.0);
        if !self.mode.allows_armed() {
            reject(events, RejectReason::NotArmed);
        } else if !self.attitude_ok(t) {
            reject(events, RejectReason::EstimatorNotReady);
        } else if self.hop.is_some() {
            reject(events, RejectReason::AlreadyInState);
        } else if self.mode == FlightMode::SafetyOverride {
            reject(events, RejectReason::FailsafeActive);
        } else if self.mode != FlightMode::Stabilize {
            reject(events, RejectReason::ModeUnsupportedForVehicle);
        } else if !self.landed {
            // Already flying: a hop starts from the ground.
            reject(events, RejectReason::NotLanded);
        } else if self.fence_forced {
            reject(events, RejectReason::ComplianceDenied);
        } else if self.battery.is_critical() {
            reject(events, RejectReason::BatteryLow);
        } else if let Some((ceiling, ramp_s, hold_s)) = args {
            self.hop = Some(hop::Hop::new(t, idle, ceiling, ramp_s, hold_s));
            // The rate integrator starts from zero and stays there until
            // the vehicle leaves the ground (HL1).
            self.att_ctrl.reset(self.estimator.state(t).gyro_rps);
            self.landing_since = None;
            self.idle_since = None;
            self.tilt_since = None;
            events.push(
                t,
                Event::ThrustHopStarted {
                    ceiling,
                    ramp_s,
                    hold_s,
                },
            );
        } else {
            reject(events, RejectReason::OutOfRange);
        }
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
}

/// The slow ramp of a thrust hop's end without a vertical estimate (HL1;
/// every other such landing is the blind descent, `blind.rs`): `(from,
/// rate)`, the thrust that sinks the
/// vehicle at [`HOP_DESCEND_ACCEL_MPS2`] on the hover thrust, and the rate
/// that takes hover to idle in [`HOP_DESCEND_S`], command units per second.
fn slow_ramp(hover: f32, idle: f32) -> (f32, f32) {
    (
        hover * (1.0 - HOP_DESCEND_ACCEL_MPS2 / GRAVITY_MPS2),
        (hover - idle) / HOP_DESCEND_S,
    )
}
