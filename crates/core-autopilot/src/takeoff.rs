// SPDX-License-Identifier: BSD-3-Clause
//! Take-off and the thrust hop.

use super::*;

impl Autopilot {
    /// `Command::Takeoff`: from the ground, armed, in Stabilize or AltHold
    /// with a height estimate, AltHold with its height set point at the
    /// ground reference (`home_alt_m`, frozen at arming: `Outputs::height_m`
    /// reads zero there) plus `alt_m` (`TKO_ALT_MAX` when `alt_m` is NaN),
    /// at most the fence ceiling. AltHold's own climb controller and landing detection fly
    /// it; the attitude is held level (no sticks: centred), no horizontal
    /// position is used. Stays in AltHold until another command.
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
        } else {
            let mut sp = self.home_alt_m + alt_m;
            if let Some(c) = self.compliance.ceiling_m() {
                sp = sp.min(self.home_alt_m + c);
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
}
