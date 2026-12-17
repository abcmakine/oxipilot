// SPDX-License-Identifier: BSD-3-Clause
//! Arming checks, mode changes and storing the learned hover thrust.

use super::*;

impl Autopilot {
    /// Every motor (and, on a plane, every surface) of the vehicle has
    /// exactly one output ([`params::motor_outputs_valid`], ADR-0052's
    /// `plane_outputs_valid`). Always inlined: a multirotor-only build runs
    /// the same code as the check written in place.
    #[inline(always)]
    fn outputs_valid(&self) -> bool {
        #[cfg(feature = "plane")]
        if let Some(p) = self.config.vehicle.plane() {
            return crate::plane::outputs::plane_outputs_valid(
                &self.params,
                p.airframe,
                self.config.board_outputs,
                &self.config.board_functions,
            );
        }
        params::motor_outputs_valid(
            &self.params,
            self.config.vehicle.frame(),
            self.config.board_outputs,
            &self.config.board_functions,
        )
    }

    /// Why an arm request at `t` would be refused now, by the very check
    /// `Command::Arm` and the arm switch run (`None`: it would be
    /// accepted; armed: `AlreadyInState`). Read-only: nothing changes, no
    /// event is queued. For pre-arm reports (B7a: the `SYS_STATUS` pre-arm
    /// bit and the `prearm:` line); the platform calls it between steps.
    #[must_use]
    pub fn arm_refusal(&self, t: Timestamp) -> Option<RejectReason> {
        self.arm_reject_reason(t)
    }

    /// `NN_STRICT` 1's refusal (ADR-0054); `None` without the door.
    #[inline(always)]
    #[allow(clippy::unused_self, reason = "the door's build reads it")]
    fn nn_strict_refusal(&self) -> Option<RejectReason> {
        #[cfg(feature = "nn")]
        return self.nn_arm_refusal();
        #[cfg(not(feature = "nn"))]
        None
    }

    /// Whether a sample in which every ESC output answered came within
    /// [`ESC_RPM_ARM_WINDOW_US`] before `t`.
    pub(crate) fn esc_rpm_recent(&self, t: Timestamp) -> bool {
        self.esc_rpm_ok_t
            .is_some_and(|ok| t >= ok && t.as_micros() - ok.as_micros() <= ESC_RPM_ARM_WINDOW_US)
    }

    /// Reason arming was rejected; `None` means arming is allowed.
    pub(crate) fn arm_reject_reason(&self, t: Timestamp) -> Option<RejectReason> {
        if self.mode != FlightMode::Disarmed {
            Some(RejectReason::AlreadyInState)
        } else if self.kill_switch_on() {
            // ADR-0017: the kill switch blocks every arm, the ground
            // station's too, not only the arm switch's.
            Some(RejectReason::KillSwitch)
        } else if self.config.reset_cause.is_fault() {
            Some(RejectReason::UnexpectedReset)
        } else if self.config.platform_fault {
            Some(RejectReason::PlatformFault)
        } else if self.outputs_held {
            // ADR-0018: an ESC link session has the motor pins, or gave
            // them back less than 5 s ago; the RC switch is refused too.
            Some(RejectReason::OutputsHeld)
        } else if self.overloaded {
            // The platform's 1 s average step load is at or above 80 %
            // (INAV refuses at 100 %). Arming only: an armed vehicle
            // is never disarmed for it.
            Some(RejectReason::SystemOverloaded)
        } else if self.params.outputs.mot_bidir == 1 && !self.esc_rpm_recent(t) {
            // B11 (ADR-0025): with bidirectional DShot an ESC that does not
            // know it ignores the inverted frames and will not spin; every
            // output must have answered lately, so that shows on the bench.
            Some(RejectReason::NoEscRpm)
        } else if self.mixer.is_err() || !self.outputs_valid() {
            // No mixer (the frame's motors cannot give roll, pitch, yaw and
            // thrust; not possible with the presets) is a motor setup fault
            // too.
            Some(RejectReason::MotorOutputs)
        } else if !self.attitude_ok(t) || self.estimator.imu_silent(t) {
            // No valid attitude, or no IMU sample for 50 ms: the attitude
            // then stays valid for up to a second (it would carry a flight
            // through a short gap), but nothing starts on it. (PX4's gyro
            // check allows 1 s; stricter here at no cost: a sample a
            // millisecond later clears it.)
            Some(RejectReason::EstimatorNotReady)
        } else if self.tilt_rad(t) > ARM_TILT_MAX_RAD {
            // Not on a level surface, or upside down (as PX4 and
            // ArduPilot refuse): a wrong board rotation shows up here too.
            Some(RejectReason::NotLevel)
        } else if self.fence_step.verdict.geofence.is_outside() {
            // Beyond the cylinder, outside every inclusion zone or inside
            // an exclusion zone of the fence plan (PX4: "outside
            // geofence"; ADR-0057 NP6).
            Some(RejectReason::OutsideFence)
        } else if !self.fence_step.verdict.allows_arm() {
            Some(RejectReason::ComplianceDenied)
        } else if self.params.arming.pos_req == 0
            && !self.estimator.state(t).flags.supports_position_control()
        {
            // Strict (ADR-0035 amendment; PX4 with a Return fence action,
            // ArduPilot's "Fence requires position"): no horizontal fence
            // and no Return without a position.
            Some(RejectReason::NoPosition)
        } else if let Some(r) = self.nn_strict_refusal() {
            // ADR-0054: NN_STRICT 1 and an active network port that is
            // not fed, or fed by another model (never with NN_STRICT 0).
            Some(r)
        } else if self.battery.below_warning(params::battery(&self.params))
            || self.battery.is_emergency()
        {
            // Only with a battery sample: no sensor and USB power never
            // block arming. A pack that reached the emergency level is
            // refused until it is replaced, even once its voltage has
            // recovered without the load.
            Some(RejectReason::BatteryLow)
        } else if self.rc_needed() && !self.rc_ok(t) {
            Some(RejectReason::RcMissing)
        } else if !self.rc_needed() && !self.gcs_ok(t) {
            // RC_NEED 0: the ground station supervises the flight; arming
            // while it is silent would leave nothing to notice its loss.
            Some(RejectReason::NoGroundStation)
        } else if !params::rc_channels_valid(&self.params) {
            Some(RejectReason::RcChannels)
        } else if self.rc_ok(t)
            && self
                .stick(RC_THROTTLE)
                .is_none_or(|v| 0.5 * (v + 1.0) >= THROTTLE_IDLE_MAX)
        {
            // An RC transmitter that is there keeps its rule, with RC_NEED
            // 0 too: arming with the throttle up would leave the ground.
            Some(RejectReason::ThrottleNotLow)
        } else {
            None
        }
    }

    pub(crate) fn set_mode(&mut self, t: Timestamp, to: FlightMode, events: &mut EventQueue) {
        let from = self.mode;
        self.mode = to;
        self.takeoff_pending = false;
        if to != from {
            // A take-off cut short by another mode is over: its tilt cap
            // and ground-effect hint do not stay for the rest of the flight.
            self.takeoff_ramp = None;
        }
        if let Some(h) = self.hop.take()
            && h.ended().is_none()
        {
            // A hop that ends by itself said why when its ramp down
            // started; here something else stopped it.
            let reason = if to == FlightMode::Disarmed {
                HopEnd::Disarmed
            } else {
                HopEnd::ModeChanged
            };
            events.push(t, Event::ThrustHopEnded { reason });
        }
        events.push(t, Event::ModeChanged { from, to });
        if to == FlightMode::Disarmed {
            self.fence_forced = false;
            self.compliance.clear_breach();
            if from.allows_armed() {
                self.store_hover(t, events);
            }
        }
    }

    /// At disarm (B5): a flight that learned the hover thrust long enough
    /// writes it to `THR_HOVER`, so the next arm, and the next boot once
    /// the platform has saved the table, starts from it. Not under the
    /// bench profile and not when the vehicle never left the ground: it is
    /// not learned then, so the learning time stays zero.
    pub(crate) fn store_hover(&mut self, t: Timestamp, events: &mut EventQueue) {
        let learned = self.hover_learned_s;
        self.hover_learned_s = 0.0;
        let hover = self.hover.get();
        if learned < HOVER_STORE_MIN_S || !hover.is_finite() {
            return;
        }
        let id = core_types::ParamId::from_name("THR_HOVER");
        if self
            .params
            .set(&id, core_types::ParamValue::F32(hover), false)
            .is_ok()
        {
            events.push(t, Event::HoverThrustLearned { hover });
        }
    }
}
