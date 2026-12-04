// SPDX-License-Identifier: BSD-3-Clause
//! The plane class (ADR-0052, stage FW2), only with the `plane` feature.
//!
//! What a plane flies today is Manual: the sticks are the roll, pitch and
//! yaw demands and the throttle stick the motor, mixed through the
//! airframe table ([`mix`]); no sensor takes part. Stabilize, the plane's
//! failsafe circle and the rest come in later stages. Until then:
//!
//! - every pilot mode (Manual, Stabilize, AltHold, PositionHold) flies as
//!   Manual;
//! - an automatic or forced mode (Mission, Return, Land, the safety
//!   override of a failsafe) stops the motor and holds the surfaces at
//!   their trim: the plane glides wings as trimmed;
//! - the kill switch stops the motor only, the surfaces keep following
//!   the sticks (the owner's starting point, ADR-0052 question 5);
//! - disarmed, the motor is stopped and the surfaces rest at their trim.
//!
//! The multirotor's control, landing detection and crash guards do not
//! run for a plane; arming, RC, supervision and the failsafe triggers are
//! shared.

mod mix;
pub mod outputs;
pub mod params;

use core_types::{ControlMode, FlightMode, Outputs, Timestamp};
use core_vehicle::PlaneParams;

use crate::{Autopilot, RC_PITCH, RC_ROLL, RC_THROTTLE, RC_YAW};
use mix::Demand;

/// How the plane's outputs follow the mode.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Drive {
    /// Disarmed: motor stopped, surfaces at their trim.
    Rest,
    /// The pilot's sticks (Manual).
    Sticks,
    /// No pilot mode: motor stopped, surfaces at their trim, armed.
    Glide,
}

const fn drive(mode: FlightMode) -> Drive {
    match mode {
        FlightMode::Disarmed => Drive::Rest,
        FlightMode::Manual
        | FlightMode::Stabilize
        | FlightMode::AltHold
        | FlightMode::PositionHold => Drive::Sticks,
        FlightMode::Mission
        | FlightMode::ReturnToLaunch
        | FlightMode::Land
        | FlightMode::SafetyOverride => Drive::Glide,
    }
}

impl Autopilot {
    /// The plane's control step (step 7 for a plane): the actuators of the
    /// mode from the airframe's mixer.
    pub(crate) fn plane_control(&mut self, _t: Timestamp, p: &PlaneParams, out: &mut Outputs) {
        let trim = &self.params.plane;
        let mut d = Demand {
            roll: trim.trim_roll,
            pitch: trim.trim_pitch,
            yaw: trim.trim_yaw,
            throttle: 0.0,
        };
        if drive(self.mode) == Drive::Sticks {
            let stick = |axis| self.stick(axis).unwrap_or(0.0);
            d.roll += stick(RC_ROLL);
            // Stick forward (above centre) is nose down, as on the
            // multirotor and in PX4; the demand is positive nose up.
            d.pitch -= stick(RC_PITCH);
            d.yaw += stick(RC_YAW);
            if !self.kill_switch_on() {
                d.throttle = self.stick(RC_THROTTLE).map_or(0.0, |v| 0.5 * (v + 1.0));
            }
        }
        let actuators = match &self.mixer {
            Ok(m) => mix::mix(m, p.airframe, d),
            // Not reachable: no mixer refuses arming. Stop, do not guess.
            Err(_) => self.config.vehicle.safe_state(),
        };
        self.last_actuators = actuators;
        out.actuators = actuators;
        out.actuators.sanitize();
        out.control_mode = ControlMode::Passthrough;
    }

    /// Whether the vehicle is a plane (always `false` without the feature).
    pub(crate) fn is_plane(&self) -> bool {
        self.config.vehicle.plane().is_some()
    }
}

#[cfg(test)]
mod tests;
