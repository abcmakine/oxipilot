// SPDX-License-Identifier: BSD-3-Clause
//! Commands that come from outside.
//!
//! Commands enter the core in `Inputs`, and the core accepts or
//! rejects them. Rejection is never silent: every rejection produces an [`crate::event::Event`].
//! The answer to "why did it not arm" must be written to the log, otherwise field
//! support starts guessing.

use crate::mode::FlightMode;
use crate::time::Timestamp;

/// Source of the command.
///
/// Source information is essential for the compliance module and failsafe: an operator
/// cannot cancel a geofence enforcement, but failsafe can cancel
/// an operator command.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum CommandSource {
    /// RC transmitter (switch or channel).
    Rc,
    /// Ground station (MAVLink).
    GroundStation,
    /// Onboard computer (ROS 2 / uXRCE-DDS bridge).
    Onboard,
    /// The compliance module itself (geofence, İHATTYS instruction).
    Compliance,
    /// Failsafe state machine.
    Failsafe,
}

/// Commands that can be given to the core.
///
/// The list is small on purpose. Mission upload and parameter changes are
/// not commands but channels of their own (`ParamUpdate`, the mission
/// protocol), because one control step cannot finish them. A command may
/// start something the core then carries over many steps (take-off, the
/// gyro calibration) and reports with an event.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Command {
    /// Enable the motors.
    Arm,
    /// Lock the motors.
    Disarm,
    /// Change mode.
    SetMode(FlightMode),
    /// Take-off (air): the given height is in metres, above ground. A
    /// multirotor takes it armed and landed, in Stabilize or AltHold with
    /// a height estimate: it climbs in AltHold to the ground reference
    /// (`Outputs::height_m` zero) plus `alt_m`, at most `TKO_ALT_MAX`, and
    /// holds there level until another command.
    Takeoff {
        /// Target height, metres above ground.
        alt_m: f32,
    },
    /// Land / stop. During a thrust hop: end it (ramp down, disarm).
    Land,
    /// Thrust hop (ADR-0024, first flight without a height estimate): an
    /// open-loop collective thrust that ramps linearly from idle to
    /// `ceiling` over `ramp_s`, holds for `hold_s`, ramps down at the same
    /// rate and disarms, the attitude held level by the attitude and rate
    /// loops. Taken armed and landed in Stabilize, with a valid attitude
    /// estimate and no failsafe. The core clamps the arguments (see
    /// `core_autopilot`) and refuses values that are not finite.
    ThrustHop {
        /// Motor command the hop ramps to, level, fraction of the motor
        /// range `(0, 1]` (what the ESCs receive).
        ceiling: f32,
        /// Ramp time from idle to `ceiling`, s (the ramp down takes as long).
        ramp_s: f32,
        /// Time held at `ceiling`, s.
        hold_s: f32,
    },
    /// Return to the take-off point.
    ReturnToLaunch,
    /// Continue the mission from the given item.
    MissionStart {
        /// Which mission item to start from (0-based).
        from_item: u16,
    },
    /// Pause the mission, hold the current position.
    MissionPause,
    /// "Go here" (MAVLink `DO_REPOSITION`, ADR-0057 NP4): fly to the
    /// point and hold there, in Hold. Armed and in the air, with a valid
    /// position; a point beyond the fence is refused.
    Reposition {
        /// Latitude, 1e-7 degree; with `lon_1e7`, both 0: keep the
        /// horizontal point (only the height or the speed changes).
        lat_1e7: i32,
        /// Longitude, 1e-7 degree.
        lon_1e7: i32,
        /// Height, m, on the scale `amsl` names; NaN: keep the height.
        alt_m: f32,
        /// `alt_m` is above mean sea level (the estimator origin's
        /// scale), not above home.
        amsl: bool,
        /// Ground speed on the way, m/s; not positive or NaN: the
        /// vehicle's default.
        speed_mps: f32,
        /// Heading to hold there, rad; NaN: keep the heading.
        yaw_rad: f32,
    },
    /// Change the height of the point held (MAVLink `DO_CHANGE_ALTITUDE`,
    /// ADR-0057 NP4): Hold at the same horizontal point, at `alt_m`.
    ChangeAltitude {
        /// Height, m, on the scale `amsl` names.
        alt_m: f32,
        /// `alt_m` is above mean sea level, not above home.
        amsl: bool,
    },
    /// Change the horizontal speed (MAVLink `DO_CHANGE_SPEED`): the
    /// mission's cruise speed from now on, in Mission or Hold the point
    /// being flown to as well.
    ChangeSpeed {
        /// Ground speed, m/s; not positive or NaN (MAVLink's -1): no
        /// change.
        speed_mps: f32,
    },
    /// Emergency stop: the actuators go to the safe state immediately.
    ///
    /// In the air this command drops the vehicle; therefore it is accepted only from the `Rc` and
    /// `GroundStation` sources and only with an explicit confirmation bit.
    /// The acceptance logic is in `core-failsafe`.
    EmergencyStop {
        /// Explicit confirmation bit. If `false` the command is rejected.
        confirm: bool,
    },
    /// Measure the gyro bias again: the vehicle must be disarmed and
    /// still. The command only starts it; the core averages the gyro over
    /// the next steps and reports with `Event::GyroCalibration`. Nothing
    /// is stored: the estimator measures the bias at every boot and
    /// tracks it in flight, this repeats the boot measurement on request.
    CalibrateGyro,
    /// Start the six-side accelerometer calibration: disarmed, the
    /// vehicle is then held still on each of its six sides in any order.
    /// `Event::AccelCalSide` reports each side, `Event::AccelCalibration`
    /// the end; a good result is written to `ACC_OFF_*` / `ACC_SCALE_*`.
    CalibrateAccel,
    /// Start the compass calibration: disarmed, the vehicle is then turned
    /// through every attitude. `Event::MagCalProgress` reports each octant
    /// of readings, `Event::MagCalibration` the end; a good result is
    /// written to `MAG_OFF_*` / `MAG_SCALE_*`.
    CalibrateMag,
}

/// Command with a timestamp and a source.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StampedCommand {
    /// The moment the command reached the core.
    pub t: Timestamp,
    /// Who requested it.
    pub source: CommandSource,
    /// What was requested.
    pub command: Command,
}

impl CommandSource {
    /// Whether the operator can override the command of this source.
    ///
    /// Decisions from the `Compliance` and `Failsafe` sources cannot be overridden by the operator;
    /// this is the SHT-İHA requirement that the geofence actually
    /// blocks.
    #[must_use]
    pub fn is_operator_overridable(self) -> bool {
        matches!(self, Self::Rc | Self::GroundStation | Self::Onboard)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compliance_decision_cannot_be_overridden() {
        assert!(!CommandSource::Compliance.is_operator_overridable());
        assert!(!CommandSource::Failsafe.is_operator_overridable());
        assert!(CommandSource::Rc.is_operator_overridable());
    }

    #[test]
    fn emergency_stop_carries_confirmation() {
        // The confirmation bit is inside the type: so that "accidental EmergencyStop" is not possible.
        let c = Command::EmergencyStop { confirm: false };
        assert_eq!(c, Command::EmergencyStop { confirm: false });
        assert_ne!(c, Command::EmergencyStop { confirm: true });
    }
}
