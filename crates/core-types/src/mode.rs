// SPDX-License-Identifier: GPL-3.0-or-later
//! Flight/drive/navigation modes.
//!
//! Modes are named domain-independently: the same enum is used for air, ground and sea
//! vehicles. Whether a mode is meaningful on that vehicle type
//! comes from the vehicle plugin's [`crate::vehicle_spec::DofSpec`] definition; for example,
//! `AltHold` is accepted only on vehicles that have vertical freedom.

/// Which quantity the vehicle controls: the lower layer of the mode hierarchy.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum ControlMode {
    /// Actuators are driven directly; estimation/control are not active.
    /// Only for ground testing and calibration.
    #[default]
    Passthrough,
    /// Angular-rate control (acro).
    RateControl,
    /// Attitude control.
    AttitudeControl,
    /// Speed control.
    VelocityControl,
    /// Position control.
    PositionControl,
}

/// The mode the operator sees.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum FlightMode {
    /// Motors locked, actuators in the safe state.
    #[default]
    Disarmed,
    /// Manual: operator input goes directly to the control layer.
    Manual,
    /// Attitude stabilization.
    Stabilize,
    /// Altitude (air) or depth (underwater) hold.
    AltHold,
    /// Position hold.
    PositionHold,
    /// Autonomous mission following.
    Mission,
    /// Return to the take-off point.
    ReturnToLaunch,
    /// Landing (air) or stopping (ground/sea).
    Land,
    /// Safe mode forced by the compliance module or failsafe.
    ///
    /// The operator can leave this mode only after the triggering condition
    /// has gone away; this is the mode-layer counterpart of the requirement that the
    /// geofence "actually prevents" and not only "warns".
    SafetyOverride,
}

impl FlightMode {
    /// Whether the motors are allowed to spin in this mode.
    #[must_use]
    pub fn allows_armed(self) -> bool {
        !matches!(self, Self::Disarmed)
    }

    /// Whether this mode can be sustained without operator input (whether it is an autonomous mode).
    #[must_use]
    pub fn is_autonomous(self) -> bool {
        matches!(
            self,
            Self::Mission | Self::ReturnToLaunch | Self::Land | Self::SafetyOverride
        )
    }

    /// The lowest control layer this mode requires.
    ///
    /// The estimator uses this information to decide which measurement models
    /// are mandatory: `PositionHold` cannot be accepted without GNSS or an equivalent
    /// position source.
    #[must_use]
    pub fn required_control(self) -> ControlMode {
        match self {
            Self::Disarmed => ControlMode::Passthrough,
            Self::Manual => ControlMode::RateControl,
            Self::Stabilize => ControlMode::AttitudeControl,
            Self::AltHold => ControlMode::VelocityControl,
            Self::PositionHold
            | Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::SafetyOverride => ControlMode::PositionControl,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disarmed_is_default_and_locked() {
        assert_eq!(FlightMode::default(), FlightMode::Disarmed);
        assert!(!FlightMode::Disarmed.allows_armed());
        assert!(FlightMode::Stabilize.allows_armed());
    }

    #[test]
    fn autonomous_modes() {
        assert!(FlightMode::Mission.is_autonomous());
        assert!(FlightMode::SafetyOverride.is_autonomous());
        assert!(!FlightMode::Stabilize.is_autonomous());
    }

    #[test]
    fn mode_control_requirement() {
        assert_eq!(
            FlightMode::PositionHold.required_control(),
            ControlMode::PositionControl
        );
        assert_eq!(
            FlightMode::Stabilize.required_control(),
            ControlMode::AttitudeControl
        );
    }
}
