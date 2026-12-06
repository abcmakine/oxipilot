// SPDX-License-Identifier: BSD-3-Clause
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
///
/// The discriminant is the mode's code: the heartbeat's `custom_mode`, the
/// `DO_SET_MODE` param2 and the `RC_MODEn` values (`oxi_mavlink::custom_mode`
/// names the same numbers; a test in the SITL holds them equal). It is
/// also the declaration index, the tag in the log schema. These numbers
/// are a contract with the ground station: they are written here only.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum FlightMode {
    /// Motors locked, actuators in the safe state.
    #[default]
    Disarmed = 0,
    /// Manual: operator input goes directly to the control layer.
    Manual = 1,
    /// Attitude stabilization.
    Stabilize = 2,
    /// Altitude (air) or depth (underwater) hold.
    AltHold = 3,
    /// Position hold.
    PositionHold = 4,
    /// Autonomous mission following.
    Mission = 5,
    /// Return to the take-off point.
    ReturnToLaunch = 6,
    /// Landing (air) or stopping (ground/sea).
    Land = 7,
    /// Safe mode forced by the compliance module or failsafe.
    ///
    /// The operator can leave this mode only after the triggering condition
    /// has gone away; this is the mode-layer counterpart of the requirement that the
    /// geofence "actually prevents" and not only "warns".
    SafetyOverride = 8,
    /// Hold: loiter at the point where it was selected, or where a
    /// reposition put it (PX4's AUTO_LOITER; ADR-0057 NP4).
    Hold = 9,
    /// Automatic take-off: climb in place to `TKO_ALT_MAX` above home,
    /// then Hold there (PX4's AUTO_TAKEOFF; ADR-0057 NP4).
    Takeoff = 10,
}

impl FlightMode {
    /// Every mode in code order: `ALL[m.code()] == m`.
    pub const ALL: [Self; 11] = [
        Self::Disarmed,
        Self::Manual,
        Self::Stabilize,
        Self::AltHold,
        Self::PositionHold,
        Self::Mission,
        Self::ReturnToLaunch,
        Self::Land,
        Self::SafetyOverride,
        Self::Hold,
        Self::Takeoff,
    ];

    /// The mode's code (the heartbeat's `custom_mode`).
    #[must_use]
    pub const fn code(self) -> u32 {
        self as u32
    }

    /// The mode of a reported code; `None` for a code no mode has.
    #[must_use]
    pub const fn from_code(c: u32) -> Option<Self> {
        if (c as usize) < Self::ALL.len() {
            Some(Self::ALL[c as usize])
        } else {
            None
        }
    }

    /// Whether an operator can ask for this mode (a `DO_SET_MODE`, an
    /// `RC_MODEn` position). `Disarmed` is reached by a disarm, never by a
    /// mode request; `SafetyOverride` is forced, never asked for.
    #[must_use]
    pub const fn is_selectable(self) -> bool {
        match self {
            Self::Manual
            | Self::Stabilize
            | Self::AltHold
            | Self::PositionHold
            | Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::Hold
            | Self::Takeoff => true,
            Self::Disarmed | Self::SafetyOverride => false,
        }
    }

    /// The mode an operator's code asks for (an `RC_MODEn` value):
    /// `None` for a negative or unknown code and for a mode that is not
    /// [selectable](Self::is_selectable). Code 0 never disarms.
    #[must_use]
    #[inline]
    pub const fn from_selected_code(c: i32) -> Option<Self> {
        if c < 0 {
            return None;
        }
        #[allow(clippy::cast_sign_loss, reason = "not negative, checked above")]
        match Self::from_code(c as u32) {
            Some(m) if m.is_selectable() => Some(m),
            Some(_) | None => None,
        }
    }

    /// The mode a `DO_SET_MODE` asks for, its param2 (`custom_mode`):
    /// `None` (the command is refused) for a value that is not a number,
    /// not an exact integer, negative, unknown, or a mode that is not
    /// [selectable](Self::is_selectable). A malformed request never
    /// disarms.
    #[must_use]
    pub fn from_set_mode(param2: f32) -> Option<Self> {
        // NaN fails both comparisons; the range keeps the cast exact.
        if !(0.0..=255.0).contains(&param2) {
            return None;
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "in 0..=255, checked above"
        )]
        let code = param2 as u8;
        #[allow(clippy::float_cmp, reason = "exact integer check")]
        if f32::from(code) != param2 {
            return None;
        }
        Self::from_selected_code(i32::from(code))
    }

    /// Whether the motors are allowed to spin in this mode.
    #[must_use]
    pub fn allows_armed(self) -> bool {
        !matches!(self, Self::Disarmed)
    }

    /// Whether this mode can be sustained without operator input (whether it is an autonomous mode).
    #[must_use]
    pub fn is_autonomous(self) -> bool {
        match self {
            Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::SafetyOverride
            | Self::Hold
            | Self::Takeoff => true,
            Self::Disarmed
            | Self::Manual
            | Self::Stabilize
            | Self::AltHold
            | Self::PositionHold => false,
        }
    }

    /// Whether the operator flies this mode with the sticks (Manual,
    /// Stabilize, AltHold, PositionHold), as opposed to an automatic mode.
    #[must_use]
    pub const fn is_operator(self) -> bool {
        match self {
            Self::Manual | Self::Stabilize | Self::AltHold | Self::PositionHold => true,
            Self::Disarmed
            | Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::SafetyOverride
            | Self::Hold
            | Self::Takeoff => false,
        }
    }

    /// Whether the throttle stick is the thrust in this mode (Manual,
    /// Stabilize), not a climb rate or an automatic setpoint.
    #[must_use]
    pub const fn has_manual_throttle(self) -> bool {
        match self {
            Self::Manual | Self::Stabilize => true,
            Self::Disarmed
            | Self::AltHold
            | Self::PositionHold
            | Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::SafetyOverride
            | Self::Hold
            | Self::Takeoff => false,
        }
    }

    /// Whether the yaw stick is a rate and no heading is held (Stabilize,
    /// AltHold).
    #[must_use]
    pub const fn is_yaw_rate_only(self) -> bool {
        match self {
            Self::Stabilize | Self::AltHold => true,
            Self::Disarmed
            | Self::Manual
            | Self::PositionHold
            | Self::Mission
            | Self::ReturnToLaunch
            | Self::Land
            | Self::SafetyOverride
            | Self::Hold
            | Self::Takeoff => false,
        }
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
            | Self::SafetyOverride
            | Self::Hold
            | Self::Takeoff => ControlMode::PositionControl,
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
    fn every_code_decodes_to_its_mode() {
        for (i, m) in FlightMode::ALL.iter().enumerate() {
            assert_eq!(m.code() as usize, i);
            assert_eq!(FlightMode::from_code(m.code()), Some(*m));
        }
        assert_eq!(FlightMode::from_code(11), None);
        assert_eq!(FlightMode::from_code(u32::MAX), None);
    }

    #[test]
    fn set_mode_accepts_the_selectable_modes() {
        assert_eq!(FlightMode::from_set_mode(1.0), Some(FlightMode::Manual));
        assert_eq!(FlightMode::from_set_mode(3.0), Some(FlightMode::AltHold));
        assert_eq!(FlightMode::from_set_mode(7.0), Some(FlightMode::Land));
        assert_eq!(FlightMode::from_set_mode(9.0), Some(FlightMode::Hold));
        assert_eq!(FlightMode::from_set_mode(10.0), Some(FlightMode::Takeoff));
    }

    #[test]
    fn hold_and_takeoff_are_automatic_position_modes() {
        for m in [FlightMode::Hold, FlightMode::Takeoff] {
            assert!(m.is_autonomous() && !m.is_operator() && m.is_selectable());
            assert_eq!(m.required_control(), ControlMode::PositionControl);
        }
    }

    #[test]
    fn set_mode_nan_is_refused_not_disarmed() {
        assert_eq!(FlightMode::from_set_mode(f32::NAN), None);
        assert_eq!(FlightMode::from_set_mode(f32::INFINITY), None);
        assert_eq!(FlightMode::from_set_mode(f32::NEG_INFINITY), None);
    }

    #[test]
    fn set_mode_negative_is_refused_not_disarmed() {
        assert_eq!(FlightMode::from_set_mode(-1.0), None);
        assert_eq!(FlightMode::from_set_mode(-0.5), None);
        assert_eq!(FlightMode::from_selected_code(-1), None);
        assert_eq!(FlightMode::from_selected_code(i32::MIN), None);
    }

    #[test]
    fn set_mode_zero_does_not_disarm() {
        assert_eq!(FlightMode::from_set_mode(0.0), None);
        assert_eq!(FlightMode::from_set_mode(-0.0), None);
        assert_eq!(FlightMode::from_selected_code(0), None);
    }

    #[test]
    fn set_mode_unknown_or_forced_mode_is_refused() {
        // 8 is SafetyOverride: forced, never asked for.
        assert_eq!(FlightMode::from_set_mode(8.0), None);
        assert_eq!(FlightMode::from_set_mode(11.0), None);
        assert_eq!(FlightMode::from_set_mode(1e9), None);
        assert_eq!(FlightMode::from_selected_code(11), None);
        assert_eq!(FlightMode::from_selected_code(i32::MAX), None);
    }

    #[test]
    fn set_mode_fraction_is_refused_not_truncated() {
        assert_eq!(FlightMode::from_set_mode(2.5), None);
        assert_eq!(FlightMode::from_set_mode(0.9), None);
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
