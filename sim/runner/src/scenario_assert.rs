// SPDX-License-Identifier: BSD-3-Clause
//! `[[assert]]`: the checks, their names and their validation.

use core_types::{Event, FlightMode, Severity};
use serde::Deserialize;

use super::*;

/// `[[assert]]` entry.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assert {
    /// What is being measured.
    pub check: Check,
    /// Window start, s (inclusive).
    #[serde(default)]
    pub from_s: Option<f32>,
    /// Window end, s (inclusive).
    #[serde(default)]
    pub to_s: Option<f32>,
    /// Lower bound (inclusive).
    #[serde(default)]
    pub min: Option<f32>,
    /// Upper bound (inclusive).
    #[serde(default)]
    pub max: Option<f32>,
    /// Expected mode for `mode`.
    #[serde(default)]
    pub equals: Option<ModeName>,
    /// Sensor for `samples`.
    #[serde(default)]
    pub sensor: Option<Target>,
    /// Severity filter for `events`.
    #[serde(default)]
    pub severity: Option<SeverityName>,
    /// Event-kind filter for `events`.
    #[serde(default)]
    pub event: Option<EventName>,
    /// The window starts this long after the first touchdown inside
    /// `from_s`..`to_s`, s (0: at the contact; HL2: what the core commands
    /// at and after it); no touchdown, no steps, and the check fails. Not
    /// for the touchdown checks.
    #[serde(default)]
    pub after_touchdown_s: Option<f32>,
    /// The point `[north, east]` of the simulation origin, m, that
    /// `max_home_dist_m`, `min_home_dist_m`, `mean_home_dist_m` and
    /// `touchdown_home_dist_m` measure from instead of home (a loiter
    /// circle's centre, a landing's touchdown point).
    #[serde(default)]
    pub point_ne_m: Option<[f32; 2]>,
    /// The leg `[north0, east0, north1, east1]`, m from the simulation
    /// origin, that `max_cross_track_m` measures from.
    #[serde(default)]
    pub line_ne_m: Option<[f32; 4]>,
}

/// Check kind and the fields it accepts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Check {
    /// The mode equals `equals` throughout the window; at the last step if there is no window. Fields:
    /// `equals`, window.
    Mode,
    /// Number of events in the window; filtered by `severity` and/or `event`.
    /// Fields: `min`/`max`, `severity`, `event`, window.
    Events,
    /// Number of events dropped due to capacity overflow. Fields: `min`/`max`, window.
    DroppedEvents,
    /// Number of samples given to the core. Fields: `sensor`, `min`/`max`,
    /// window.
    Samples,
    /// Highest altitude in the window, m. Fields: `min`/`max`, window.
    MaxAltM,
    /// Lowest altitude in the window, m. Fields: `min`/`max`, window.
    MinAltM,
    /// Time of the first touchdown in the window, s; fails if there is no touchdown.
    /// Fields: `min`/`max`, window.
    TouchdownTimeS,
    /// Impact speed of the first touchdown in the window, m/s; fails if
    /// there is no touchdown. Fields: `min`/`max`, window.
    TouchdownSpeedMps,
    /// There must be no touchdown in the window. Fields: window.
    NoTouchdown,
    /// Largest motor command in the window. Fields: `min`/`max`, window.
    MaxMotorCmd,
    /// Largest true tilt (body z from the vertical) in the window,
    /// degrees. Fields: `min`/`max`, window.
    MaxTiltDeg,
    /// Largest horizontal distance from where the vehicle was at the start
    /// of the window, m. Fields: `min`/`max`, window.
    MaxDriftM,
    /// Largest heading change from the start of the window, degrees.
    /// Fields: `min`/`max`, window.
    MaxYawChangeDeg,
    /// Largest horizontal distance from home (where the vehicle starts,
    /// the simulation origin), or from `point_ne_m`, m. Fields:
    /// `min`/`max`, `point_ne_m`, window.
    MaxHomeDistM,
    /// Smallest horizontal distance from home (or from `point_ne_m`), m.
    /// Fields: `min`/`max`, `point_ne_m`, window.
    MinHomeDistM,
    /// Mean horizontal distance from home (or from `point_ne_m`) over the
    /// window, m: a circle's radius about its centre. Fields: `min`/`max`,
    /// `point_ne_m`, window.
    MeanHomeDistM,
    /// Largest horizontal distance from the leg `line_ne_m` (the segment;
    /// past an end, the distance to that end), m: a plane's cross-track
    /// error. Fields: `min`/`max`, `line_ne_m`, window.
    MaxCrossTrackM,
    /// Horizontal distance from home (or from `point_ne_m`) at the first
    /// touchdown in the window, m; fails if there is no touchdown. Fields:
    /// `min`/`max`, `point_ne_m`, window.
    TouchdownHomeDistM,
    /// Largest horizontal error of the core's position estimate against
    /// the true position, m, over the steps where the core calls its
    /// position valid; fails if it never does. Fields: `min`/`max`, window.
    MaxPosErrorM,
    /// Largest error of the core's heading estimate against the true
    /// heading, degrees, over the steps where the core calls its heading
    /// valid; fails if it never does. Fields: `min`/`max`, window.
    MaxHeadingErrorDeg,
    /// Largest error of the core's tilt estimate against the true tilt
    /// (the angle between the vertical as the estimate and as the truth
    /// see it in the body, so a heading error is left out), degrees, over the steps where the core calls its
    /// attitude valid; fails if it never does. Fields: `min`/`max`, window.
    MaxTiltErrorDeg,
    /// Largest error of the core's height (`Outputs::height_m`) against
    /// the true height above where it was armed, m, over the steps where
    /// the core calls its height valid; fails if it never does. Fields:
    /// `min`/`max`, window.
    MaxHeightErrorM,
    /// Largest commanded tilt (the core's attitude target, its body z from
    /// the vertical), degrees, over the steps where the attitude loop ran.
    /// On the simulated floor, which holds the vehicle still, this and the
    /// two below are the precondition of a tip-over the floor cannot show
    /// (HL2). Fields: `min`/`max`, window.
    MaxTiltSpDeg,
    /// Largest horizontal share of the commanded thrust: the mean motor
    /// command times the sine of the commanded tilt (1 = every motor at
    /// full command, thrust horizontal), over the steps where the attitude
    /// loop ran. Fields: `min`/`max`, window.
    MaxLateralThrust,
    /// Largest roll/pitch torque the motors applied, N·m (the plant's
    /// wrench, about body x and y). Fields: `min`/`max`, window.
    MaxTiltTorqueNm,
    /// Largest true pitch, degrees, nose up positive. Fields: `min`/`max`,
    /// window.
    MaxPitchDeg,
    /// Smallest true pitch, degrees. Fields: `min`/`max`, window.
    MinPitchDeg,
    /// Largest true roll, degrees, right wing down positive. Fields:
    /// `min`/`max`, window.
    MaxRollDeg,
    /// Smallest true roll, degrees. Fields: `min`/`max`, window.
    MinRollDeg,
    /// Largest angle of attack, degrees (a plane only; none for a quad).
    /// Fields: `min`/`max`, window.
    MaxAlphaDeg,
    /// Largest airspeed, m/s (a plane only). Fields: `min`/`max`, window.
    MaxAirspeedMps,
    /// Smallest airspeed, m/s (a plane only). Fields: `min`/`max`, window.
    MinAirspeedMps,
}

impl Check {
    const fn name(self) -> &'static str {
        match self {
            Self::Mode => "mode",
            Self::Events => "events",
            Self::DroppedEvents => "dropped_events",
            Self::Samples => "samples",
            Self::MaxAltM => "max_alt_m",
            Self::MinAltM => "min_alt_m",
            Self::TouchdownTimeS => "touchdown_time_s",
            Self::TouchdownSpeedMps => "touchdown_speed_mps",
            Self::NoTouchdown => "no_touchdown",
            Self::MaxMotorCmd => "max_motor_cmd",
            Self::MaxTiltDeg => "max_tilt_deg",
            Self::MaxDriftM => "max_drift_m",
            Self::MaxYawChangeDeg => "max_yaw_change_deg",
            Self::MaxHomeDistM => "max_home_dist_m",
            Self::MinHomeDistM => "min_home_dist_m",
            Self::MeanHomeDistM => "mean_home_dist_m",
            Self::MaxCrossTrackM => "max_cross_track_m",
            Self::TouchdownHomeDistM => "touchdown_home_dist_m",
            Self::MaxPosErrorM => "max_pos_error_m",
            Self::MaxHeadingErrorDeg => "max_heading_error_deg",
            Self::MaxTiltErrorDeg => "max_tilt_error_deg",
            Self::MaxHeightErrorM => "max_height_error_m",
            Self::MaxTiltSpDeg => "max_tilt_sp_deg",
            Self::MaxLateralThrust => "max_lateral_thrust",
            Self::MaxTiltTorqueNm => "max_tilt_torque_nm",
            Self::MaxPitchDeg => "max_pitch_deg",
            Self::MinPitchDeg => "min_pitch_deg",
            Self::MaxRollDeg => "max_roll_deg",
            Self::MinRollDeg => "min_roll_deg",
            Self::MaxAlphaDeg => "max_alpha_deg",
            Self::MaxAirspeedMps => "max_airspeed_mps",
            Self::MinAirspeedMps => "min_airspeed_mps",
        }
    }

    const fn takes_range(self) -> bool {
        !matches!(self, Self::Mode | Self::NoTouchdown)
    }
}

/// Flight mode name (same as the variant name in the core).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[allow(missing_docs, reason = "the variants mirror FlightMode one to one")]
pub enum ModeName {
    Disarmed,
    Manual,
    Stabilize,
    AltHold,
    PositionHold,
    Mission,
    ReturnToLaunch,
    Land,
    SafetyOverride,
    Hold,
    Takeoff,
}

impl ModeName {
    /// No wildcard arm: a mode added to the core does not
    /// compile until it is named here too.
    pub(super) const fn of(m: FlightMode) -> Self {
        match m {
            FlightMode::Disarmed => Self::Disarmed,
            FlightMode::Manual => Self::Manual,
            FlightMode::Stabilize => Self::Stabilize,
            FlightMode::AltHold => Self::AltHold,
            FlightMode::PositionHold => Self::PositionHold,
            FlightMode::Mission => Self::Mission,
            FlightMode::ReturnToLaunch => Self::ReturnToLaunch,
            FlightMode::Land => Self::Land,
            FlightMode::SafetyOverride => Self::SafetyOverride,
            FlightMode::Hold => Self::Hold,
            FlightMode::Takeoff => Self::Takeoff,
        }
    }

    pub(super) const fn mode(self) -> FlightMode {
        match self {
            Self::Disarmed => FlightMode::Disarmed,
            Self::Manual => FlightMode::Manual,
            Self::Stabilize => FlightMode::Stabilize,
            Self::AltHold => FlightMode::AltHold,
            Self::PositionHold => FlightMode::PositionHold,
            Self::Mission => FlightMode::Mission,
            Self::ReturnToLaunch => FlightMode::ReturnToLaunch,
            Self::Land => FlightMode::Land,
            Self::SafetyOverride => FlightMode::SafetyOverride,
            Self::Hold => FlightMode::Hold,
            Self::Takeoff => FlightMode::Takeoff,
        }
    }
}

/// Event severity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
#[allow(missing_docs, reason = "the variants mirror Severity one to one")]
pub enum SeverityName {
    Info,
    Warning,
    Critical,
}

impl SeverityName {
    pub(super) const fn of(s: Severity) -> Self {
        match s {
            Severity::Info => Self::Info,
            Severity::Warning => Self::Warning,
            Severity::Critical => Self::Critical,
        }
    }
}

/// Event kind name (same as the `Event` variant name in the core).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[allow(missing_docs, reason = "the variants mirror Event one to one")]
pub enum EventName {
    ModeChanged,
    ArmRejected,
    CommandRejected,
    SensorRejected,
    SensorTimeout,
    GeofenceBreach,
    EstimatorDiverged,
    ActuatorSaturated,
    LoopOverrun,
    ParamRejected,
    TimeRegression,
    HeadingReset,
    RcLost,
    RcRestored,
    RemoteIdFailed,
    GeofenceRestored,
    MissionAccepted,
    MissionRejected,
    MissionItemStarted,
    MissionFinished,
    GyroCalibration,
    AccelCalSide,
    AccelCalibration,
    HoverThrustLearned,
    BatteryDetected,
    BatteryWarning,
    BatteryCritical,
    MagCalProgress,
    MagCalibration,
    GroundStationLost,
    GroundStationRestored,
    ThrustHopStarted,
    ThrustHopEnded,
    TiltCutoff,
    ArmedWithoutPosition,
    HomeSetInAir,
    GeofenceEscalated,
    ReturnStalled,
    RunawayTakeoff,
    NoTakeoff,
    Impact,
    UpsideDown,
    CompassInconsistent,
    PositionReset,
}

impl EventName {
    /// No wildcard arm: see [`ModeName::of`].
    pub(super) const fn of(e: &Event) -> Self {
        match e {
            Event::ModeChanged { .. } => Self::ModeChanged,
            Event::ArmRejected { .. } => Self::ArmRejected,
            Event::CommandRejected { .. } => Self::CommandRejected,
            Event::SensorRejected { .. } => Self::SensorRejected,
            Event::SensorTimeout { .. } => Self::SensorTimeout,
            Event::GeofenceBreach { .. } => Self::GeofenceBreach,
            Event::EstimatorDiverged { .. } => Self::EstimatorDiverged,
            Event::ActuatorSaturated => Self::ActuatorSaturated,
            Event::LoopOverrun { .. } => Self::LoopOverrun,
            Event::ParamRejected { .. } => Self::ParamRejected,
            Event::TimeRegression { .. } => Self::TimeRegression,
            Event::HeadingReset { .. } => Self::HeadingReset,
            Event::RcLost => Self::RcLost,
            Event::RcRestored => Self::RcRestored,
            Event::RemoteIdFailed => Self::RemoteIdFailed,
            Event::GeofenceRestored => Self::GeofenceRestored,
            Event::MissionAccepted { .. } => Self::MissionAccepted,
            Event::MissionRejected { .. } => Self::MissionRejected,
            Event::MissionItemStarted { .. } => Self::MissionItemStarted,
            Event::MissionFinished => Self::MissionFinished,
            Event::GyroCalibration { .. } => Self::GyroCalibration,
            Event::AccelCalSide { .. } => Self::AccelCalSide,
            Event::AccelCalibration { .. } => Self::AccelCalibration,
            Event::HoverThrustLearned { .. } => Self::HoverThrustLearned,
            Event::BatteryDetected { .. } => Self::BatteryDetected,
            Event::BatteryWarning { .. } => Self::BatteryWarning,
            Event::BatteryCritical { .. } => Self::BatteryCritical,
            Event::MagCalProgress { .. } => Self::MagCalProgress,
            Event::MagCalibration { .. } => Self::MagCalibration,
            Event::GroundStationLost => Self::GroundStationLost,
            Event::GroundStationRestored => Self::GroundStationRestored,
            Event::ThrustHopStarted { .. } => Self::ThrustHopStarted,
            Event::ThrustHopEnded { .. } => Self::ThrustHopEnded,
            Event::TiltCutoff { .. } => Self::TiltCutoff,
            Event::ArmedWithoutPosition => Self::ArmedWithoutPosition,
            Event::HomeSetInAir => Self::HomeSetInAir,
            Event::GeofenceEscalated { .. } => Self::GeofenceEscalated,
            Event::ReturnStalled { .. } => Self::ReturnStalled,
            Event::RunawayTakeoff { .. } => Self::RunawayTakeoff,
            Event::NoTakeoff => Self::NoTakeoff,
            Event::Impact { .. } => Self::Impact,
            Event::UpsideDown => Self::UpsideDown,
            Event::CompassInconsistent => Self::CompassInconsistent,
            Event::PositionReset { .. } => Self::PositionReset,
        }
    }
}

impl Assert {
    pub(super) fn validate(&self) -> Result<(), String> {
        let c = self.check;
        let reject = |field: &str, present: bool| {
            if present {
                Err(format!("{field} is not used for {}", c.name()))
            } else {
                Ok(())
            }
        };
        reject("equals", self.equals.is_some() && c != Check::Mode)?;
        reject("sensor", self.sensor.is_some() && c != Check::Samples)?;
        reject("severity", self.severity.is_some() && c != Check::Events)?;
        reject("event", self.event.is_some() && c != Check::Events)?;
        reject(
            "min/max",
            !c.takes_range() && (self.min.is_some() || self.max.is_some()),
        )?;
        reject(
            "after_touchdown_s",
            self.after_touchdown_s.is_some()
                && matches!(
                    c,
                    Check::TouchdownTimeS
                        | Check::TouchdownSpeedMps
                        | Check::NoTouchdown
                        | Check::TouchdownHomeDistM
                ),
        )?;
        reject(
            "point_ne_m",
            self.point_ne_m.is_some()
                && !matches!(
                    c,
                    Check::MaxHomeDistM
                        | Check::MinHomeDistM
                        | Check::MeanHomeDistM
                        | Check::TouchdownHomeDistM
                ),
        )?;
        reject(
            "line_ne_m",
            self.line_ne_m.is_some() && c != Check::MaxCrossTrackM,
        )?;
        if c == Check::MaxCrossTrackM && self.line_ne_m.is_none() {
            return Err("max_cross_track_m requires line_ne_m".into());
        }
        if self
            .point_ne_m
            .is_some_and(|p| !p.iter().all(|v| v.is_finite()))
            || self
                .line_ne_m
                .is_some_and(|l| !l.iter().all(|v| v.is_finite()))
        {
            return Err("point_ne_m and line_ne_m must be finite".into());
        }
        if c == Check::Mode && self.equals.is_none() {
            return Err("mode requires equals".into());
        }
        if c == Check::Samples && self.sensor.is_none() {
            return Err("samples requires sensor".into());
        }
        if c.takes_range() && self.min.is_none() && self.max.is_none() {
            return Err(format!("{} requires min or max", c.name()));
        }
        if self
            .after_touchdown_s
            .is_some_and(|d| !(0.0..=60.0).contains(&d))
        {
            return Err("after_touchdown_s must be within 0..60 s".into());
        }
        if [self.min, self.max, self.from_s, self.to_s]
            .into_iter()
            .flatten()
            .any(|v| !v.is_finite())
        {
            return Err("numeric fields must be finite".into());
        }
        if let (Some(a), Some(b)) = (self.min, self.max)
            && a > b
        {
            return Err(format!("min > max: {a} > {b}"));
        }
        if let (Some(a), Some(b)) = (self.from_s, self.to_s)
            && a > b
        {
            return Err(format!("from_s > to_s: {a} > {b}"));
        }
        Ok(())
    }

    pub(super) fn in_window(&self, t_s: f32) -> bool {
        self.from_s.is_none_or(|a| t_s >= a) && self.to_s.is_none_or(|b| t_s <= b)
    }

    pub(super) fn describe(&self) -> String {
        let mut s = String::from(self.check.name());
        if let Some(m) = self.equals {
            s += &format!(" == {m:?}");
        }
        if let Some(x) = self.sensor {
            s += &format!(" [{}]", x.name());
        }
        if let Some(x) = self.event {
            s += &format!(" [{x:?}]");
        }
        if let Some(x) = self.severity {
            s += &format!(" [{x:?}]");
        }
        if let Some(d) = self.after_touchdown_s {
            s += &format!(" [from touchdown + {d} s]");
        }
        if let Some([n, e]) = self.point_ne_m {
            s += &format!(" [from {n}, {e}]");
        }
        if let Some([n0, e0, n1, e1]) = self.line_ne_m {
            s += &format!(" [leg {n0}, {e0} to {n1}, {e1}]");
        }
        match (self.min, self.max) {
            (Some(a), Some(b)) => s += &format!(" ∈ [{a}, {b}]"),
            (Some(a), None) => s += &format!(" ≥ {a}"),
            (None, Some(b)) => s += &format!(" ≤ {b}"),
            (None, None) => {}
        }
        if self.from_s.is_some() || self.to_s.is_some() {
            let f = |v: Option<f32>, d: &str| v.map_or_else(|| d.to_string(), |x| format!("{x}"));
            s += &format!(" @ {}..{} s", f(self.from_s, "start"), f(self.to_s, "end"));
        }
        s
    }
}
