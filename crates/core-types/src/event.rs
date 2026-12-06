// SPDX-License-Identifier: BSD-3-Clause
//! Events and the fixed-capacity event queue.
//!
//! Because the core does no I/O (ADR-0003), it returns the "something happened" information in
//! `Outputs`. The platform layer forwards it to telemetry and the log.
//!
//! When capacity is exceeded, **the oldest event is not dropped and the counter is not reset**: the overflow
//! counter is reported. An event silently disappearing is the worst
//! scenario in accident analysis; the fact that "the log is incomplete" is itself data.

use crate::limits::MAX_EVENTS_PER_STEP;
use crate::param::ParamId;
use crate::sensor::SensorId;
use crate::time::Timestamp;

/// Event severity.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Severity {
    /// Information.
    Info,
    /// Needs attention but flight can continue.
    Warning,
    /// Affects flight safety; failsafe may have been engaged.
    Critical,
}

/// Events the core reports.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum Event {
    /// Mode changed.
    ModeChanged {
        /// Previous mode.
        from: crate::mode::FlightMode,
        /// New mode.
        to: crate::mode::FlightMode,
    },
    /// Arm request rejected.
    ArmRejected {
        /// Machine-readable rejection reason.
        reason: RejectReason,
    },
    /// Command rejected.
    CommandRejected {
        /// Rejection reason.
        reason: RejectReason,
    },
    /// A sensor sample was not fed to the estimator because it was outside the plausible range.
    SensorRejected {
        /// Which sensor.
        id: SensorId,
        /// Sensor kind tag.
        kind: SensorKind,
    },
    /// No data arrived from a sensor within the expected time.
    SensorTimeout {
        /// Which sensor.
        id: SensorId,
        /// Sensor kind tag.
        kind: SensorKind,
    },
    /// The geofence boundary was violated, or the violation was prevented.
    GeofenceBreach {
        /// Index of the violated zone.
        zone: u8,
    },
    /// The estimator failed its health check and started again from
    /// nothing: the attitude, heading and position are re-initialised.
    EstimatorDiverged {
        /// Which check failed.
        reason: RestartReason,
        /// Restarts since power-up, this one included (saturates).
        count: u16,
    },
    /// Actuator saturation continues: the requested force cannot be produced.
    ActuatorSaturated,
    /// The estimator reset its position (and velocity) to GNSS after a
    /// long refusal; the filter kept running (until 2026-12-02 this was
    /// reported as `EstimatorDiverged`).
    PositionReset {
        /// Horizontal distance the estimate moved, m (saturates).
        moved_m: u16,
    },
    /// The control loop missed its period.
    ///
    /// This is the real fault the SIH timing test catches: "the code is correct but
    /// cannot keep up with the loop".
    LoopOverrun {
        /// How late it was, microseconds.
        overrun_us: u32,
    },
    /// Parameter change rejected (type mismatch or out of range).
    ParamRejected {
        /// Which parameter.
        id: ParamId,
    },
    /// `step()` was called with a timestamp older than the previous one.
    ///
    /// The monotonic clock going backwards is a fault in the platform layer (overflow,
    /// wrong clock source, corrupt log in replay). The core does not advance its state
    /// in this step; integrating with a time that goes backwards corrupts the estimate.
    TimeRegression {
        /// How far back it went, microseconds (saturates at the u32 limit).
        by_us: u32,
    },
    /// The accelerometer calibration measured one side.
    AccelCalSide {
        /// Which: 0 level, 1 upside down, 2 nose up, 3 nose down, 4 left
        /// side down, 5 right side down.
        side: u8,
        /// Bit per side measured so far.
        done: u8,
    },
    /// The accelerometer calibration (`Command::CalibrateAccel`) ended.
    AccelCalibration {
        /// All six sides gave a plausible result and `ACC_OFF_*` /
        /// `ACC_SCALE_*` hold it (not saved yet); `false`: timed out,
        /// armed, or the readings are not a sane accelerometer.
        ok: bool,
    },
    /// The compass calibration got the readings of one more octant.
    MagCalProgress {
        /// Bit per octant complete (all eight: the fit follows).
        done: u8,
    },
    /// The compass calibration (`Command::CalibrateMag`) ended.
    MagCalibration {
        /// How; only `Done` changed `MAG_OFF_*` / `MAG_SCALE_*` (not saved
        /// yet).
        outcome: MagCalOutcome,
        /// Field strength after the calibration, mG (0 unless `Done`).
        field_mg: u16,
    },
    /// A gyro calibration (`Command::CalibrateGyro`) ended.
    GyroCalibration {
        /// The vehicle stayed still and the estimator took the new bias;
        /// `false`: it moved (or armed) and nothing changed.
        ok: bool,
    },
    /// The estimator reset the heading (yaw) to the magnetometer: the
    /// compass's first heading, or a compass refused for a long time whose
    /// readings were consistent (the heading had drifted).
    HeadingReset {
        /// The change of the heading, new minus old, degrees (±180).
        delta_deg: i16,
    },
    /// The compass was refused long enough for a heading reset but its
    /// readings were inconsistent (they wandered as the vehicle turned, or
    /// the field strength is no Earth field): the heading was kept on the
    /// gyro. Once, when the estimator starts to distrust the compass.
    CompassInconsistent,
    /// The Remote ID transmitter failed or went silent (was broadcasting).
    RemoteIdFailed,
    /// The vehicle is back inside the geofence after a breach.
    GeofenceRestored,
    /// An uploaded mission was stored.
    MissionAccepted {
        /// Number of items.
        count: u16,
    },
    /// An uploaded mission was refused; the stored one is unchanged.
    MissionRejected {
        /// Why.
        reason: crate::mission::MissionError,
    },
    /// The mission advanced to item `index` (MAVLink MISSION_CURRENT).
    MissionItemStarted {
        /// Item index.
        index: u16,
    },
    /// The last mission item was completed; the vehicle holds position.
    MissionFinished,
    /// The vehicle disarmed after a flight that learned its hover thrust;
    /// `THR_HOVER` now holds it (in effect from the next arm) and the
    /// platform saves it (B5, ADR-0030).
    HoverThrustLearned {
        /// Normalised collective that holds a hover.
        hover: f32,
    },
    /// A battery was found: `cells` from `BAT_CELLS`, or counted from the
    /// voltage when `BAT_CELLS` is 0.
    BatteryDetected {
        /// Cells in series.
        cells: u8,
        /// The (filtered) pack voltage it was found at, volts.
        voltage_v: f32,
    },
    /// The filtered pack voltage stayed under `BAT_WARN_V` per cell
    /// (raised once per battery).
    BatteryWarning {
        /// Filtered pack voltage, volts.
        voltage_v: f32,
    },
    /// The filtered pack voltage stayed under `BAT_CRIT_V` per cell
    /// (raised once per battery); in the air `BAT_CRIT_ACT` acts.
    BatteryCritical {
        /// Filtered pack voltage, volts.
        voltage_v: f32,
    },
    /// RC link lost.
    RcLost,
    /// RC link restored.
    RcRestored,
    /// The ground station's heartbeat stopped while armed with `RC_NEED`
    /// 0 (the ground station is the supervising link); the failsafe acts
    /// as for an RC loss.
    GroundStationLost,
    /// The ground station's heartbeat is back after a loss.
    GroundStationRestored,
    /// A thrust hop (`Command::ThrustHop`) started, with the arguments in
    /// effect after the core's clamping.
    ThrustHopStarted {
        /// Level motor command the hop ramps to, `[0, 1]`.
        ceiling: f32,
        /// Ramp time, s.
        ramp_s: f32,
        /// Hold time, s.
        hold_s: f32,
    },
    /// A thrust hop ended or started its ramp down early, and why. The
    /// disarm follows when the ramp down reaches idle (`ModeChanged`); with
    /// `Disarmed` and `ModeChanged` the motors stopped at once.
    ThrustHopEnded {
        /// Why.
        reason: HopEnd,
    },
    /// The tilt cut-off stopped the motors: armed in a self-levelling mode,
    /// the vehicle was tilted beyond the limit for the cut-off time (it
    /// tipped over or crashed).
    TiltCutoff {
        /// Tilt when it acted, degrees (saturates at 180).
        tilt_deg: u8,
    },
    /// Armed without a horizontal position (ADR-0035 amendment): no home,
    /// so the horizontal fence and Return are unavailable until a position
    /// arrives; the ceiling works from the arming point.
    ArmedWithoutPosition,
    /// A position arrived in the air after an arm without one: home is set
    /// where the vehicle is now (not the take-off point) and the horizontal
    /// fence acts from here.
    HomeSetInAir,
    /// The fence action did not bring the vehicle back (ADR-0035
    /// amendment D7c): it got `FENCE_BACKUP_M` (20 m) further out through
    /// this zone than where the breach was found, or than where it last
    /// escalated (ArduPilot's backup fence). The first time the action
    /// becomes the forced landing; a forced landing still going out
    /// descends level, without the position loop. Never a motor cut.
    GeofenceEscalated {
        /// The zone (`GeofenceConfig::ZONE_*`).
        zone: u8,
        /// It now descends level (the forced landing went on going out).
        level: bool,
    },
    /// A Return made no progress for its bounded time and lands where it
    /// is (D7c, Betaflight's and INAV's sanity checks): `climbing` its
    /// climb gained nothing; otherwise it got no closer to home.
    ReturnStalled {
        /// The climb stalled, not the way home.
        climbing: bool,
    },
    /// The runaway take-off guard disarmed (always on, every mode): before
    /// it deactivated in steady flight, an axis' rate-loop torque stayed at
    /// 60 % of full authority or more while the vehicle turned about it
    /// (15 deg/s roll or pitch, 50 deg/s yaw) for 75 ms. A wrong motor
    /// order or direction, a wrong board rotation.
    RunawayTakeoff {
        /// The axis: 0 roll, 1 pitch, 2 yaw.
        axis: u8,
    },
    /// `CRASH_GND` 1 and above: no take-off within 10 s of arming, so the
    /// vehicle disarmed (PX4's preflight inaction).
    NoTakeoff,
    /// `CRASH_GND` 2 and above: an impact (a sharp accelerometer jerk with
    /// the throttle stick at the bottom and the other sticks centred, after
    /// the take-off). At 2 it latched landed, at 3 it disarmed.
    Impact {
        /// Jerk of the filtered specific force, g/s (saturates).
        jerk_gps: u16,
        /// It disarmed (`CRASH_GND` 3) rather than latching landed.
        disarmed: bool,
    },
    /// `CRASH_GND` 2 and above: the vehicle lay upside down (tilt beyond
    /// 90 degrees, still, at 1 g, throttle stick at the bottom) for 1 s, so
    /// it disarmed.
    UpsideDown,
}

/// Why the estimator started again. The numbers are part of the log
/// schema.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum RestartReason {
    /// A state or covariance entry was not finite.
    NotFinite = 0,
    /// A variance went negative.
    NegativeVariance = 1,
    /// The tilt variance passed its limit.
    Tilt = 2,
    /// The heading variance passed its limit.
    Heading = 3,
    /// The velocity, or its variance, passed its limit.
    Velocity = 4,
    /// The position, or its variance, passed its limit.
    Position = 5,
}

impl RestartReason {
    /// Every reason, in code order.
    pub const ALL: [Self; 6] = [
        Self::NotFinite,
        Self::NegativeVariance,
        Self::Tilt,
        Self::Heading,
        Self::Velocity,
        Self::Position,
    ];

    /// The reason of a code, if it is one.
    #[must_use]
    pub fn from_code(c: u8) -> Option<Self> {
        Self::ALL.into_iter().find(|o| *o as u8 == c)
    }

    /// A short lower-case name for a status text.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::NotFinite => "not finite",
            Self::NegativeVariance => "negative variance",
            Self::Tilt => "tilt",
            Self::Heading => "heading",
            Self::Velocity => "velocity",
            Self::Position => "position",
        }
    }
}

/// Why a thrust hop ended. The numbers are part of the log schema.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum HopEnd {
    /// The hold time ran out: the planned ramp down.
    Completed = 0,
    /// A `Land` command: ramp down from the current thrust.
    Land = 1,
    /// The supervising link (ground station, or RC when it supervises) was
    /// lost: ramp down.
    LinkLost = 2,
    /// The battery reached its critical level: ramp down.
    BatteryCritical = 3,
    /// The attitude estimate was lost: ramp down with rate damping only.
    AttitudeLost = 4,
    /// The vehicle disarmed (disarm, forced disarm, kill switch, the bench
    /// time limit, the tilt cut-off): the motors stopped at once.
    Disarmed = 5,
    /// Another mode took over (a mode command, the geofence): the hop is
    /// dropped and that mode flies.
    ModeChanged = 6,
}

impl HopEnd {
    /// Every reason, in code order.
    pub const ALL: [Self; 7] = [
        Self::Completed,
        Self::Land,
        Self::LinkLost,
        Self::BatteryCritical,
        Self::AttitudeLost,
        Self::Disarmed,
        Self::ModeChanged,
    ];

    /// The reason of a code, if it is one.
    #[must_use]
    pub fn from_code(c: u8) -> Option<Self> {
        Self::ALL.into_iter().find(|o| *o as u8 == c)
    }
}

impl Event {
    /// Severity of the event.
    #[must_use]
    pub fn severity(&self) -> Severity {
        match self {
            Self::ModeChanged { .. }
            | Self::RcRestored
            | Self::GroundStationRestored
            | Self::GeofenceRestored
            | Self::MissionAccepted { .. }
            | Self::MissionItemStarted { .. }
            | Self::MissionFinished
            | Self::AccelCalSide { .. }
            | Self::HoverThrustLearned { .. }
            | Self::BatteryDetected { .. }
            | Self::ThrustHopStarted { .. }
            | Self::ThrustHopEnded {
                reason: HopEnd::Completed | HopEnd::Land,
            }
            | Self::AccelCalibration { ok: true }
            | Self::MagCalProgress { .. }
            | Self::MagCalibration {
                outcome: MagCalOutcome::Done,
                ..
            }
            | Self::NoTakeoff
            | Self::GyroCalibration { ok: true } => Severity::Info,
            Self::ArmRejected { .. }
            | Self::CommandRejected { .. }
            | Self::SensorRejected { .. }
            | Self::ParamRejected { .. }
            | Self::ActuatorSaturated
            | Self::HeadingReset { .. }
            | Self::CompassInconsistent
            | Self::GyroCalibration { ok: false }
            | Self::AccelCalibration { ok: false }
            | Self::MagCalibration { .. }
            | Self::MissionRejected { .. }
            | Self::ThrustHopEnded { .. }
            | Self::BatteryWarning { .. }
            | Self::ArmedWithoutPosition
            | Self::Impact { .. }
            | Self::UpsideDown
            | Self::HomeSetInAir => Severity::Warning,
            Self::SensorTimeout { .. }
            | Self::GeofenceBreach { .. }
            | Self::EstimatorDiverged { .. }
            | Self::PositionReset { .. }
            | Self::LoopOverrun { .. }
            | Self::TimeRegression { .. }
            | Self::RcLost
            | Self::GroundStationLost
            | Self::RemoteIdFailed
            | Self::TiltCutoff { .. }
            | Self::GeofenceEscalated { .. }
            | Self::ReturnStalled { .. }
            | Self::RunawayTakeoff { .. }
            | Self::BatteryCritical { .. } => Severity::Critical,
        }
    }
}

/// How a compass calibration ended. The numbers are part of the log
/// schema.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum MagCalOutcome {
    /// The fit is good and the parameters hold it.
    Done = 0,
    /// Not turned through enough attitudes in time.
    TimedOut = 1,
    /// The readings do not lie on an ellipsoid (a magnet or a current
    /// changed during the run, a loose compass).
    BadFit = 2,
    /// The fit is an ellipsoid but not a working compass in the Earth's
    /// field (offset, scale or field strength beyond the limits).
    OutOfRange = 3,
    /// Armed before it finished.
    Cancelled = 4,
}

impl MagCalOutcome {
    /// Every outcome, in code order.
    pub const ALL: [Self; 5] = [
        Self::Done,
        Self::TimedOut,
        Self::BadFit,
        Self::OutOfRange,
        Self::Cancelled,
    ];

    /// The outcome of a code, if it is one.
    #[must_use]
    pub fn from_code(c: u8) -> Option<Self> {
        Self::ALL.into_iter().find(|o| *o as u8 == c)
    }
}

/// Sensor kind tag (for telling kinds apart in event reporting).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum SensorKind {
    /// Inertial measurement unit.
    Imu,
    /// Magnetometer.
    Mag,
    /// Barometer.
    Baro,
    /// GNSS receiver.
    Gnss,
    /// Airspeed.
    Airspeed,
    /// Range sensor.
    Range,
    /// Battery voltage/current sensor.
    Battery,
}

/// Why a request was rejected.
///
/// An enum is used instead of free text: it both needs no allocation in a `no_std`
/// environment and lets the ground station
/// turn it into a localized message.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub enum RejectReason {
    /// The estimator is not ready yet.
    EstimatorNotReady,
    /// The mode is not supported on this vehicle type.
    ModeUnsupportedForVehicle,
    /// A sensor source the mode requires is missing (e.g. GNSS for position hold).
    MissingSensorForMode,
    /// The compliance module does not allow it (geofence, İHATTYS restriction).
    ComplianceDenied,
    /// Failsafe is active; the operator command is invalid.
    FailsafeActive,
    /// The vehicle is already in the requested state.
    AlreadyInState,
    /// The command source is not authorized for this command.
    UnauthorizedSource,
    /// A confirmation bit was required and was not given.
    ConfirmationRequired,
    /// Value out of range.
    OutOfRange,
    /// Parameter type does not match.
    TypeMismatch,
    /// The platform clock went backwards (`TimeRegression`).
    ///
    /// In that step only commands that stop the vehicle (disarm, confirmed emergency
    /// stop) are processed; everything else is therefore rejected. A corrupt
    /// clock must not stand in the way of stopping the vehicle, but it must not
    /// start anything else either.
    ClockFault,
    /// RC link missing or timed out; arming and manual modes need RC.
    RcMissing,
    /// The throttle stick must be at the bottom for arming.
    ThrottleNotLow,
    /// The requested mode can only be selected while armed.
    NotArmed,
    /// The last start was a watchdog or brown-out reset; arming needs a
    /// deliberate restart (power cycle or reboot command).
    UnexpectedReset,
    /// A motor position of the frame has no output, or two (`OUTn_FUNC`).
    MotorOutputs,
    /// Two RC functions share a channel (`RC_MAP_*`, `RC_ARM_CH`,
    /// `RC_MODE_CH`, `RC_RTL_CH`, `RC_KILL_CH`), or an assigned arm, kill
    /// or return switch has an empty band (`RC_ARM_LO` >= `RC_ARM_HI`,
    /// `RC_KILL_LO` >= `RC_KILL_HI`, `RC_RTL_LO` >= `RC_RTL_HI`).
    RcChannels,
    /// The kill switch is on.
    KillSwitch,
    /// The vehicle is tilted more than 30 degrees (or upside down).
    NotLevel,
    /// The platform reported a fault at boot (`Config::platform_fault`):
    /// firmware image check failed, board setup incomplete, or the
    /// parameter store did not load what was last saved (defaults or the
    /// old table in effect). Cleared by fixing it and restarting; for the
    /// parameter store a successful Save (which restarts) clears it.
    PlatformFault,
    /// A ground station or onboard disarm while armed and not landed. The
    /// forced disarm (`EmergencyStop` with confirmation; MAVLink param2
    /// 21196) and the RC switches are not refused.
    NotLanded,
    /// The command needs a disarmed vehicle (gyro calibration).
    NotDisarmed,
    /// The platform holds the motor outputs (`Inputs::motor_outputs_held`:
    /// an ESC link session, or less than 5 s after one, ADR-0018; a
    /// vehicle charging or on USB power, ADR-0024).
    OutputsHeld,
    /// The platform's control loop is overloaded
    /// (`Inputs::system_overloaded`: the last 1 s average step load was at
    /// or above 80 % of the period).
    SystemOverloaded,
    /// The battery is under its warning level (`BAT_WARN_V` per cell,
    /// filtered voltage). Not raised without a battery sample.
    BatteryLow,
    /// The arm switch was already on at the first RC frame: it arms only
    /// on a low-to-high change, so it must be switched off and on again.
    /// Raised once, at that first frame (B8: the refusal was silent).
    ArmSwitchHigh,
    /// `MOT_BIDIR` is 1 but no recent ESC reply sample had every output
    /// answering (`Inputs::esc_rpm`): an ESC that does not understand
    /// bidirectional DShot does not spin, which must show before arming.
    NoEscRpm,
    /// `RC_NEED` is 0 (the ground station supervises the flight) and no
    /// ground-station heartbeat arrived within the link timeout
    /// (`Inputs::gcs_heartbeat`): nothing would notice the link go silent.
    NoGroundStation,
    /// `ARM_POS_REQ` is 0 and there is no horizontal position (no GNSS fix
    /// yet): the horizontal fence and Return would be unavailable.
    NoPosition,
    /// `NN_STRICT` 1 and an active neural-network port (`NN_<PORT>_MODE`
    /// 2) whose model is not the one expected: the on-board runner's hash
    /// is not `NN_<PORT>_HASH`, a runner input is outside the observation
    /// vector, or the last result refused was another model's (ADR-0054).
    NnModelMismatch,
    /// `NN_STRICT` 1 and an active neural-network port whose source cannot
    /// serve it: too slow for the port's maximum age, or over the board's
    /// budget at `NN_DUTY_MAX` (ADR-0054 section 7).
    NnBudget,
    /// `NN_STRICT` 1 and an active neural-network port with no fresh valid
    /// result: its source does not feed it or is silent (for the monitor:
    /// nothing watches).
    NnNoSource,
    /// The command needs the vehicle in the air (`DO_REPOSITION`,
    /// `DO_CHANGE_ALTITUDE`): on the ground take off first (ADR-0057 NP4).
    OnGround,
    /// The vehicle is outside the fence: beyond the radius or the ceiling
    /// around home, outside every inclusion zone of the fence plan, or
    /// inside one of its exclusion zones (PX4's pre-arm "outside
    /// geofence"; ADR-0057 NP6).
    OutsideFence,
}

/// Fixed-capacity event queue.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct EventQueue {
    items: [Option<(Timestamp, Event)>; MAX_EVENTS_PER_STEP],
    len: usize,
    dropped: u16,
}

impl Default for EventQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl EventQueue {
    /// Empty queue.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: [None; MAX_EVENTS_PER_STEP],
            len: 0,
            dropped: 0,
        }
    }

    /// Adds an event. If capacity is full the event is dropped and the overflow counter increases.
    /// Does not panic; there are no panics in core code.
    pub fn push(&mut self, t: Timestamp, event: Event) {
        if self.len < MAX_EVENTS_PER_STEP {
            self.items[self.len] = Some((t, event));
            self.len += 1;
        } else {
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// Number of events in the queue.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Whether the queue is empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Number of events dropped because capacity was exceeded.
    ///
    /// If non-zero, this information goes out in telemetry: a missing log is not
    /// passed over silently.
    #[must_use]
    pub const fn dropped(&self) -> u16 {
        self.dropped
    }

    /// Adds `n` to the overflow counter.
    ///
    /// This is so the log decoder can rebuild a recorded queue exactly;
    /// the core counts overflow only through [`push`](Self::push).
    pub fn add_dropped(&mut self, n: u16) {
        self.dropped = self.dropped.saturating_add(n);
    }

    /// Iterates over the events in order.
    pub fn iter(&self) -> impl Iterator<Item = (Timestamp, Event)> + '_ {
        self.items[..self.len].iter().filter_map(|e| *e)
    }

    /// Empties the queue; the overflow counter is reset too (at a `step` boundary).
    pub fn clear(&mut self) {
        self.items = [None; MAX_EVENTS_PER_STEP];
        self.len = 0;
        self.dropped = 0;
    }

    /// Whether the queue has an event at or above the given severity.
    #[must_use]
    pub fn has_at_least(&self, s: Severity) -> bool {
        self.iter().any(|(_, e)| e.severity() >= s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn push_and_iterate() {
        let mut q = EventQueue::new();
        assert!(q.is_empty());
        q.push(Timestamp::from_micros(1), Event::RcLost);
        q.push(Timestamp::from_micros(2), Event::RcRestored);
        assert_eq!(q.len(), 2);
        assert_eq!(q.iter().count(), 2);
        assert_eq!(q.dropped(), 0);
    }

    #[test]
    fn overflow_is_counted_without_panic() {
        let mut q = EventQueue::new();
        for i in 0..(MAX_EVENTS_PER_STEP + 5) {
            q.push(Timestamp::from_micros(i as u64), Event::ActuatorSaturated);
        }
        assert_eq!(q.len(), MAX_EVENTS_PER_STEP);
        assert_eq!(q.dropped(), 5);
    }

    #[test]
    fn severity_ordering() {
        assert!(Severity::Critical > Severity::Warning);
        assert!(Severity::Warning > Severity::Info);
        assert_eq!(Event::RcLost.severity(), Severity::Critical);
        assert_eq!(
            Event::LoopOverrun { overrun_us: 120 }.severity(),
            Severity::Critical
        );
    }

    #[test]
    fn critical_event_query() {
        let mut q = EventQueue::new();
        q.push(Timestamp::ZERO, Event::ActuatorSaturated);
        assert!(q.has_at_least(Severity::Warning));
        assert!(!q.has_at_least(Severity::Critical));
        q.push(
            Timestamp::ZERO,
            Event::EstimatorDiverged {
                reason: RestartReason::Velocity,
                count: 1,
            },
        );
        assert!(q.has_at_least(Severity::Critical));
    }

    #[test]
    fn clearing() {
        let mut q = EventQueue::new();
        for _ in 0..(MAX_EVENTS_PER_STEP + 2) {
            q.push(Timestamp::ZERO, Event::RcLost);
        }
        q.clear();
        assert!(q.is_empty());
        assert_eq!(q.dropped(), 0);
    }
}
