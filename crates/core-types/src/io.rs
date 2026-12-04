// SPDX-License-Identifier: BSD-3-Clause
//! The core's central contract: `Inputs` go in, `Outputs` come out.
//!
//! ```text
//! impl Autopilot {
//!     pub fn step(&mut self, t: Timestamp, input: &Inputs<'_>) -> Outputs;
//! }
//! ```
//!
//! No side effects, no I/O, no sleep, no allocation (ADR-0003). As long as this contract
//! is kept, SITL, SIH, HIL and real flight run **the same code**;
//! only who calls `step` and who fills `Inputs` changes.
//!
//! # Why a slice, not a fixed array
//!
//! Sensor samples are passed as `&[T]`. The caller keeps them
//! on its own stack or in a static buffer; the core
//! allocates and copies nothing. In one `step` call more than one
//! sample can arrive from a sensor (if the IMU samples at 8 kHz while control runs at 1 kHz) and
//! the natural counterpart of this structure is a slice.
//!
//! # Input-complete log
//!
//! By ADR-0006 **all** of this structure is logged. Most autopilots log only
//! the output and so cannot replay. Every field here is designed to
//! have a counterpart in the log schema: if `Inputs` can be rebuilt,
//! the flight can be re-run.

use crate::actuator::ActuatorSet;
use crate::command::StampedCommand;
use crate::compliance::{ComplianceVerdict, RemoteIdReport};
use crate::event::EventQueue;
use crate::mission::MissionItem;
use crate::mode::{ControlMode, FlightMode};
use crate::param::ParamUpdate;
use crate::plan::FenceItem;
use crate::rc::RcInput;
use crate::sensor::{
    AirspeedSample, BaroSample, BatterySample, EscRpmSample, GnssFix, ImuSample, MagSample,
    RangeSample,
};
use crate::state::State;
use crate::time::{Duration, Timestamp};
use crate::vec::Vec3;
use crate::vehicle_spec::Wrench;

/// All inputs of one control step.
///
/// An empty `Inputs` is a valid input: a step in which no sensor sample
/// arrived is normal (the control loop can run faster than the sensors) and in this
/// case the core takes only the prediction step.
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs<'a> {
    /// IMU samples that arrived in this step, in time order.
    pub imu: &'a [ImuSample],
    /// Magnetometer samples.
    pub mag: &'a [MagSample],
    /// Barometer samples.
    pub baro: &'a [BaroSample],
    /// GNSS solutions.
    pub gnss: &'a [GnssFix],
    /// Airspeed samples.
    pub airspeed: &'a [AirspeedSample],
    /// Range sensor samples.
    pub range: &'a [RangeSample],
    /// Battery monitor samples. Empty is "no new sample this step"; a
    /// board without a battery sensor never sends one, and that is not a
    /// low battery.
    pub battery: &'a [BatterySample],
    /// The latest RC frame. `None` means "no new frame arrived in this step"
    /// and is **not** RC loss. `core-failsafe` makes the loss decision
    /// by looking at the timeout.
    pub rc: Option<RcInput>,
    /// Commands to be processed in this step.
    pub commands: &'a [StampedCommand],
    /// Parameter changes to be applied in this step.
    pub params: &'a [ParamUpdate],
    /// Latest Remote ID transmitter report. `None` means "no new report
    /// this step", not a failure; the compliance module decides on a
    /// timeout.
    pub remote_id: Option<RemoteIdReport>,
    /// A new mission replacing the stored one (`Some(&[])` clears it);
    /// `None` = no upload this step.
    pub mission: Option<&'a [MissionItem]>,
    /// A new fence plan replacing the one in force (`Some(&[])` clears
    /// it; ADR-0057 NP6); `None` = no new plan this step. The platform
    /// hands it over whenever the plan in force changes, and at boot.
    pub fence: Option<&'a [FenceItem]>,
    /// The platform holds the motor outputs: an ESC link session runs or
    /// ended less than 5 s ago (ADR-0018), or the vehicle's power
    /// co-processor reports it charging or on USB power (ADR-0024
    /// section 8). Arming is refused while it is
    /// set (`RejectReason::OutputsHeld`), whoever asks. A state, not an
    /// event: the platform sets it in every step it holds.
    pub motor_outputs_held: bool,
    /// The platform's control loop is overloaded: its last full 1 s window
    /// averaged at or above 80 % of the step period. Arming is refused
    /// while it is set (`RejectReason::SystemOverloaded`), whoever asks; an
    /// armed vehicle is not disarmed. A state, not an event: the platform
    /// sets it in every step until a window below 80 % clears it.
    pub system_overloaded: bool,
    /// Motor speed replies from the ESCs (bidirectional DShot, B11), in
    /// time order. Empty: no new replies this step (unidirectional DShot,
    /// or the platform's decoder has nothing new); with `MOT_BIDIR` 1 the
    /// core refuses arming until a sample in which every output replied
    /// is recent (`RejectReason::NoEscRpm`). Not used for control yet.
    pub esc_rpm: &'a [EscRpmSample],
    /// A ground-station HEARTBEAT (MAVLink, `MAV_TYPE_GCS`) arrived since
    /// the last step. `false` is "none this step", **not** a lost link, as
    /// for `rc`: with `RC_NEED` 0 the core takes the ground station as the
    /// supervising link and decides its loss on a timeout. An event, not a
    /// state: the platform sets it in the one step after each heartbeat.
    pub gcs_heartbeat: bool,
    /// A neural network's newest result (ADR-0054 section 5.1), read by
    /// the platform from the result topic each step. `None` is "nothing
    /// new this step", never a fault; a result the port refuses (stale,
    /// another model, non-finite) has no effect. Only with the `nn`
    /// feature.
    #[cfg(feature = "nn")]
    pub nn_result: Option<crate::nn::NnResult>,
}

impl<'a> Inputs<'a> {
    /// Input that contains no data (prediction step only).
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            imu: &[],
            mag: &[],
            baro: &[],
            gnss: &[],
            airspeed: &[],
            range: &[],
            battery: &[],
            rc: None,
            commands: &[],
            params: &[],
            remote_id: None,
            mission: None,
            fence: None,
            motor_outputs_held: false,
            system_overloaded: false,
            esc_rpm: &[],
            gcs_heartbeat: false,
            #[cfg(feature = "nn")]
            nn_result: None,
        }
    }

    /// Input that contains only IMU samples (the most used test setup).
    #[must_use]
    pub const fn with_imu(imu: &'a [ImuSample]) -> Self {
        Self {
            imu,
            ..Self::empty()
        }
    }

    /// Whether there is any sensor sample.
    #[must_use]
    pub fn has_sensor_data(&self) -> bool {
        !self.imu.is_empty()
            || !self.mag.is_empty()
            || !self.baro.is_empty()
            || !self.gnss.is_empty()
            || !self.airspeed.is_empty()
            || !self.range.is_empty()
    }

    /// The newest IMU sample in this step.
    ///
    /// Samples are not assumed to be in time order; the largest timestamp is searched for.
    /// Trusting the driver layer to guarantee ordering leads
    /// to silent errors with multiple IMUs.
    #[must_use]
    pub fn newest_imu(&self) -> Option<&ImuSample> {
        self.imu.iter().max_by_key(|s| s.t)
    }
}

/// All outputs of one control step.
///
/// The core writes, sends and records nothing: it puts what needs to be done
/// here. Writing to actuators, sending telemetry and writing the log
/// is the platform layer's job.
///
/// `PartialEq` is for determinism tests: the same input sequence must produce exactly
/// the same output in two separate `Autopilot` instances (ADR-0006).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct Outputs {
    /// Commands to be written to the actuators.
    pub actuators: ActuatorSet,
    /// Estimated state (for telemetry and log).
    pub state: State,
    /// The mode the operator will see.
    pub mode: FlightMode,
    /// The control layer actually in effect.
    ///
    /// It can differ from the requested mode: if position hold was requested but the estimator
    /// gives no position, the control layer falls back to attitude. Writing this difference to the log
    /// answers the question "why did it not hold position".
    pub control_mode: ControlMode,
    /// Generalized force the control layer requested.
    ///
    /// Logged together with the saturation information after allocation: the difference between
    /// requested and produced is the main input of tuning and fault analysis.
    pub demanded_wrench: Wrench,
    /// The compliance module's decision in this step.
    pub compliance: ComplianceVerdict,
    /// Events produced in this step.
    pub events: EventQueue,
    /// Step duration measured by the core itself.
    ///
    /// If `None`, no measurement was made. The platform layer fills in the measurement; the reason
    /// it sits here is that the log can be produced from a single structure. The core does not
    /// measure it itself, because measuring would need a clock read and this is forbidden
    /// by ADR-0003.
    pub step_duration: Option<Duration>,
    /// Body-rate target the rate loop ran on this step, rad/s (body
    /// frame): the attitude loop's output, or the sticks in rate mode.
    /// Zero when no rate loop ran (disarmed, on the ground at idle).
    ///
    /// Logged so the inner loop can be judged on its own: target against
    /// the measured `state.gyro_rps`.
    pub rate_sp_rps: Vec3,
    /// Height above the ground reference, m (up positive); zero while
    /// the height estimate is not valid (`state.flags.vertical_valid`
    /// says whether it is).
    ///
    /// The reference is the estimate's height while disarmed (the vehicle
    /// stands on the ground, so the ground reads zero however long the
    /// barometer drifts before take-off) and stays where it was at arming
    /// for the whole flight. This is the height an operator is shown.
    pub height_m: f32,
    /// Each neural-network port's status (ADR-0054 section 5.3), in the
    /// order of `NnPort::ALL`. Only with the `nn` feature.
    #[cfg(feature = "nn")]
    pub nn: [crate::nn::NnPortStatus; crate::nn::NN_PORTS],
}

impl Default for Outputs {
    fn default() -> Self {
        Self::safe(Timestamp::ZERO)
    }
}

impl Outputs {
    /// Safe output: motors stop, mode `Disarmed`, event queue empty.
    ///
    /// This is the only answer to what to return on an error path; there are no
    /// panics in the core, so a step that "cannot be answered" produces a safe output.
    #[must_use]
    pub fn safe(t: Timestamp) -> Self {
        let state = State {
            t,
            ..State::default()
        };
        Self {
            actuators: ActuatorSet::disarmed(),
            state,
            mode: FlightMode::Disarmed,
            control_mode: ControlMode::Passthrough,
            demanded_wrench: Wrench::ZERO,
            compliance: ComplianceVerdict::default(),
            events: EventQueue::new(),
            step_duration: None,
            rate_sp_rps: Vec3::ZERO,
            height_m: 0.0,
            #[cfg(feature = "nn")]
            nn: [crate::nn::NnPortStatus::OFF; crate::nn::NN_PORTS],
        }
    }

    /// Whether the vehicle is armed.
    #[must_use]
    pub fn is_armed(&self) -> bool {
        self.mode.allows_armed()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensor::SensorId;

    fn imu(t_us: u64, id: u8) -> ImuSample {
        ImuSample {
            t: Timestamp::from_micros(t_us),
            id: SensorId(id),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -9.81),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }
    }

    #[test]
    fn empty_input_is_valid() {
        let i = Inputs::empty();
        assert!(!i.has_sensor_data());
        assert!(i.newest_imu().is_none());
        assert!(i.rc.is_none());
    }

    #[test]
    fn newest_imu_does_not_trust_ordering() {
        // The driver gave them unordered: the newest sample must still be found.
        let samples = [imu(300, 0), imu(900, 1), imu(500, 0)];
        let i = Inputs::with_imu(&samples);
        assert!(i.has_sensor_data());
        assert_eq!(i.newest_imu().map(|s| s.t.as_micros()), Some(900));
        assert_eq!(i.newest_imu().map(|s| s.id), Some(SensorId(1)));
    }

    #[test]
    fn safe_output_is_disarmed_with_zero_thrust() {
        let o = Outputs::safe(Timestamp::from_micros(42));
        assert!(!o.is_armed());
        assert_eq!(o.mode, FlightMode::Disarmed);
        assert_eq!(o.control_mode, ControlMode::Passthrough);
        assert!(o.actuators.motors.iter().all(|m| *m == 0.0));
        assert_eq!(o.demanded_wrench, Wrench::ZERO);
        assert!(o.events.is_empty());
        assert_eq!(o.state.t.as_micros(), 42);
        // The compliance default must also be on the safe side.
        assert!(!o.compliance.allows_arm());
    }

    #[test]
    fn default_output_is_safe() {
        assert!(!Outputs::default().is_armed());
    }
}
