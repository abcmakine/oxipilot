// SPDX-License-Identifier: BSD-3-Clause
//! Single entry point of the autopilot core.
//!
//! ```text
//! impl Autopilot {
//!     pub fn step(&mut self, t: Timestamp, input: &Inputs<'_>) -> Outputs;
//! }
//! ```
//!
//! SITL, SIH, HIL and real flight all call this function; the only difference between them
//! is who calls `step` and who fills `Inputs` (ADR-0003).
//!
//! # What it flies
//!
//! - Chain: InEKF estimation → attitude (P) + angular-rate (PX4's PID, ADR-0030) control →
//!   effectiveness-matrix allocation (ADR-0019).
//! - Modes: every [`FlightMode`]: Manual, Stabilize, AltHold, PositionHold,
//!   Mission, ReturnToLaunch and Land, and the forced SafetyOverride. What
//!   each needs and does: the book's `subsystems/modes-and-failsafe.md`.
//! - **Arm conditions** (every refusal is an event): `arming.rs`
//!   (`arm_reject_reason`): the kill switch, the reset cause, platform
//!   faults, held outputs, an overload, the ESC rpm and motor outputs, the
//!   estimate, the tilt, compliance, the position, the battery, RC (or
//!   the ground station), the RC channels and the throttle stick; the
//!   book's arming section lists them with their tests.
//! - **Link and estimate loss**: `supervise.rs` and `failsafe.rs`
//!   ([`FlightMode::SafetyOverride`], the hold, Return or a descent in
//!   place); without attitude or height the vehicle descends on a sink
//!   thrust until the IMU finds the floor (ADR-0036, `blind.rs`). The
//!   book's failsafe sections give each rule.
//!
//! **Compliance** (`core-compliance`, F13) is evaluated every step after the
//! estimator and before commands, so arming sees the current decision:
//! - Arming is refused outside the geofence and while a required Remote ID
//!   broadcast is not confirmed. The firmware default
//!   ([`Config::multirotor_default`]) requires Remote ID; [`Config::sitl`]
//!   does not.
//! - In AltHold, PositionHold and Return the climb rate and the outward
//!   horizontal speed are limited so the vehicle stops inside the fence.
//! - A breach (possible in Stabilize, or by wind/overshoot) forces the
//!   configured action (Return, else Land). While the vehicle is outside,
//!   the operator cannot switch to a manual mode; back inside, control is
//!   handed back on request.
//!
//! Invariant guarantees:
//! - If time goes backwards, the state does not advance and a critical event is produced; in that step
//!   the actuators stay at the last command (no 1 ms motor dropout in flight).
//! - An implausible sensor sample does not pass silently: it produces an event and does not
//!   enter the estimator.
//! - Every rejection produces an event; commands over capacity are not silently dropped either.
//! - Disarm and confirmed emergency stop are accepted under every condition.
//! - Actuator commands at the output are unconditionally sanitized (`NaN` never reaches the ESC);
//!   the disarm output explicitly writes zero to all motor channels.
//! - No global state: two instances run in the same process without affecting each other.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]
// A new mode or variant must be decided at every match, not caught by `_`
// (ADR-0046: more vehicle classes and modes to come). Tests may use `_`.
#![cfg_attr(not(test), warn(clippy::wildcard_enum_match_arm))]

use core_allocation::{Airmode, Axis, Limits, Mixer, MixerError};
use core_compliance::{Compliance, FenceInput, StepResult};
use core_control::{
    AttitudeController, AttitudeGains, AttitudeSetpoint, ClimbRateController,
    HorizontalVelocityController, StickAccelerationXy, StickLimits, attitude_from_euler,
    tilt_compensate, tilt_from_accel,
};
use core_estimator::{Estimator, EstimatorConfig};
use core_math::QuatExt;
use core_math::ext::wrap_pi;
use core_mission::Mission;
use core_types::{
    ActuatorSet, Command, CommandSource, ComplianceConfig, ControlMode, DofSpec, Duration, Event,
    EventQueue, FenceAction, FlightMode, HopEnd, Inputs, MAX_COMMANDS_PER_STEP,
    MAX_PARAM_UPDATES_PER_STEP, Outputs, RcInput, RejectReason, ResetCause, SaturationFlags,
    SensorKind, StampedCommand, Timestamp, Vec3, Wrench,
};
use core_types::{MagCalOutcome, MissionError, MissionItem};
use core_vehicle::{MultirotorParams, Vehicle};
use params::{Group as _, Params, Table as _};

mod accel_cal;
mod arming;
pub mod battery;
mod clock;
mod commands;
mod control;
mod failsafe;
mod fence;
mod guided;
mod mag_cal;
mod mission;
mod multirotor;
mod navigator;
#[cfg(feature = "nn")]
pub mod nn;
pub mod params;
#[cfg(feature = "plane")]
pub mod plane;
#[cfg(feature = "rover")]
mod rover;
#[cfg(feature = "sub")]
mod sub;
#[cfg(feature = "vtol")]
mod vtol;
/// The fence plan's storage, as its owner lends it (ADR-0057 NP6).
pub use core_compliance::{FencePlan, FencePoint};
use multirotor::{blind, ground, liftoff};
pub use multirotor::{hop, hover};
mod rc;
mod supervise;

/// RC channel order (AETR): roll, pitch, throttle, yaw.
const RC_ROLL: usize = 0;
const RC_PITCH: usize = 1;
const RC_THROTTLE: usize = 2;
const RC_YAW: usize = 3;
/// Upper throttle limit for arming and for counting as "idle" (`[0, 1]`).
const THROTTLE_IDLE_MAX: f32 = 0.05;
/// With `MOT_BIDIR` 1, arming needs a sample in which every ESC answered
/// at most this long ago, µs (the platform decodes one each step).
const ESC_RPM_ARM_WINDOW_US: u64 = 500_000;
/// Command the motors do not drop below while armed.
const IDLE_CMD: f32 = 0.08;
/// Duration of the "landing requested but vertical speed ~0" condition for counting as landed.
const LANDING_CONFIRM: Duration = Duration::from_millis(300);
/// After the confirm time the thrust is ramped to zero over this long
/// before the vehicle counts as landed (see `update_landed`).
const TOUCHDOWN_RAMP_S: f32 = 0.7;
/// The thrust comes back this fast when the vehicle turns out to be flying.
const TOUCHDOWN_RECOVER_S: f32 = 0.15;
/// A landing descent that has commanded a low thrust (the maybe-landed
/// level, idle plus 10 % of the way to hover) this long takes the IMU's
/// ground cue whatever the height estimate says (HL3; PX4 lands on its
/// minimum thrust after 8 s without a vertical speed; here the probe still
/// decides, so a shorter time costs nothing in the air).
const LOW_THRUST_CUE_S: f32 = 2.0;
/// With a manual throttle, the stick at the bottom this long latches
/// landed whatever the height estimate says, unless it measures a fall
/// (PX4's land detector: minimum thrust for 8 s).
const MANUAL_LOW_LAND_S: f32 = 8.0;
/// A vertical speed at or above this, m/s, is a fall for
/// [`MANUAL_LOW_LAND_S`]: the stick at the bottom does not latch landed.
const MANUAL_LOW_LAND_MAX_CLIMB_MPS: f32 = 1.0;
/// The height estimate this far under the arming height, m, lets the IMU's
/// ground cue start a touchdown probe (HL3). Above it (a normal descent) the
/// estimate-based detection is left alone: a probe in the air costs a short
/// thrust dip, and in a steady descent near the floor the cue would come
/// every few seconds. Flat ground is assumed, as for [`NEAR_GROUND_M`];
/// a landing on a higher spot takes the low-thrust bound instead.
const BELOW_ARMING_M: f32 = 0.2;
/// Tilt limit near the ground, rad (ADR-0036): in the last
/// [`NEAR_GROUND_M`] of a landing descent and through a commanded
/// take-off's ramp. PX4's `MPC_TILTMAX_LND` default, 12 degrees, which PX4
/// applies until its take-off is complete ("tighter tilt limit during
/// take-off to avoid tip over"); here also at the other end of the flight.
const LAND_TILT_MAX_RAD: f32 = 12.0 * core::f32::consts::PI / 180.0;
/// Height above home under which the vehicle counts as near the ground,
/// m (ADR-0036): the landing tilt limit and the stick landing's
/// ground-effect expectation. PX4's land detector counts below 1 m as close
/// to the ground (with a distance sensor; here the height above where it
/// was armed, flat ground assumed as ArduPilot's ground-effect code assumes
/// without a rangefinder).
const NEAR_GROUND_M: f32 = 1.0;
/// A stick descent no faster than this, m/s, near the ground is a landing
/// for the barometer's ground-effect dead zone (ArduPilot: a slow descent,
/// at most 1 m/s asked, or a descent asked with at most 0.6 m/s measured,
/// [`SLOW_DESCENT_MEASURED_MPS`]).
const SLOW_DESCENT_MPS: f32 = 1.0;
const SLOW_DESCENT_MEASURED_MPS: f32 = 0.6;
/// How long after an accelerometer clip (`ImuSample::accel_clipped`, HL2)
/// the land detector does not act on the vertical speed: a landed vehicle
/// does not un-land on it, a suspected touchdown is not called off by it,
/// and none is suspected. The impact itself lasts milliseconds; the
/// vertical speed it leaves in the estimate lasts until the barometer
/// corrects it (the estimator trusts the clipped samples less, so the next
/// fusions take most of it). The same 0.3 s the detector needs to believe a
/// still vehicle ([`LANDING_CONFIRM`]).
const ACCEL_CLIP_HOLD: Duration = Duration::from_millis(300);
/// Bounds of the hover thrust (normalised collective, `THR_HOVER`; PX4
/// `MPC_THR_HOVER` 0.1..0.8).
const HOVER_MIN: f32 = 0.1;
const HOVER_MAX: f32 = 0.8;
/// Time the hover estimate must have been converged in a flight before it
/// is written to `THR_HOVER` at disarm, s (PX4 calls an estimate valid
/// after 2 s below its variance threshold; a hop of a second does not
/// store a half-learned value).
const HOVER_STORE_MIN_S: f32 = 2.0;
/// Height above where the vehicle last stood from which the hover
/// estimate runs, m (PX4: 1 m above the ground).
const HOVER_IN_AIR_M: f32 = 1.0;
/// The integrator counts the vehicle as maybe landed at or below this
/// share of the way from idle to the hover thrust with an automatic
/// throttle (PX4's land detector: 10 %); with a manual throttle at or
/// below idle plus [`MAYBE_LANDED_MANUAL`] (PX4: `MPC_MANTHR_MIN` + 0.01).
const MAYBE_LANDED_HOVER_SHARE: f32 = 0.1;
const MAYBE_LANDED_MANUAL: f32 = 0.01;
/// Commanded take-off: the climb set point ramps from the one that asks
/// for no thrust to the take-off climb over this long (PX4
/// `MPC_TKO_RAMP_T`).
const TAKEOFF_RAMP_S: f32 = 3.0;
/// Bench profile: motor command cap (`[0, 1]`), the one place it is
/// defined (texts derive it with [`BENCH_MOTOR_MAX_PCT`]). Enough to spin
/// props-off motors and check direction and ESC response. 50 %, not 30 %
/// (owner, 2026-11-19): 30 % did not lift the Crazyflie, so a tethered
/// first flight under the profile was not possible.
pub const BENCH_MOTOR_MAX: f32 = 0.5;
/// [`BENCH_MOTOR_MAX`] in whole percent, for texts.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a constant fraction in [0, 1]"
)]
pub const BENCH_MOTOR_MAX_PCT: u8 = (BENCH_MOTOR_MAX * 100.0 + 0.5) as u8;
/// Bench profile: armed time after which the vehicle disarms.
pub const BENCH_ARM_LIMIT: Duration = Duration::from_millis(60_000);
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

/// Disarm delay after touchdown in a controlled landing (failsafe).
const FAILSAFE_DISARM_AFTER: Duration = Duration::from_millis(1000);
/// Vertical speed below this counts as "still", m/s.
const STILL_CLIMB_MPS: f32 = 0.15;
/// With `RC_NEED` 0: the ground station counts as lost after this long
/// without its HEARTBEAT, and arming needs one within it. A constant, not
/// a parameter (the table is nearly full): MAVLink ground stations send
/// the heartbeat at 1 Hz, so 3 s is three missed in a row, which a slow
/// radio tunnel (the Crazyflie's Bluetooth link measured about 470 B/s)
/// does not produce by delay alone, while a closed or crashed ground
/// station is seen within 3 s. `RC_TIMEOUT_T` (0.5 s, at most 5 s) is the
/// RC frames' rate, a different link; reusing it would declare a 1 Hz
/// heartbeat lost between every two beats.
const GCS_TIMEOUT: Duration = Duration::from_millis(3000);
/// Manual throttle: a rise this far above the height the vehicle last
/// idled at on the ground is a take-off, however slow the climb, m.
const TAKEOFF_RISE_M: f32 = 0.5;
/// Arming is refused beyond this tilt (not level, or upside down). Fixed,
/// not `STAB_TILT_MAX`: that one is how far the stick tilts the vehicle, a
/// handling choice that says nothing about the ground being level; tuned
/// down to a few degrees it would block arming on any slope. 30 degrees
/// passes uneven ground and refuses a board mounted the wrong way round.
const ARM_TILT_MAX_RAD: f32 = 30.0 * core::f32::consts::PI / 180.0;
/// Thrust hop: the vehicle counts as off the ground (`landed` false: no
/// zero-speed hint to the estimator, a plain disarm refused) once the
/// level thrust reaches this share of the hover thrust (`THR_HOVER`, the
/// learned or default one). Below hover on purpose: a vehicle a little
/// stronger than the estimate leaves the ground near it, and the estimator
/// must not be told "standing still" in the air. The rate integrator is
/// held at zero until then (HL1, ArduPilot's take-off: its rate I terms are
/// reset every step while it is still landed and the throttle rises, until
/// 90 % throttle or a climb; PX4's position loop resets its integrators
/// before the take-off for the same reason): on the ground a held attitude
/// error winds it up against the floor, and the vehicle leaves it with a
/// torque the air does not need.
const HOP_AIRBORNE_HOVER_FRACTION: f32 = 0.9;
/// Thrust hop that left the ground, no vertical estimate (HL1; the
/// failsafe's landing without one is the blind descent, ADR-0036): the
/// ramp down starts at most at the thrust that sinks the
/// vehicle at this acceleration, m/s² (PX4's descent without a vertical
/// speed, `FlightTaskDescend`: 0.3 m/s² downward on the hover thrust), so it
/// sinks from the first step rather than climbing on...
const HOP_DESCEND_ACCEL_MPS2: f32 = 0.3;
/// ...and comes down from there no faster than hover to idle in this long,
/// s, rather than at the ramp-up rate (a fall). PX4 holds its descent
/// thrust until the operator disarms: without a vertical speed its land
/// detector needs the minimum thrust for 8 s, which that descent never
/// commands. A hop is to end by itself, so it ramps on to idle and disarms.
const HOP_DESCEND_S: f32 = 5.0;
/// Tilt cut-off: in a self-levelling mode a tilt beyond this, held for
/// [`TILT_CUTOFF_T`], stops the motors. 60 degrees: twice the default stick
/// tilt (`STAB_TILT_MAX` 30) and above the position modes' largest
/// (`POS_TILT_MAX` at most 45), so no commanded attitude with its overshoot
/// reaches it; a multirotor that tipped over on the ground lies on its side
/// or back (90..180), or propped on an arm well beyond it. With
/// `STAB_TILT_MAX` above 40 the limit is that plus [`TILT_CUTOFF_MARGIN_RAD`].
const TILT_CUTOFF_RAD: f32 = 60.0 * core::f32::consts::PI / 180.0;
/// Margin of the tilt cut-off over `STAB_TILT_MAX`, rad (20 degrees).
const TILT_CUTOFF_MARGIN_RAD: f32 = 20.0 * core::f32::consts::PI / 180.0;
/// How long the tilt must stay beyond the limit: 0.3 s, 150 steps at
/// 500 Hz, so no single sample or short estimator transient reaches it,
/// while a vehicle on its side with the motors running is stopped before
/// the propellers dig in for long.
const TILT_CUTOFF_T: Duration = Duration::from_millis(300);
/// An armed vehicle whose IMU has been silent for this long is disarmed:
/// nothing can fly it, and no ground cue or tilt can be read to stop the
/// motors any other way. Up to here the mode flies on with no torque (the
/// gyro reading is stale), so samples that come back (a bus that recovers)
/// find a vehicle that still flies. 1 s is when PX4's commander calls the
/// attitude and the rates stale and terminates the flight (DL267), and the
/// estimator's attitude flag drops at the same age (`sensor_timeout_us`).
/// The IMU counts as silent after the estimator's `max_imu_gap_us` (50 ms).
const IMU_LOSS_CUT_US: i64 = 1_000_000;
/// How long a gyro calibration averages (Betaflight and PX4 take 1-2 s).
const GYRO_CAL_T: Duration = Duration::from_millis(2000);
/// Largest spread (max - min) of one gyro axis over the window that still
/// counts as "not moved", rad/s (about 3 deg/s: well above sensor noise,
/// well below a hand on the frame).
const GYRO_CAL_SPREAD_RPS: f32 = 0.05;
/// Largest mean that is still a bias and not a rotation, rad/s (the
/// estimator's own limit on the gyro bias).
const GYRO_CAL_MAX_RPS: f32 = 0.2;
/// Fewest samples a calibration accepts.
const GYRO_CAL_MIN_SAMPLES: u32 = 50;

/// A gyro calibration in progress: the still window's sum and extremes.
#[derive(Clone, Copy, Debug)]
struct GyroCal {
    start: Timestamp,
    sum: Vec3,
    lo: Vec3,
    hi: Vec3,
    n: u32,
}

impl GyroCal {
    fn new(start: Timestamp) -> Self {
        Self {
            start,
            sum: Vec3::ZERO,
            lo: Vec3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY),
            hi: Vec3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY),
            n: 0,
        }
    }

    fn add(&mut self, g: Vec3) {
        self.sum += g;
        self.lo = Vec3::new(self.lo.x.min(g.x), self.lo.y.min(g.y), self.lo.z.min(g.z));
        self.hi = Vec3::new(self.hi.x.max(g.x), self.hi.y.max(g.y), self.hi.z.max(g.z));
        self.n = self.n.saturating_add(1);
    }

    /// The bias when the vehicle stayed still over the window.
    fn bias(&self) -> Option<Vec3> {
        if self.n < GYRO_CAL_MIN_SAMPLES {
            return None;
        }
        let d = self.hi - self.lo;
        let still =
            d.x < GYRO_CAL_SPREAD_RPS && d.y < GYRO_CAL_SPREAD_RPS && d.z < GYRO_CAL_SPREAD_RPS;
        #[allow(clippy::cast_precision_loss, reason = "a few thousand samples")]
        let mean = self.sum * (1.0 / self.n as f32);
        (still && mean.is_finite() && mean.norm_squared() < GYRO_CAL_MAX_RPS * GYRO_CAL_MAX_RPS)
            .then_some(mean)
    }
}
/// AltHold: throttle stick dead zone (on the `[-1, 1]` scale).
const ALT_DEADBAND: f32 = 0.1;
/// AltHold: altitude error → vertical-speed gain, 1/s.
const ALT_P: f32 = 1.5;
/// AltHold: vertical-speed target limit while holding altitude, m/s.
const ALT_HOLD_MAX_MPS: f32 = 1.0;
const GRAVITY_MPS2: f32 = 9.806_65;
/// PositionHold: position error → horizontal-speed gain, 1/s.
const POS_P: f32 = 1.0;
/// PositionHold: horizontal-speed target limit while holding position, m/s.
const POS_HOLD_MAX_MPS: f32 = 3.0;
/// A braking landing takes its point once the horizontal speed is under
/// this, m/s (ADR-0035).
const BRAKE_DONE_MPS: f32 = 0.5;
/// Return: arrival radius at home, m.
const RTL_ARRIVE_RADIUS_M: f32 = 1.0;
/// Return: speed must be below this on arrival, m/s.
const RTL_ARRIVE_SPEED_MPS: f32 = 0.5;
/// Return's progress check (D7c, Betaflight's GPS Rescue sanity check, as
/// INAV's RTH check, ends a Return that does not work in a landing): once a
/// second the climb's height gain or the cruise's approach to home is
/// compared with these; a second below adds one to a count, a second above
/// takes one off (never under zero), so a gust does not end it.
const RTL_CHECK_PERIOD: Duration = Duration::from_millis(1000);
/// The least climb in a second that counts as climbing, m (a tenth of the
/// slowest climb Return commands near its height, 1.5 m/s per m).
const RTL_CLIMB_MIN_M: f32 = 0.2;
/// Seconds of a stalled climb before the landing (Betaflight: 10).
const RTL_CLIMB_STALL_S: u8 = 10;
/// The least approach to home in a second that counts as progress, m:
/// a fifth of the cruise speed (Betaflight: 20 % of its ground speed).
const RTL_PROGRESS_MIN_M: f32 = 0.2 * POS_HOLD_MAX_MPS;
/// Seconds without progress toward home before the landing (Betaflight: 20).
const RTL_PROGRESS_STALL_S: u8 = 20;

/// Return (RTL) phases.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum RtlPhase {
    /// Climb to the return altitude (in place horizontally).
    Climb,
    /// Go home at the return altitude.
    Return,
    /// Wait above home.
    Loiter,
    /// Land at home; disarm on the ground.
    Descend,
}

/// Initial configuration of an autopilot instance.
///
/// Only information that is known at build/startup time and does not change
/// during flight lives here. Everything that can change in flight belongs to the parameter table.
/// All of it is written to the log header: replay builds the core exactly the same way.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Config {
    /// Nominal frequency of the control loop, Hz.
    pub loop_rate_hz: f32,
    /// Deterministic RNG seed (ADR-0006).
    pub rng_seed: u64,
    /// Vehicle plugin.
    pub vehicle: Vehicle,
    /// Compliance module configuration (geofence, Remote ID policy).
    pub compliance: ComplianceConfig,
    /// Parameter values at start-up (from storage or defaults); changes in
    /// flight arrive through `Inputs::params`.
    pub params: Params,
    /// Why the processor started (from the platform's reset flags). A fault
    /// reset blocks arming until a deliberate restart.
    pub reset_cause: ResetCause,
    /// Motor outputs the board has (0: not known; SITL). A motor assigned
    /// to an output beyond them blocks arming.
    pub board_outputs: u8,
    /// The board file's default function of each output (ADR-0048 3.1,
    /// [`params::NO_BOARD_FUNCTIONS`] when not known): a motor pin's frame
    /// position (`[out.motor] positions`, ADR-0024; 1..8, 0: the board does
    /// not say, the frame's default), a servo pin's servo code (33..). What
    /// `OUTn_FUNC` -1 means; a set `OUTn_FUNC` overrides it.
    pub board_functions: [u16; params::OUTPUTS],
    /// The platform found a fault at boot that makes the vehicle unsafe to
    /// arm: the firmware image check failed, the board setup is incomplete,
    /// or the parameter store did not give the last saved table (defaults
    /// or an older table in effect). Blocks arming
    /// ([`RejectReason::PlatformFault`]) for the whole run; in the log
    /// header, so a replay refuses the same arms.
    pub platform_fault: bool,
}

impl Config {
    /// 1 kHz 2 kg X-quad with regulated compliance: geofence on and Remote ID
    /// required, so it **does not arm** until a transmitter reports healthy.
    /// The firmware uses this.
    #[must_use]
    pub fn multirotor_default() -> Self {
        Self {
            loop_rate_hz: 1000.0,
            rng_seed: 0,
            vehicle: Vehicle::Multirotor(MultirotorParams::quad_x_2kg()),
            compliance: ComplianceConfig::regulated(),
            params: Params::DEFAULT,
            reset_cause: ResetCause::PowerOn,
            board_outputs: 0,
            board_functions: params::NO_BOARD_FUNCTIONS,
            platform_fault: false,
        }
    }

    /// Simulation: geofence on, no Remote ID transmitter required.
    #[must_use]
    pub fn sitl() -> Self {
        Self {
            compliance: ComplianceConfig::sitl(),
            ..Self::multirotor_default()
        }
    }

    /// Degrees-of-freedom definition of the vehicle type.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        self.vehicle.dof()
    }

    fn dt_s(&self) -> f32 {
        if self.loop_rate_hz > 0.0 {
            1.0 / self.loop_rate_hz
        } else {
            0.0
        }
    }
}

/// The autopilot core. All state is inside this struct; there is no `static`.
#[derive(Debug)]
pub struct Autopilot {
    config: Config,
    mode: FlightMode,
    last_t: Option<Timestamp>,
    /// Consecutive steps stamped before `last_t` (`clock.rs`).
    regressed_steps: u32,
    steps: u64,
    estimator: Estimator,
    att_ctrl: AttitudeController,
    climb_ctrl: ClimbRateController,
    vel_ctrl: HorizontalVelocityController,
    /// PositionHold's stick shaping (PX4's acceleration-based Position
    /// mode, DL122): moving while the stick is out or the vehicle brakes.
    stick_acc: StickAccelerationXy,
    /// The position controller's horizontal target, local NED `[north,
    /// east]`, m: the pilot's hold point, or the navigator's `current`
    /// taken in its modes (`multirotor/navigation.rs`).
    pos_sp_ne: [f32; 2],
    /// Whether position control hit the tilt limit in the previous step (windup).
    tilt_sat: bool,
    /// The frame's mixer, built once from the frame's normalised
    /// effectiveness (ADR-0019, ADR-0030: unit lever, unit thrust, the yaw
    /// sign of the rotors). An error refuses every arm.
    mixer: Result<Mixer, MixerError>,
    /// The normalised vehicle the mixer works in: every motor's full thrust
    /// is 1, the lever 1, the yaw moment per thrust +1 or -1 (spin).
    unit: MultirotorParams,
    /// Mixer units per unit of normalised torque, per axis: a demand of 1
    /// moves the motors by half of their thrust range about that axis.
    authority: Vec3,
    /// Signed normalised torque the mixer left out on the last step.
    last_unallocated: Vec3,
    /// Normalised collective the mixer delivered on the last step.
    last_collective: f32,
    /// Normalised collective asked of the mixer on the last step.
    last_collective_sp: f32,
    last_actuators: ActuatorSet,
    /// The plane's controller state (ADR-0052 FW5).
    #[cfg(feature = "plane")]
    plane: plane::PlaneState,
    last_sat: SaturationFlags,
    rc: Option<RcInput>,
    rc_t: Option<Timestamp>,
    rc_lost: bool,
    /// `rc_ok` at this step's time, taken once a step after the RC input:
    /// the sticks are read only from a fresh frame.
    rc_fresh: bool,
    /// RC supervises this flight: always with `RC_NEED` 1; with 0 once a
    /// fresh frame arrived while armed (its loss is then a failsafe too).
    rc_used: bool,
    /// The last ground-station heartbeat (`Inputs::gcs_heartbeat`).
    gcs_t: Option<Timestamp>,
    /// With `RC_NEED` 0: the ground station went silent while armed.
    gcs_lost: bool,
    /// A take-off command is waiting for the vehicle to leave the ground
    /// (AltHold's take-off request, whatever the height error).
    takeoff_pending: bool,
    yaw_sp: f32,
    /// Whether the vehicle is on the ground (landing/takeoff detection). `true` at arming.
    landed: bool,
    /// The moment failsafe started and the mode before it (handed back if RC returns).
    fs_since: Option<Timestamp>,
    fs_prior: FlightMode,
    /// Whether failsafe is in the Hold phase (waiting before the action).
    fs_hold: bool,
    /// The moment the "landing requested, vertical speed ~0" condition started.
    landing_since: Option<Timestamp>,
    /// Thrust scale during a suspected touchdown, 1 (normal) to 0.
    touchdown: f32,
    /// A landing descent without a vertical estimate in progress
    /// (ADR-0036, H4: the sink thrust, the IMU's ground cues and probe, the
    /// time bound); `None` otherwise.
    blind: Option<blind::BlindDescent>,
    /// The last height above the arming point a valid vertical estimate
    /// gave, m: the blind descent's time bound (`None`: none in this
    /// flight).
    last_height_m: Option<f32>,
    /// The last step was a stick landing in AltHold or PositionHold near
    /// the ground: the ground-effect expectation (ADR-0036, H3, see
    /// [`Self::ground_effect_expected`]).
    stick_landing: bool,
    /// The last step's estimate was within [`NEAR_GROUND_M`] of the height
    /// it was armed at (a valid vertical estimate needed).
    near_ground: bool,
    /// The last step an IMU sample's accelerometer clipped (HL2).
    accel_clip_t: Option<Timestamp>,
    /// The IMU's ground cue and probe for the landing descents (HL3,
    /// ADR-0036): a way to the touchdown that does not use the height
    /// estimate.
    imu_ground: ground::GroundCue,
    /// The IMU's rotation and free-fall cues for the manual take-off and
    /// landing (`liftoff.rs`).
    motion: liftoff::MotionCue,
    /// The touchdown suspicion under way came from the IMU's cue: its
    /// thrust ramp is the probe, and only the accelerometer calls it off.
    imu_probe: bool,
    /// The vehicle counts as landed because the IMU's probe found the floor
    /// (HL3): the vertical speed that kept the estimate-based detection
    /// from seeing it does not un-land it; a take-off asked for does.
    landed_by_imu: bool,
    /// How long a landing descent has commanded a low thrust, s, counted up
    /// while low and down while not (a thrust that flickers above the
    /// threshold does not restart it) (HL3: the bound on low thrust on a
    /// floor the estimate does not see).
    low_thrust_s: f32,
    /// How long the manual throttle stick has been at the bottom while not
    /// landed, s ([`MANUAL_LOW_LAND_S`]).
    manual_low_s: f32,
    /// The last step's height estimate was [`BELOW_ARMING_M`] or more under
    /// the height the vehicle was armed at (HL3: on flat ground, a vehicle
    /// cannot be there; the estimate has run off).
    below_arming: bool,
    /// The arm and return switches' last readings (`rc.rs` owns them).
    switches: rc::Switches,
    /// Mode switch position acted on (`None`: act on the next reading).
    mode_pos: Option<usize>,
    /// Normalised collective that holds the vehicle in a hover, learned in
    /// flight (PX4's estimator, `hover`). Starts from `THR_HOVER` at every
    /// arm.
    hover: hover::HoverThrust,
    /// Time the hover estimate was converged in the current flight, s (B5:
    /// stored at disarm only after [`HOVER_STORE_MIN_S`]).
    hover_learned_s: f32,
    /// Latest specific force along body z (down), m/s^2.
    accel_z_mps2: f32,
    /// Latest specific force, body frame, m/s^2.
    accel_mps2: Vec3,
    /// Commanded take-off ramp progress, 0..1 (`None`: no ramp).
    takeoff_ramp: Option<f32>,
    /// In the air for the hover estimate: not landed and once more than
    /// [`HOVER_IN_AIR_M`] above where it last stood (PX4's estimator waits
    /// for 1 m above the ground, the land detector's "not landed" being no
    /// proof that the feet are off).
    in_air: bool,
    /// The IMU is silent ([`Estimator::imu_silent`], read after the step's
    /// samples). Set until a usable sample has arrived: no evidence is not
    /// health.
    imu_lost: bool,
    /// `Event::SensorTimeout` was raised for the IMU's present silence.
    imu_reported: bool,
    /// `Event::SensorRejected` was raised for the present run of IMU
    /// samples stamped after their step.
    imu_future_said: bool,
    /// The first step's time (an IMU that never answered is timed from it).
    first_t: Option<Timestamp>,
    /// The IMU that last gave a plausible sample (named by a time-out).
    imu_id: core_types::SensorId,
    /// A gyro calibration in progress (`Command::CalibrateGyro`).
    gyro_cal: Option<GyroCal>,
    /// A six-side accelerometer calibration in progress.
    accel_cal: Option<accel_cal::AccelCal>,
    /// A compass calibration in progress.
    mag_cal: Option<mag_cal::MagCal>,
    /// Height the vehicle last idled at on the ground (manual throttle
    /// take-off detection), m.
    landed_alt_m: f32,
    /// The moment the time spent on the ground at low thrust started (automatic disarm).
    idle_since: Option<Timestamp>,
    /// When the vehicle was armed (bench profile time limit).
    armed_at: Option<Timestamp>,
    /// A thrust hop in progress (`Command::ThrustHop`; Stabilize only).
    hop: Option<hop::Hop>,
    /// Since when the tilt has been beyond the cut-off limit.
    tilt_since: Option<Timestamp>,
    /// The crash guards (runaway take-off, `CRASH_GND`).
    crash: multirotor::guards::crash::CrashGuards,
    /// The height target, m: the pilot's hold height, or the navigator's
    /// `current` taken in its modes.
    alt_sp: f32,
    /// The navigator (ADR-0056): home, the mission's progress, Return.
    nav: navigator::Navigator,
    compliance: Compliance,
    /// Active parameter values.
    params: Params,
    /// Stored mission (its execution is the navigator's).
    mission: Mission<'static>,
    /// Stored fence plan (its zones are measured each step, ADR-0057 NP6).
    fence_plan: core_compliance::FencePlan<'static>,
    /// This step's compliance decision and transitions.
    fence_step: StepResult,
    /// Where the vehicle is relative to home (compliance input).
    fence_input: FenceInput,
    /// The fence action is in force: manual modes are refused until the
    /// vehicle is back inside.
    fence_forced: bool,
    /// The forced fence landing is still braking: its position target
    /// follows the vehicle until it is slow, so it lands where it stops
    /// (PX4), not back at the breach point (ADR-0035).
    brake_to_stop: bool,
    /// The failsafe's descent is level, without the position loop, even
    /// with a position (D7c): a forced landing that kept going out, whose
    /// position loop is not to be trusted (a wrong heading flies it away).
    level_landing: bool,
    /// `Inputs::motor_outputs_held` of the current step (ADR-0018).
    outputs_held: bool,
    /// `Inputs::system_overloaded` of the current step.
    overloaded: bool,
    /// The last step that carried an ESC reply sample in which every
    /// output answered (`Inputs::esc_rpm`, B11); the `MOT_BIDIR` arm check.
    esc_rpm_ok_t: Option<Timestamp>,
    /// Battery voltage, cells and levels (B2).
    battery: battery::Monitor,
    /// The critical battery level was handled in this flight (`BAT_CRIT_ACT`
    /// acted, or it is 0); reset at arming.
    bat_handled: bool,
    /// The battery action (Land, Return, descent) is in force: a geofence
    /// breach does not replace it.
    bat_forced: bool,
    /// The neural-network ports (ADR-0054): their state and what the
    /// observation vector keeps of the last step.
    #[cfg(feature = "nn")]
    nn: multirotor::nn::Nn,
}

impl Autopilot {
    /// New instance. The initial mode is always [`FlightMode::Disarmed`].
    #[must_use]
    pub fn new(config: Config) -> Self {
        Self {
            mode: FlightMode::Disarmed,
            last_t: None,
            regressed_steps: 0,
            steps: 0,
            estimator: Estimator::new(EstimatorConfig {
                // PX4: drag fusion off unless the user sets its coefficient
                // (ADR-0030); not from a vehicle model.
                drag_coeff_per_s: drag_coeff(&config.params),
                ..EstimatorConfig::multirotor_default()
            }),
            att_ctrl: AttitudeController::new(
                AttitudeGains {
                    filter_hz: config.params.rate.gyro_lpf_hz,
                    d_filter_hz: config.params.rate.gyro_dlpf_hz,
                    ..AttitudeGains::multirotor_default()
                },
                config.loop_rate_hz,
            ),
            climb_ctrl: ClimbRateController::multirotor_default(),
            mixer: vehicle_mixer(&config.vehicle),
            unit: unit_vehicle(&config.vehicle),
            authority: authority(&Mixer::new(&unit_vehicle(&config.vehicle).effectiveness())),
            last_unallocated: Vec3::ZERO,
            last_collective: 0.0,
            last_collective_sp: 0.0,
            last_actuators: config.vehicle.safe_state(),
            #[cfg(feature = "plane")]
            plane: plane::PlaneState::new(),
            last_sat: SaturationFlags::default(),
            rc: None,
            rc_t: None,
            rc_lost: false,
            rc_fresh: false,
            rc_used: true,
            gcs_t: None,
            gcs_lost: false,
            takeoff_pending: false,
            yaw_sp: 0.0,
            landed: true,
            fs_since: None,
            fs_prior: FlightMode::Disarmed,
            fs_hold: false,
            landing_since: None,
            touchdown: 1.0,
            blind: None,
            last_height_m: None,
            stick_landing: false,
            near_ground: false,
            accel_clip_t: None,
            imu_ground: ground::GroundCue::new(),
            motion: liftoff::MotionCue::new(),
            imu_probe: false,
            landed_by_imu: false,
            low_thrust_s: 0.0,
            manual_low_s: 0.0,
            below_arming: false,
            switches: rc::Switches::new(),
            mode_pos: None,
            hover: hover::HoverThrust::new(stored_hover(&config.params)),
            hover_learned_s: 0.0,
            accel_z_mps2: f32::NAN,
            accel_mps2: Vec3::new(f32::NAN, f32::NAN, f32::NAN),
            takeoff_ramp: None,
            in_air: false,
            imu_lost: true,
            imu_reported: false,
            imu_future_said: false,
            first_t: None,
            imu_id: core_types::SensorId(0),
            gyro_cal: None,
            accel_cal: None,
            mag_cal: None,
            landed_alt_m: 0.0,
            idle_since: None,
            armed_at: None,
            hop: None,
            tilt_since: None,
            crash: multirotor::guards::crash::CrashGuards::new(),
            alt_sp: 0.0,
            vel_ctrl: HorizontalVelocityController::multirotor_default(),
            stick_acc: StickAccelerationXy::new(),
            pos_sp_ne: [0.0; 2],
            tilt_sat: false,
            nav: navigator::Navigator::new(multirotor::navigation::NAV_PROFILE),
            compliance: Compliance::new(config.compliance),
            params: config.params,
            mission: Mission::new(),
            fence_plan: core_compliance::FencePlan::new(),
            fence_step: StepResult::default(),
            fence_input: FenceInput::default(),
            fence_forced: false,
            brake_to_stop: false,
            level_landing: false,
            outputs_held: false,
            overloaded: false,
            esc_rpm_ok_t: None,
            battery: battery::Monitor::new(),
            bat_handled: false,
            bat_forced: false,
            #[cfg(feature = "nn")]
            nn: multirotor::nn::Nn::new(),
            config,
        }
    }

    /// Initial configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }

    /// The normalised collective that holds the vehicle in a hover
    /// (`THR_HOVER`, 0.5 by default, learned in flight).
    #[must_use]
    pub const fn hover_thrust(&self) -> f32 {
        self.hover.get()
    }

    /// Current mode.
    #[must_use]
    pub const fn mode(&self) -> FlightMode {
        self.mode
    }

    /// Whether the IMU is lost: no usable sample for longer than the
    /// estimator integrates across (50 ms), as of the last step and its
    /// samples. `true` from the start until the first sample: health is
    /// evidence, not the absence of a fault. `Event::SensorTimeout` is
    /// raised once per loss: armed at 50 ms, disarmed at 1 s.
    #[must_use]
    pub const fn imu_lost(&self) -> bool {
        self.imu_lost
    }

    /// Number of accepted steps (that advanced time).
    #[must_use]
    pub const fn step_count(&self) -> u64 {
        self.steps
    }

    /// The battery monitor: filtered voltage, cells, level (telemetry).
    #[must_use]
    pub const fn battery(&self) -> &battery::Monitor {
        &self.battery
    }

    /// The estimator (read-only, for diagnostics and tests).
    #[must_use]
    pub const fn estimator(&self) -> &Estimator {
        &self.estimator
    }

    /// The attitude target of the last step's attitude loop; `None` when
    /// none ran (idle on the ground, rate-only control, disarmed). For
    /// diagnostics and the simulation's touchdown measurements (HL2).
    #[must_use]
    pub const fn attitude_setpoint(&self) -> Option<core_types::Quat> {
        self.att_ctrl.attitude_setpoint()
    }

    /// One control step.
    ///
    /// No side effects, no I/O, no sleep, no allocation, no panic. The same `t` and
    /// `input` sequence always produces the same `Outputs` sequence.
    pub fn step(&mut self, t: Timestamp, input: &Inputs<'_>) -> Outputs {
        let mut out = Outputs::safe(t);
        out.compliance = self.fence_step.verdict;
        self.outputs_held = input.motor_outputs_held;
        self.overloaded = input.system_overloaded;
        if input
            .esc_rpm
            .iter()
            .any(core_types::EscRpmSample::all_valid)
        {
            self.esc_rpm_ok_t = Some(t);
        }
        self.att_ctrl
            .update_rpm(t, input.esc_rpm, &self.rpm_notch_config());

        // 1. Time. Time going backwards is not accepted: the state does not advance, but
        //    the stop path is not closed and the actuators stay at the last command.
        //    A run of such steps re-anchors the clock (`clock.rs`).
        if !self.accept_time(t, &mut out.events) {
            Self::reject_params(t, input, &mut out.events);
            self.handle_commands(t, input, true, &mut out.events);
            out.mode = self.mode;
            out.actuators = if self.mode.allows_armed() {
                self.last_actuators
            } else {
                self.config.vehicle.safe_state()
            };
            out.actuators.sanitize();
            return out;
        }
        self.last_t = Some(t);
        self.steps = self.steps.saturating_add(1);

        // Bench profile: arming is timed.
        if self.config.compliance.bench_profile
            && self.mode.allows_armed()
            && self
                .armed_at
                .is_some_and(|a| t.duration_since(a).as_micros() >= BENCH_ARM_LIMIT.as_micros())
        {
            self.set_mode(t, FlightMode::Disarmed, &mut out.events);
        }

        // 2. Sensor health. The IMU's silence is read twice. Before this
        //    step's samples it is the time since the last usable one: a
        //    loss is reported from that, as the first event of the step (a
        //    queue filled by what follows cannot drop it), also when this
        //    step's samples end it. After them (step 3) it says whether this
        //    step is flown as silent: one that brings a usable sample is
        //    not (DL269). Health comes back on a sample only.
        //    Armed it is raised at once; disarmed only when the silence
        //    passes IMU_LOSS_CUT_US (a pause of the step or of a driver on
        //    the bench is not a fault until it lasts; arming is refused
        //    meanwhile all the same), and so for an IMU that never answered
        //    within that time of the first step (PX4's "no valid data
        //    from gyro"). Once per loss.
        let silent = self.estimator.imu_silent(t);
        let since = *self.first_t.get_or_insert(t);
        let age = match self.estimator.imu_age_us(t) {
            i64::MAX => t.duration_since(since).as_micros(),
            a => a,
        };
        if silent && !self.imu_reported && (self.mode.allows_armed() || age > IMU_LOSS_CUT_US) {
            self.imu_reported = true;
            out.events.push(
                t,
                Event::SensorTimeout {
                    id: self.imu_id,
                    kind: SensorKind::Imu,
                },
            );
        }
        for s in input.imu {
            if s.t > t {
                // Stamped after the step that brings it: the estimator
                // refuses it (and counts it). Said once per run of them, so
                // a caller that stamps wrongly sees why the IMU goes silent.
                if !self.imu_future_said {
                    self.imu_future_said = true;
                    out.events.push(
                        t,
                        Event::SensorRejected {
                            id: s.id,
                            kind: SensorKind::Imu,
                        },
                    );
                }
                continue;
            }
            if s.is_plausible() {
                // Only a reading is a ground cue: a non-finite or
                // out-of-range sample leaves the last one in place, so a
                // single bad sample does not restart the blind descent's
                // settling or call off its probe (DL264).
                self.accel_z_mps2 = s.accel_mps2.z;
                self.accel_mps2 = s.accel_mps2;
                if s.accel_clipped {
                    self.accel_clip_t = Some(t);
                }
                self.imu_id = s.id;
                self.imu_future_said = false;
                if let Some(c) = self.gyro_cal.as_mut() {
                    c.add(s.gyro_rps);
                }
                if let Some(c) = self.accel_cal.as_mut() {
                    let p = c.add(t, s.accel_mps2, s.gyro_rps);
                    self.accel_cal_progress(t, p, &mut out.events);
                }
            } else {
                out.events.push(
                    t,
                    Event::SensorRejected {
                        id: s.id,
                        kind: SensorKind::Imu,
                    },
                );
            }
        }

        // Gyro calibration: ends after its window, or at once when the
        // vehicle arms. Only a still window changes the bias.
        if let Some(c) = self.gyro_cal {
            let armed = self.mode.allows_armed();
            if armed || t.duration_since(c.start) >= GYRO_CAL_T {
                let bias = if armed { None } else { c.bias() };
                if let Some(b) = bias {
                    self.estimator.set_gyro_bias(b);
                }
                self.gyro_cal = None;
                out.events
                    .push(t, Event::GyroCalibration { ok: bias.is_some() });
            }
        }

        // Compass calibration: every raw sample (body frame, before the
        // stored calibration); arming ends it.
        if self.mag_cal.is_some() && self.mode.allows_armed() {
            self.mag_cal = None;
            out.events.push(
                t,
                Event::MagCalibration {
                    outcome: MagCalOutcome::Cancelled,
                    field_mg: 0,
                },
            );
        }
        for s in input.mag {
            if let Some(c) = self.mag_cal.as_mut() {
                let p = c.add(t, s.field_gauss);
                self.mag_cal_progress(t, p, &mut out.events);
            }
        }
        self.estimator
            .set_mag_cal(self.params.mag_cal.offset(), self.params.mag_cal.scale());

        // Accelerometer calibration: arming ends it. The estimator uses
        // the stored calibration, which a finished one has just changed.
        if self.accel_cal.is_some() && self.mode.allows_armed() {
            self.accel_cal = None;
            out.events.push(t, Event::AccelCalibration { ok: false });
        }
        self.estimator.set_accel_cal(
            self.params.accel_cal.offset(),
            self.params.accel_cal.scale(),
        );

        // 3. Estimation. "On the ground" hint: when there is no auxiliary measurement, the fake zero-speed
        //    measurement is made only on the ground (hover also looks still to the IMU).
        self.estimator
            .set_ground_hint(!self.mode.allows_armed() || self.landed);
        self.estimator
            .set_ground_effect(self.ground_effect_expected());
        let rep = self.estimator.update(t, input);
        let silent = self.estimator.imu_silent(t);
        if self.imu_lost && !silent {
            // Samples back: the rate loop starts from this reading, not from
            // a jump off the stale one it was last cleared with.
            self.att_ctrl.reset(self.estimator.state(t).gyro_rps);
        }
        self.imu_lost = silent;
        self.imu_reported &= silent;
        if let Some(reason) = rep.restart {
            // A restart is never silent: its reason and how many so far.
            let count = u16::try_from(self.estimator.restarts()).unwrap_or(u16::MAX);
            out.events
                .push(t, Event::EstimatorDiverged { reason, count });
        }
        if let Some(d) = rep.pos_reset_ned_m {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "clamped"
            )]
            let moved_m =
                libm::roundf(libm::sqrtf(d.x * d.x + d.y * d.y).clamp(0.0, 65_535.0)) as u16;
            out.events.push(t, Event::PositionReset { moved_m });
        }
        if rep.heading_reset {
            // Every reset is announced with its size: a jump is never silent.
            #[allow(clippy::cast_possible_truncation, reason = "within ±180 degrees")]
            let delta_deg = libm::roundf(
                (rep.heading_delta_rad * 180.0 / core::f32::consts::PI).clamp(-180.0, 180.0),
            ) as i16;
            out.events.push(t, Event::HeadingReset { delta_deg });
        }
        if rep.mag_inconsistent {
            out.events.push(t, Event::CompassInconsistent);
        }
        if self.mode.allows_armed() {
            self.follow_estimator_reset(&rep);
        }
        out.state = self.estimator.state(t);
        // Ground reference: while disarmed the vehicle stands on the
        // ground, so the reference follows the estimate and a barometer
        // that drifts on the bench does not show as height. Arming
        // freezes it (bench 2026-11-18: +1.5 m after seven minutes).
        if out.state.flags.vertical_valid && out.state.altitude_m().is_finite() {
            if self.mode == FlightMode::Disarmed {
                self.nav.home_alt_m = out.state.altitude_m();
            }
            out.height_m = out.state.altitude_m() - self.nav.home_alt_m;
        }

        // 3b. Compliance, before commands: arming sees the current decision.
        if let Some(items) = input.fence {
            self.upload_fence(items);
        }
        self.fence_input = self.fence_input_from(&out.state);
        self.fence_input.plan = self.fence_plan_distance(&out.state);
        self.fence_step = self
            .compliance
            .evaluate(t, &self.fence_input, input.remote_id);
        out.compliance = self.fence_step.verdict;
        if self.fence_step.remote_id_failed {
            out.events.push(t, Event::RemoteIdFailed);
        }

        // 3c. Battery, before commands: arming sees the current level.
        let ch = self.battery.update(
            t,
            input.battery,
            params::battery(&self.params),
            self.mode.allows_armed(),
        );
        if let Some((cells, voltage_v)) = ch.detected {
            out.events
                .push(t, Event::BatteryDetected { cells, voltage_v });
        }
        if let Some((id, _)) = ch.implausible {
            out.events.push(
                t,
                Event::SensorRejected {
                    id,
                    kind: SensorKind::Battery,
                },
            );
        }
        if let Some(voltage_v) = ch.warning {
            out.events.push(t, Event::BatteryWarning { voltage_v });
        }
        if let Some(voltage_v) = ch.critical {
            out.events.push(t, Event::BatteryCritical { voltage_v });
        }

        // 4. RC input before commands: arming in the same step sees the current throttle.
        if let Some(rc) = input.rc {
            self.rc = Some(rc);
            self.rc_t = Some(t);
        }
        if input.gcs_heartbeat {
            self.gcs_t = Some(t);
        }
        self.rc_fresh = self.rc_ok(t);

        // 5. Parameters, mission upload, then commands.
        self.apply_params(t, input, &mut out.events);
        if let Some(items) = input.mission {
            self.upload_mission(t, items, &mut out.events);
        }
        self.handle_commands(t, input, false, &mut out.events);
        if input.rc.is_some() {
            self.rc_switches(t, &mut out.events);
        }

        // 6. Failsafe transitions.
        self.supervise(t, &mut out.events);

        // 6b. The neural-network ports take this step's result, before
        //     the loops they act on (ADR-0054).
        #[cfg(feature = "nn")]
        self.nn_ports(input, &mut out);

        // 7. Control and allocation (a plane: its own, ADR-0052).
        #[cfg(feature = "plane")]
        let plane = self.config.vehicle.plane();
        #[cfg(feature = "plane")]
        if let Some(p) = plane {
            self.plane_control(t, &p, &mut out);
        }
        #[cfg(feature = "plane")]
        let multirotor = plane.is_none();
        #[cfg(not(feature = "plane"))]
        let multirotor = true;
        if multirotor {
            self.control(t, &mut out);
            // 7b. The crash guards read what the control step commanded.
            self.crash_guards(t, &mut out);
        }
        #[cfg(feature = "nn")]
        self.nn_record(&out);
        out.mode = self.mode;
        out
    }
}

/// `THR_HOVER` as the hover thrust a flight starts from; a value outside
/// the in-flight bounds or not finite is the default. The parameter table
/// already refuses such values; this keeps the core safe whatever table it
/// is given.
fn stored_hover(p: &Params) -> f32 {
    let h = p.hover.thr_hover;
    if h.is_finite() && (HOVER_MIN..=HOVER_MAX).contains(&h) {
        h
    } else {
        params::THR_HOVER_DEFAULT
    }
}

/// `EKF_DRAG` within its range; anything else is off.
fn drag_coeff(p: &Params) -> f32 {
    let k = p.estimator.drag;
    if k.is_finite() {
        k.clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// The mixer of `v`: a multirotor's from its unit vehicle, a plane's from
/// its airframe table (ADR-0052).
fn vehicle_mixer(v: &Vehicle) -> Result<Mixer, MixerError> {
    #[cfg(feature = "plane")]
    if let Some(p) = v.plane() {
        return Mixer::new(&p.airframe.effectiveness());
    }
    Mixer::new(&unit_vehicle(v).effectiveness())
}

/// The normalised vehicle the mixer works in (ADR-0030): the frame of
/// `v`, every motor's full thrust 1, the lever 1, the yaw moment per
/// thrust 1 with the sign of `v`'s (negative: the rotors turn the other way
/// from the frame table, ADR-0024 / the board file's spin). Nothing of
/// `v`'s size or mass reaches the control path.
fn unit_vehicle(v: &Vehicle) -> MultirotorParams {
    // A plane has none; its mixer is its airframe's (`vehicle_mixer`).
    let p = v.multirotor().unwrap_or_else(MultirotorParams::quad_x_2kg);
    MultirotorParams {
        arm_m: 1.0,
        max_thrust_n: 1.0,
        yaw_moment_per_thrust_m: if p.yaw_moment_per_thrust_m < 0.0 {
            -1.0
        } else {
            1.0
        },
        ..p
    }
}

/// Mixer units per unit of normalised torque about each axis, PX4's
/// normalisation of its mixing matrix (clean-room log 2026-11-19): roll and
/// pitch share one scale, the larger of `sqrt(Σ m_i² / (k / 2))` over each
/// column's `k` non-zero entries, so a roll demand of 1 moves each motor
/// of a quad X by about 0.71; yaw by its largest entry, so a yaw demand of
/// 1 moves the motors by up to 1. A missing mixer or axis gives 0 (no
/// torque).
fn authority(mixer: &Result<Mixer, MixerError>) -> Vec3 {
    let Ok(m) = mixer else {
        return Vec3::ZERO;
    };
    let scale = |axis: Axis| {
        let (mut sum, mut k, mut max) = (0.0f32, 0u8, 0.0f32);
        for i in 0..m.actuators() {
            let v = m.mix(i, axis);
            if v.abs() > 1e-3 {
                sum += v * v;
                k += 1;
            }
            max = max.max(v);
        }
        (sum, f32::from(k), max)
    };
    let rms = |(sum, k, _): (f32, f32, f32)| {
        if k > 0.0 {
            libm::sqrtf(sum / (0.5 * k))
        } else {
            0.0
        }
    };
    let rp = rms(scale(Axis::Roll)).max(rms(scale(Axis::Pitch)));
    let y = scale(Axis::Yaw).2;
    let inv = |v: f32| {
        if v > 1e-6 && v.is_finite() {
            1.0 / v
        } else {
            0.0
        }
    };
    Vec3::new(inv(rp), inv(rp), inv(y))
}

/// The lowest motor command while armed (`MOT_IDLE`), kept inside its
/// range; a value that is not a number is the default.
fn motor_idle(p: &Params) -> f32 {
    let v = p.allocation.mot_idle;
    if v.is_finite() {
        v.clamp(0.02, 0.2)
    } else {
        IDLE_CMD
    }
}

/// The bench profile's motor limit: the command between idle and full is
/// squeezed into idle .. `BENCH_MOTOR_MAX`, not cut there. Cutting made
/// every motor sit at the limit at mid throttle, so the differences the
/// controller asks for (roll, pitch, yaw) could not be seen on the bench;
/// scaling keeps them, and the highest output is the same.
/// The exact inverse of [`bench_scale`] for a command at or below the cap:
/// the command the squeeze turns into `m` (a thrust hop allocates within
/// the cap and hands this to the squeeze). Not a number is 0.
#[cfg(test)]
fn bench_unscale(m: f32) -> f32 {
    if !m.is_finite() {
        return 0.0;
    }
    if m <= IDLE_CMD {
        return m.max(0.0);
    }
    let k = (BENCH_MOTOR_MAX - IDLE_CMD) / (1.0 - IDLE_CMD);
    (IDLE_CMD + (m.min(BENCH_MOTOR_MAX) - IDLE_CMD) / k).min(1.0)
}

/// A non-finite command (NaN, infinity) is 0, not the limit.
fn bench_scale(m: f32) -> f32 {
    if !m.is_finite() {
        return 0.0;
    }
    if m <= IDLE_CMD {
        return m.min(BENCH_MOTOR_MAX);
    }
    let k = (BENCH_MOTOR_MAX - IDLE_CMD) / (1.0 - IDLE_CMD);
    (IDLE_CMD + (m.min(1.0) - IDLE_CMD) * k).min(BENCH_MOTOR_MAX)
}

/// Stick expo as in PX4: `(1 - e) x + e x^3`, so the full stick still
/// gives the full rate while the centre is softer. `e` outside 0..=1 is
/// clamped.
fn expo(x: f32, e: f32) -> f32 {
    let e = if e.is_finite() {
        e.clamp(0.0, 1.0)
    } else {
        0.0
    };
    let x = x.clamp(-1.0, 1.0);
    (1.0 - e) * x + e * x * x * x
}

/// Position 0..=5 of a six-position mode switch. The boundaries are the
/// midpoints between the pulse widths six-position switches commonly send
/// (1165, 1295, 1425, 1555, 1685, 1815 us), so a 3-position switch lands
/// on 0, 3 and 5.
const fn mode_switch_position(us: u16) -> usize {
    match us {
        0..1230 => 0,
        1230..1360 => 1,
        1360..1490 => 2,
        1490..1620 => 3,
        1620..1750 => 4,
        _ => 5,
    }
}

/// Whether the mode is one the operator flies with RC (falls to failsafe on RC/estimate loss).
const fn is_operator_mode(m: FlightMode) -> bool {
    m.is_operator()
}

/// Whether the command stops the vehicle. The acceptance path of these commands is never
/// closed under any condition; authority and confirmation checks are still done inside `handle_command`.
fn is_stop_command(c: Command) -> bool {
    matches!(
        c,
        Command::Disarm | Command::SetMode(FlightMode::Disarmed) | Command::EmergencyStop { .. }
    )
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_arming;
#[cfg(test)]
mod tests_battery;
#[cfg(test)]
mod tests_calibration;
#[cfg(test)]
mod tests_clock;
#[cfg(test)]
mod tests_crash;
#[cfg(test)]
mod tests_estimate;
#[cfg(test)]
mod tests_failsafe;
#[cfg(test)]
mod tests_fence;
#[cfg(test)]
mod tests_gcs;
#[cfg(test)]
mod tests_hop;
#[cfg(test)]
mod tests_hover;
#[cfg(test)]
mod tests_imu_loss;
#[cfg(test)]
mod tests_land;
#[cfg(test)]
mod tests_liftoff;
#[cfg(test)]
mod tests_manual;
#[cfg(all(test, feature = "nn"))]
mod tests_nn;
#[cfg(all(test, feature = "nn"))]
mod tests_nn_strict;
#[cfg(test)]
mod tests_platform;
#[cfg(test)]
mod tests_profile;
#[cfg(test)]
mod tests_rate_loop;
#[cfg(test)]
mod tests_rc;
#[cfg(test)]
mod tests_touchdown;
