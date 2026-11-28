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
//! # Phase 1: Stabilize
//!
//! Chain: InEKF estimation → attitude (P) + angular-rate (PX4's PID, ADR-0030) control →
//! effectiveness-matrix allocation (ADR-0019). The only supported flight mode is [`FlightMode::Stabilize`]:
//! the RC sticks give tilt angle, yaw rate and collective thrust.
//!
//! **Arm conditions** (every rejection produces an event): the estimate is good enough
//! for attitude control, the compliance decision allows arming, RC is connected and the throttle stick is at the bottom.
//!
//! **RC loss** (no frame for 0.5 s, or the receiver failsafe flag):
//! [`FlightMode::SafetyOverride`]: level attitude, controlled descent at 0.7 m/s,
//! automatic disarm 1 s after touchdown. The operator can select
//! Stabilize again when RC returns. If the attitude estimate is lost in flight, the same
//! mode is entered; without attitude (or without a height estimate) the vehicle descends on a
//! sink thrust until the IMU finds the floor or a time bound passes, then disarms (ADR-0036,
//! `blind.rs`; without attitude on angular-rate damping only).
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
pub mod battery;
mod blind;
mod ground;
pub mod hop;
pub mod hover;
mod mag_cal;
pub mod params;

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
#[derive(Clone, Debug)]
pub struct Autopilot {
    config: Config,
    mode: FlightMode,
    last_t: Option<Timestamp>,
    steps: u64,
    estimator: Estimator,
    att_ctrl: AttitudeController,
    climb_ctrl: ClimbRateController,
    vel_ctrl: HorizontalVelocityController,
    /// PositionHold's stick shaping (PX4's acceleration-based Position
    /// mode, DL122): moving while the stick is out or the vehicle brakes.
    stick_acc: StickAccelerationXy,
    /// PositionHold horizontal position target, local NED `[north, east]`, m.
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
    /// Arm switch state (`None` until the first reading).
    arm_sw: Option<bool>,
    /// Return switch state (`None` until the first reading).
    rtl_sw: Option<bool>,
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
    /// AltHold altitude target, m.
    alt_sp: f32,
    /// Home position, local NED `[north, east]`, m. Recorded at arming (if the position is valid)
    /// or, while on the ground, when the position first becomes valid.
    home_ne: Option<[f32; 2]>,
    /// Home altitude (local), m.
    home_alt_m: f32,
    /// Return phase, the moment the phase started, and the return altitude.
    rtl_phase: RtlPhase,
    rtl_phase_since: Timestamp,
    rtl_alt_m: f32,
    /// Return's progress check: the last check, the height (climb) or the
    /// distance to home (cruise) then, and the count of bad seconds.
    rtl_check_t: Timestamp,
    rtl_check_ref: f32,
    rtl_bad_s: u8,
    compliance: Compliance,
    /// Active parameter values.
    params: Params,
    /// Stored mission and the item being flown.
    mission: Mission,
    mis_index: usize,
    /// When the current waypoint was reached (hold timer).
    mis_reached: Option<Timestamp>,
    /// The last item is done; the vehicle holds where it is.
    mis_done: bool,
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
}

impl Autopilot {
    /// New instance. The initial mode is always [`FlightMode::Disarmed`].
    #[must_use]
    pub fn new(config: Config) -> Self {
        Self {
            mode: FlightMode::Disarmed,
            last_t: None,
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
            mixer: Mixer::new(&unit_vehicle(&config.vehicle).effectiveness()),
            unit: unit_vehicle(&config.vehicle),
            authority: authority(&Mixer::new(&unit_vehicle(&config.vehicle).effectiveness())),
            last_unallocated: Vec3::ZERO,
            last_collective: 0.0,
            last_collective_sp: 0.0,
            last_actuators: config.vehicle.safe_state(),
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
            imu_probe: false,
            landed_by_imu: false,
            low_thrust_s: 0.0,
            manual_low_s: 0.0,
            below_arming: false,
            arm_sw: None,
            rtl_sw: None,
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
            alt_sp: 0.0,
            vel_ctrl: HorizontalVelocityController::multirotor_default(),
            stick_acc: StickAccelerationXy::new(),
            pos_sp_ne: [0.0; 2],
            tilt_sat: false,
            home_ne: None,
            home_alt_m: 0.0,
            rtl_phase: RtlPhase::Climb,
            rtl_phase_since: Timestamp::ZERO,
            rtl_alt_m: 0.0,
            rtl_check_t: Timestamp::ZERO,
            rtl_check_ref: f32::NAN,
            rtl_bad_s: 0,
            compliance: Compliance::new(config.compliance),
            params: config.params,
            mission: Mission::new(),
            mis_index: 0,
            mis_reached: None,
            mis_done: false,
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

        // 1. Time. Time going backwards is not accepted: the state does not advance, but
        //    the stop path is not closed and the actuators stay at the last command.
        if let Some(prev) = self.last_t
            && t < prev
        {
            let by = prev.duration_since(t).as_micros();
            out.events.push(
                t,
                Event::TimeRegression {
                    by_us: u32::try_from(by).unwrap_or(u32::MAX),
                },
            );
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
        if rep.diverged {
            out.events.push(t, Event::EstimatorDiverged);
        }
        if rep.heading_reset {
            out.events.push(t, Event::HeadingReset);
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
                self.home_alt_m = out.state.altitude_m();
            }
            out.height_m = out.state.altitude_m() - self.home_alt_m;
        }

        // 3b. Compliance, before commands: arming sees the current decision.
        self.fence_input = self.fence_input_from(&out.state);
        self.fence_step = self
            .compliance
            .evaluate(t, &self.fence_input, input.remote_id);
        out.compliance = self.fence_step.verdict;
        if self.fence_step.remote_id_failed {
            out.events.push(t, Event::RemoteIdFailed);
        }

        // 3c. Battery, before commands: arming sees the current level.
        let ch = self
            .battery
            .update(t, input.battery, params::battery(&self.params));
        if let Some((cells, voltage_v)) = ch.detected {
            out.events
                .push(t, Event::BatteryDetected { cells, voltage_v });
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

        // 7. Control and allocation.
        self.control(t, &mut out);
        out.mode = self.mode;
        out
    }

    /// RC loss and estimate loss transitions (only while armed).
    fn supervise(&mut self, t: Timestamp, events: &mut EventQueue) {
        let att_ok = self.attitude_ok(t);
        if !self.mode.allows_armed() {
            self.rc_lost = false;
            self.gcs_lost = false;
            return;
        }
        if self.imu_lost && self.estimator.imu_age_us(t) > IMU_LOSS_CUT_US {
            // Silent for too long to come back to a vehicle that flies.
            self.set_mode(t, FlightMode::Disarmed, events);
            return;
        }
        let rc_ok = self.rc_ok(t);
        self.rc_used |= rc_ok;
        // A supervising link lost or back in this step (acted on once).
        let (mut lost, mut back) = (false, false);
        if self.rc_used && !rc_ok && !self.rc_lost {
            self.rc_lost = true;
            events.push(t, Event::RcLost);
            lost = true;
        } else if rc_ok && self.rc_lost {
            self.rc_lost = false;
            events.push(t, Event::RcRestored);
            back = true;
        }
        if !self.rc_needed() {
            // RC_NEED 0: the ground station is the supervising link, with
            // the RC loss's structure (hold, then the action).
            let gcs_ok = self.gcs_ok(t);
            if !gcs_ok && !self.gcs_lost {
                self.gcs_lost = true;
                events.push(t, Event::GroundStationLost);
                lost = true;
            } else if gcs_ok && self.gcs_lost {
                self.gcs_lost = false;
                events.push(t, Event::GroundStationRestored);
                back = true;
            }
        }
        if lost {
            self.link_lost(t, events);
        } else if back {
            self.link_restored(t, events);
        }
        if self.mode == FlightMode::SafetyOverride
            && self.fs_hold
            && self.fs_since.is_some_and(|s| {
                t.duration_since(s) >= params::seconds(self.params.failsafe.hold_s)
            })
        {
            // Hold finished: action. PX4 order: Return; if that is impossible (no home or
            // position) Land in place; if there is no position either, Descend.
            self.fs_hold = false;
            if self.can_return(t) && !self.landed {
                self.enter_return(t, events);
            }
        }
        // The attitude is checked by its level, on every step: whatever way
        // a mode that needs it was entered, it is not flown without it.
        if !att_ok && self.hop.is_some_and(|h| h.ended().is_none()) {
            // A hop comes down on rate damping (its own branch); it
            // never starts a failsafe of its own.
            self.end_hop(t, HopEnd::AttitudeLost, events);
        }
        if !att_ok
            && self.hop.is_none()
            && self.mode != FlightMode::Manual
            && (is_operator_mode(self.mode)
                || matches!(
                    self.mode,
                    FlightMode::ReturnToLaunch | FlightMode::Mission | FlightMode::Land
                ))
        {
            // Attitude lost: descend without waiting.
            self.enter_failsafe(t, false, events);
        }
        // Manual (rate mode, as PX4 Acro) flies on the gyro alone and keeps
        // going without an attitude estimate. A silent gyro gives it no
        // torque (`control`) and, after IMU_LOSS_CUT_US, the disarm above,
        // as every other mode (PX4: stale rates after 1 s, DL267).
        let flags = self.estimator.state(t).flags;
        if self.home_ne.is_none() && flags.supports_position_control() {
            // There was no position at arming: the first valid position
            // becomes home. On the ground it is the take-off point; in the
            // air it is where the vehicle is now (said so), and the
            // horizontal fence acts from here. The vertical reference
            // stays the arming point in the air, so the ceiling does not
            // move up with it (ADR-0035 amendment).
            let st = self.estimator.state(t);
            self.home_ne = Some([st.pos_ned_m.x, st.pos_ned_m.y]);
            if self.landed {
                self.home_alt_m = st.altitude_m();
            } else {
                events.push(t, Event::HomeSetInAir);
            }
        }
        if matches!(self.mode, FlightMode::ReturnToLaunch | FlightMode::Mission)
            && !flags.supports_position_control()
        {
            // Position lost during Return: descend in place (without waiting).
            self.enter_failsafe(t, false, events);
        }
        if self.mode == FlightMode::PositionHold
            && !flags.supports_position_control()
            && flags.vertical_valid
        {
            // Horizontal position lost: if vertical is still available, fall back to altitude hold
            // (the operator flies horizontal with the stick), otherwise failsafe.
            // Same as PX4: Altitude if there is a height estimate, otherwise
            // Stabilized (the operator flies throttle and horizontal with the stick).
            self.alt_sp = self.estimator.state(t).altitude_m();
            self.set_mode(t, FlightMode::AltHold, events);
        }
        if matches!(self.mode, FlightMode::PositionHold | FlightMode::AltHold)
            && !flags.vertical_valid
        {
            // (PositionHold without a height has no position either.)
            self.height_lost(t, rc_ok, events);
        }
        if self.mode == FlightMode::Land && !flags.vertical_valid {
            // Height lost while landing: the failsafe's level, open-loop
            // descent (touchdown can no longer be detected).
            self.enter_failsafe(t, false, events);
        }
        self.supervise_battery(t, events);
        self.supervise_fence(t, events);
        self.supervise_return(t, events);
        self.supervise_tilt(t, att_ok, events);
    }

    /// The tilt cut-off: armed in a self-levelling mode (every mode but
    /// Manual, where the pilot may fly upside down) with a valid attitude,
    /// a tilt beyond the limit for [`TILT_CUTOFF_T`] in a row disarms
    /// (`Event::TiltCutoff`). Arming needs the vehicle within 30 degrees and
    /// a valid estimate, and the timer starts again at every step under the
    /// limit or without an attitude, so neither the estimator's start nor a
    /// single wrong sample can reach it.
    fn supervise_tilt(&mut self, t: Timestamp, att_ok: bool, events: &mut EventQueue) {
        if !self.mode.allows_armed() || self.mode == FlightMode::Manual || !att_ok {
            self.tilt_since = None;
            return;
        }
        let tilt = self.tilt_rad(t);
        let limit = TILT_CUTOFF_RAD
            .max(self.params.stabilize.tilt_max_deg.to_radians() + TILT_CUTOFF_MARGIN_RAD);
        // A NaN tilt is not beyond the limit.
        if tilt.is_nan() || tilt <= limit {
            self.tilt_since = None;
            return;
        }
        let since = *self.tilt_since.get_or_insert(t);
        if t.duration_since(since) >= TILT_CUTOFF_T {
            self.tilt_since = None;
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "0..180 degrees"
            )]
            let tilt_deg = (tilt * 180.0 / core::f32::consts::PI).clamp(0.0, 180.0) as u8;
            events.push(t, Event::TiltCutoff { tilt_deg });
            self.set_mode(t, FlightMode::Disarmed, events);
        }
    }

    /// Ends a running hop for `reason` (reported once; nothing without a
    /// hop or when it has already ended), HL1:
    /// - Counted on the ground (the level stayed under
    ///   [`HOP_AIRBORNE_HOVER_FRACTION`] of hover; a level, not a
    ///   measurement): its own ramp down to idle at the ramp-up rate, then
    ///   the disarm; nothing can fall.
    /// - Counted off the ground (`airborne`, even if the floor still holds
    ///   it), with an attitude and a vertical estimate: Land, as the
    ///   operator's "land here" (PX4 has no hop; its landing is the model):
    ///   a staged descent (`land_descent_mps`) on the climb controller, touchdown
    ///   detected and the thrust taken away before it is believed, then idle
    ///   with no torque and the rate integrator cleared, and the disarm.
    /// - It left, no vertical estimate: neither a descent rate nor a
    ///   touchdown can be known; its ramp down from at most the thrust that
    ///   sinks at [`HOP_DESCEND_ACCEL_MPS2`], hover to idle in no less than
    ///   [`HOP_DESCEND_S`], then the disarm.
    fn end_hop(&mut self, t: Timestamp, reason: HopEnd, events: &mut EventQueue) {
        let hover = self.hover.get();
        let idle = motor_idle(&self.params);
        let st = self.estimator.state(t);
        let can_land = st.flags.supports_attitude_control() && st.flags.vertical_valid;
        let Some(h) = self.hop.as_mut() else {
            return;
        };
        let (cap, rate) = if h.airborne {
            slow_ramp(hover, idle)
        } else {
            (f32::INFINITY, f32::INFINITY)
        };
        let land = h.airborne && can_land;
        if !h.end(t, reason, cap, rate) {
            return;
        }
        events.push(t, Event::ThrustHopEnded { reason });
        if land {
            // The hop has said why it ended; the mode change takes it.
            self.enter_land(t, events);
        }
    }

    /// Whether RC supervises flights (`RC_NEED` 1, the default) rather than
    /// the ground station.
    fn rc_needed(&self) -> bool {
        self.params.rc.need != 0
    }

    /// A ground-station heartbeat within [`GCS_TIMEOUT`] before `t`.
    fn gcs_ok(&self, t: Timestamp) -> bool {
        self.gcs_t
            .is_some_and(|at| t >= at && t.duration_since(at) <= GCS_TIMEOUT)
    }

    /// A supervising link (RC, or the ground station with `RC_NEED` 0) was
    /// lost: from a mode the operator flies, or Mission, the failsafe's
    /// Hold first (PX4: wait for the link to return), then the action.
    /// Land, Return and the failsafe itself carry on.
    fn link_lost(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.hop.is_some() {
            // A hop ramps down by itself: nothing to wait for.
            self.end_hop(t, HopEnd::LinkLost, events);
        } else if is_operator_mode(self.mode) || self.mode == FlightMode::Mission {
            self.enter_failsafe(t, true, events);
        }
    }

    /// A lost link came back: during the Hold, control goes back to the
    /// mode before it, once no supervising link is lost any more. Not
    /// without an attitude estimate, unless that mode was Manual (which
    /// flies on the gyro): the estimate's loss is acted on as it happens,
    /// and during the hold it happened in the failsafe, which keeps the
    /// vehicle.
    fn link_restored(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.mode == FlightMode::SafetyOverride
            && self.fs_hold
            && !self.fence_forced
            && !self.rc_lost
            && !self.gcs_lost
            && (self.fs_prior == FlightMode::Manual || self.attitude_ok(t))
        {
            let prior = self.fs_prior;
            self.fs_since = None;
            self.fs_hold = false;
            self.set_mode(t, prior, events);
        }
    }

    /// The height estimate went away in AltHold (or in PositionHold with
    /// the position): Stabilize while fresh RC frames give the pilot the
    /// throttle (PX4's fallback); without them Stabilize would idle the
    /// motors in the air (no stick is a stick at the bottom), so the
    /// failsafe's level descent instead (`RC_NEED` 0, a commanded hover).
    fn height_lost(&mut self, t: Timestamp, rc_ok: bool, events: &mut EventQueue) {
        if rc_ok {
            self.set_mode(t, FlightMode::Stabilize, events);
        } else {
            self.enter_failsafe(t, false, events);
        }
    }

    /// The critical battery level in the air (ADR-0023): `BAT_CRIT_ACT` 1
    /// lands where it is, 2 returns home (lands when Return is not
    /// possible), 0 only warns. Once a flight. A landing already under way
    /// (Land, the failsafe descent) is kept: it is the more severe action,
    /// as in PX4's failsafe order. Return is replaced by Land when the
    /// action is Land. On the ground nothing happens (arming is refused
    /// under the warning level anyway).
    fn supervise_battery(&mut self, t: Timestamp, events: &mut EventQueue) {
        if self.hop.is_some() && !self.bat_handled && self.battery.is_critical() {
            // A hop ends on a critical pack whatever `BAT_CRIT_ACT` says,
            // on the ground too: it is a test, not a flight to finish.
            self.bat_handled = true;
            self.end_hop(t, HopEnd::BatteryCritical, events);
            return;
        }
        if self.bat_handled || !self.battery.is_critical() || self.landed {
            return;
        }
        self.bat_handled = true;
        let act = self.params.battery.crit_act;
        let landing = self.mode == FlightMode::Land
            || (self.mode == FlightMode::SafetyOverride && !self.fs_hold);
        if act == 0 || landing {
            self.bat_forced = landing && act != 0;
            return;
        }
        self.bat_forced = true;
        if act == 2 && self.can_return(t) {
            if self.mode != FlightMode::ReturnToLaunch {
                self.enter_return(t, events);
            }
        } else if self.attitude_ok(t) && self.estimator.state(t).flags.vertical_valid {
            self.enter_land(t, events);
        } else {
            // No height estimate: the failsafe's level descent.
            self.enter_failsafe(t, false, events);
        }
    }

    /// Geofence breach and restore (armed only).
    ///
    /// On a breach in the air the configured action is forced; on the
    /// ground only the event is raised and the landed vehicle disarms as
    /// usual.
    fn supervise_fence(&mut self, t: Timestamp, events: &mut EventQueue) {
        if let Some(zone) = self.fence_step.breached {
            events.push(t, Event::GeofenceBreach { zone });
            let action = self.compliance.config().geofence.action;
            if !self.landed && action != FenceAction::Warn {
                self.fence_forced = true;
                if self.bat_forced || self.landing_now() {
                    // A battery action in force is not replaced: it brings
                    // the vehicle down (or home) on a pack that cannot
                    // wait. A landing under way is not replaced by Return
                    // either (PX4's failsafe: "if already landing, do not go
                    // into Return"; D7c). Manual modes stay refused outside
                    // the fence.
                } else if action == FenceAction::Return && self.can_return(t) {
                    if self.mode != FlightMode::ReturnToLaunch {
                        self.enter_return(t, events);
                    }
                } else if self.mode != FlightMode::SafetyOverride || self.fs_hold {
                    // PX4: brake, then land where it stopped; flying back
                    // to the breach point would take it inside before the
                    // touchdown (ADR-0035).
                    self.forced_landing(t, events);
                }
            }
        }
        if let Some(zone) = self.fence_step.escalated
            && self.fence_forced
            && !self.landed
        {
            // The action did not bring it back: 20 m further out than the
            // breach (ArduPilot's backup fence), the forced landing; a
            // landing 20 m further on still, level (its position loop is
            // not working: PX4's Descend). Never a motor cut (D7c).
            let level = self.landing_now();
            events.push(t, Event::GeofenceEscalated { zone, level });
            if level {
                self.level_landing = true;
            } else {
                self.forced_landing(t, events);
            }
        }
        if self.fence_step.restored {
            events.push(t, Event::GeofenceRestored);
            self.fence_forced = false;
        }
    }

    /// Whether a landing is under way: Land, or the failsafe's descent.
    fn landing_now(&self) -> bool {
        self.mode == FlightMode::Land || (self.mode == FlightMode::SafetyOverride && !self.fs_hold)
    }

    /// The fence's forced landing (ADR-0035 decision 2): it brakes and
    /// lands where it stops, mode changes refused while outside.
    fn forced_landing(&mut self, t: Timestamp, events: &mut EventQueue) {
        self.enter_failsafe(t, false, events);
        self.brake_to_stop = true;
    }

    /// Return's progress check (D7c), once a second in its climb and its
    /// cruise: a climb that gains nothing for [`RTL_CLIMB_STALL_S`], or a
    /// cruise that gets no closer to home for [`RTL_PROGRESS_STALL_S`]
    /// (net of the good seconds), lands where it is: the fence's forced
    /// landing while the fence forces Return, Land otherwise (the pilot may
    /// take over from it). Both hold the position as they descend, which
    /// in a wind beyond the vehicle drifts least; a wrong heading has
    /// already made the position invalid (ADR-0037) and a forced landing
    /// still going out descends level (the fence's second escalation). The
    /// loiter has its own time and the descent is a landing already.
    fn supervise_return(&mut self, t: Timestamp, events: &mut EventQueue) {
        let climbing = self.rtl_phase == RtlPhase::Climb;
        if self.mode != FlightMode::ReturnToLaunch
            || self.landed
            || !(climbing || self.rtl_phase == RtlPhase::Return)
        {
            return;
        }
        let Some(home) = self.home_ne else {
            return;
        };
        if t < self.rtl_check_t || t.duration_since(self.rtl_check_t) < RTL_CHECK_PERIOD {
            return;
        }
        let st = self.estimator.state(t);
        let now = if climbing {
            st.altitude_m()
        } else {
            let (n, e) = (st.pos_ned_m.x - home[0], st.pos_ned_m.y - home[1]);
            libm::sqrtf(n * n + e * e)
        };
        if !self.return_stalled(t, now, climbing) {
            return;
        }
        events.push(t, Event::ReturnStalled { climbing });
        if self.fence_forced {
            self.forced_landing(t, events);
        } else {
            self.enter_land(t, events);
        }
    }

    /// One second of Return's progress check: `now` the height (climbing)
    /// or the distance to home (cruise). Whether the count of bad seconds
    /// has reached its limit.
    fn return_stalled(&mut self, t: Timestamp, now: f32, climbing: bool) -> bool {
        let before = self.rtl_check_ref;
        self.rtl_check_t = t;
        self.rtl_check_ref = now;
        if !(before.is_finite() && now.is_finite()) {
            return false;
        }
        let (gained, min, limit) = if climbing {
            (now - before, RTL_CLIMB_MIN_M, RTL_CLIMB_STALL_S)
        } else {
            (before - now, RTL_PROGRESS_MIN_M, RTL_PROGRESS_STALL_S)
        };
        self.rtl_bad_s = if gained < min {
            self.rtl_bad_s.saturating_add(1)
        } else {
            self.rtl_bad_s.saturating_sub(1)
        };
        self.rtl_bad_s >= limit
    }

    /// Starts Return's progress check afresh (a new Return or phase).
    fn restart_return_check(&mut self, t: Timestamp) {
        self.rtl_check_t = t;
        self.rtl_check_ref = f32::NAN;
        self.rtl_bad_s = 0;
    }

    /// Compliance input from the estimate and home.
    fn fence_input_from(&self, st: &core_types::State) -> FenceInput {
        let home = self.home_ne;
        FenceInput {
            home_set: home.is_some(),
            horizontal_valid: st.flags.supports_position_control(),
            vertical_valid: st.flags.vertical_valid,
            offset_ne_m: home.map_or([0.0; 2], |h| [st.pos_ned_m.x - h[0], st.pos_ned_m.y - h[1]]),
            height_m: st.altitude_m() - self.home_alt_m,
        }
    }

    /// Enters failsafe. `hold`: for `FS_HOLD_T` before the action,
    /// position/altitude is held (no waiting if there is no height estimate).
    fn enter_failsafe(&mut self, t: Timestamp, hold: bool, events: &mut EventQueue) {
        // If there is a position estimate, it holds in place and descends there.
        let st = self.estimator.state(t);
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        self.alt_sp = st.altitude_m();
        self.fs_prior = self.mode;
        self.fs_since = Some(t);
        self.fs_hold = hold && st.flags.vertical_valid;
        self.brake_to_stop = false;
        self.level_landing = false;
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.climb_ctrl.reset();
        self.landing_since = None;
        self.idle_since = None;
        self.blind = None;
        self.set_mode(t, FlightMode::SafetyOverride, events);
    }

    /// Whether Return can be entered: needs a home position and a horizontal position estimate.
    fn can_return(&self, t: Timestamp) -> bool {
        self.home_ne.is_some() && self.estimator.state(t).flags.supports_position_control()
    }

    /// The descent rate of an automatic landing (Return, Land, the
    /// failsafe's descent, a mission's Land), m/s, positive down, as PX4's
    /// landing stage: `ALT_VEL_DOWN` above `LAND_SLOW_ALT`, `FS_DESCENT_VEL`
    /// below `LAND_FINAL_ALT`, linear in the height above home between them.
    /// `LAND_SLOW_ALT` is read as at least `LAND_FINAL_ALT`. A height that
    /// is not a number gives the landing rate (the slow side).
    fn land_descent_mps(&self, st: &core_types::State) -> f32 {
        let slow = self.params.failsafe.descent_vel_mps;
        let fast = self.params.altitude.vel_down_mps;
        let low = self.params.landing.final_alt_m;
        let high = self.params.landing.slow_alt_m.max(low);
        let h = st.altitude_m() - self.home_alt_m;
        if !h.is_finite() || h <= low {
            slow
        } else if h >= high {
            fast
        } else {
            slow + (fast - slow) * (h - low) / (high - low)
        }
    }

    /// Enters Land: descends where it is (`land_descent_mps`), holding the
    /// horizontal position when the estimate supports it, otherwise level;
    /// touchdown is detected as in the failsafe landing and the vehicle
    /// disarms on the ground. The climb integrator is kept from a height
    /// mode (no sag at entry) and reset from a manual-throttle one, whose
    /// controller has not been running.
    fn enter_land(&mut self, t: Timestamp, events: &mut EventQueue) {
        let st = self.estimator.state(t);
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        self.alt_sp = st.altitude_m();
        if self.manual_throttle() || self.mode == FlightMode::SafetyOverride {
            self.climb_ctrl.reset();
        }
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.fs_since = None;
        self.fs_hold = false;
        self.brake_to_stop = false;
        self.level_landing = false;
        self.landing_since = None;
        self.idle_since = None;
        self.blind = None;
        // The mode switch leaves Land on its next change, not on the next
        // frame (it acts "once" when its position is not known).
        if let Some(us) = self.rc_channel_us(self.params.rc.mode_ch) {
            self.mode_pos = Some(mode_switch_position(us));
        }
        self.set_mode(t, FlightMode::Land, events);
    }

    /// Enters Return: climbs in place to the return altitude, then goes
    /// home, waits above it, descends and disarms on the ground.
    ///
    /// The return altitude is `RTL_RETURN_ALT` above the home altitude; if the vehicle is already
    /// higher, it returns at the current altitude without descending. The vertical-speed
    /// integrator is not reset (hover thrust is kept, no sag
    /// at entry).
    fn enter_return(&mut self, t: Timestamp, events: &mut EventQueue) {
        let st = self.estimator.state(t);
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        self.brake_to_stop = false;
        self.rtl_alt_m = st
            .altitude_m()
            .max(self.home_alt_m + self.params.rtl.return_alt_m);
        if let Some(ceiling) = self.compliance.ceiling_m() {
            // Never return above the fence ceiling.
            self.rtl_alt_m = self.rtl_alt_m.min(self.home_alt_m + ceiling);
        }
        self.alt_sp = self.rtl_alt_m;
        self.rtl_phase = RtlPhase::Climb;
        self.rtl_phase_since = t;
        self.restart_return_check(t);
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.landing_since = None;
        self.idle_since = None;
        self.set_mode(t, FlightMode::ReturnToLaunch, events);
    }

    /// Return phase transitions.
    fn advance_return(&mut self, t: Timestamp, st: &core_types::State) {
        let Some(home) = self.home_ne else {
            return;
        };
        let next = match self.rtl_phase {
            RtlPhase::Climb if st.altitude_m() >= self.rtl_alt_m - 0.5 => {
                self.pos_sp_ne = home;
                Some(RtlPhase::Return)
            }
            RtlPhase::Return => {
                let d = libm::sqrtf(
                    (st.pos_ned_m.x - home[0]) * (st.pos_ned_m.x - home[0])
                        + (st.pos_ned_m.y - home[1]) * (st.pos_ned_m.y - home[1]),
                );
                let v = libm::sqrtf(st.ground_speed_squared());
                (d < RTL_ARRIVE_RADIUS_M && v < RTL_ARRIVE_SPEED_MPS).then_some(RtlPhase::Loiter)
            }
            RtlPhase::Loiter
                if t.duration_since(self.rtl_phase_since)
                    >= params::seconds(self.params.rtl.loiter_s) =>
            {
                Some(RtlPhase::Descend)
            }
            _ => None,
        };
        if let Some(n) = next {
            self.rtl_phase = n;
            self.rtl_phase_since = t;
            self.restart_return_check(t);
            // A nudge's braking in the climb ends with it: the next phase
            // has a target of its own (home).
            self.brake_to_stop = false;
        }
    }

    /// The sticks may nudge a forced fence landing (ADR-0035 amendment):
    /// the fence's `SafetyOverride` descent, with fresh RC and no touchdown
    /// suspected (the nudge yields to the touchdown handling).
    fn forced_landing_nudge(&self, t: Timestamp) -> bool {
        self.fence_forced
            && self.mode == FlightMode::SafetyOverride
            && !self.fs_hold
            && self.landing_since.is_none()
            && self.rc_ok(t)
    }

    /// Whether the sticks nudge Return now (ADR-0035 amendment): in the
    /// descent of any Return until a touchdown is suspected (ArduPilot's
    /// reposition); in the other phases only when the fence forced it
    /// (sideways and inward; in the cruise sideways only). Fresh RC only.
    fn return_nudge(&self, t: Timestamp) -> bool {
        let phase = match self.rtl_phase {
            RtlPhase::Descend => self.landing_since.is_none(),
            RtlPhase::Climb | RtlPhase::Return | RtlPhase::Loiter => self.fence_forced,
        };
        phase && self.rc_ok(t)
    }

    /// F3 (PX4's estimator reset handlers): a reset moves the estimate,
    /// not the vehicle, so what the vehicle holds "here" moves with it,
    /// by the reported delta: the PositionHold point, the Land and failsafe
    /// point (the brake point included), Return's climb point, and the
    /// hold height of the height modes. Places stay where they are: home
    /// (the fence and Return's target), a waypoint, a height above home
    /// (Return's and the mission's). The heading to hold turns with a
    /// heading reset in every mode.
    fn follow_estimator_reset(&mut self, rep: &core_estimator::Report) {
        if rep.heading_reset && rep.heading_delta_rad.is_finite() {
            self.yaw_sp = wrap_pi(self.yaw_sp + rep.heading_delta_rad);
        }
        let Some(d) = rep.pos_reset_ned_m.filter(|d| d.is_finite()) else {
            return;
        };
        let here = match self.mode {
            FlightMode::PositionHold | FlightMode::Land | FlightMode::SafetyOverride => true,
            FlightMode::ReturnToLaunch => self.rtl_phase == RtlPhase::Climb,
            _ => false,
        };
        if here {
            self.pos_sp_ne[0] += d.x;
            self.pos_sp_ne[1] += d.y;
        }
        if matches!(
            self.mode,
            FlightMode::PositionHold
                | FlightMode::AltHold
                | FlightMode::Land
                | FlightMode::SafetyOverride
        ) {
            // Altitude is up, the delta's z down.
            self.alt_sp -= d.z;
        }
    }

    fn control(&mut self, t: Timestamp, out: &mut Outputs) {
        let dt = self.config.dt_s();
        let st = out.state;
        // Everything below is normalised as in PX4 (ADR-0030): collective
        // 0..1 the motor command, torque 1 the normalised mixer's full
        // demand about an axis.
        let rp = (
            self.params.rate.rp_p,
            self.params.rate.rp_i,
            self.params.rate.rp_d,
        );
        let (yp, yi) = (self.params.rate.y_p, self.params.rate.y_i);
        self.att_ctrl.set_rate_gains(
            Vec3::new(rp.0, rp.0, yp),
            Vec3::new(rp.1, rp.1, yi),
            Vec3::new(rp.2, rp.2, 0.0),
        );
        self.att_ctrl.set_unallocated(self.last_unallocated);
        self.learn_hover(&st, dt);
        let hover = self.hover.get();
        let climb = st.climb_rate_mps();
        // PX4: the rate integrators are frozen while the vehicle is maybe
        // landed, which its land detector reads from a low thrust.
        let idle = motor_idle(&self.params);
        // PX4 reads the thrust set point, not what the mixer made of it.
        let c = self.last_collective_sp;
        let maybe_landed = if self.manual_throttle() || self.hop.is_some() {
            c <= idle + MAYBE_LANDED_MANUAL
        } else {
            c <= idle + MAYBE_LANDED_HOVER_SHARE * (hover - idle).max(0.0)
        };
        // A hop still on the ground holds it at zero (HL1).
        let hop_grounded = self.hop.is_some_and(|h| !h.airborne);
        // A suspected touchdown (ADR-0036) freezes it too, as PX4 freezes
        // it while maybe landed: on the floor a held attitude error winds it
        // up against the feet.
        let suspected = self.touchdown_suspected(t);
        // `ALLOC_AIR_GROUND` 1: landed with a manual throttle, the
        // integrator is held at zero (cleared every step), not frozen, while
        // P and D act on the sticks (DL-new-airground).
        let ground_hold = self.air_on_ground();
        if ground_hold {
            self.att_ctrl.clear_integrator();
        }
        self.att_ctrl
            .set_integrating(!maybe_landed && !hop_grounded && !suspected && !ground_hold);
        self.near_ground =
            st.flags.vertical_valid && st.altitude_m() - self.home_alt_m < NEAR_GROUND_M;
        self.below_arming =
            st.flags.vertical_valid && st.altitude_m() - self.home_alt_m < -BELOW_ARMING_M;
        // The IMU's ground cue (HL3) runs every armed step; the landing
        // descents read it in `update_landed`.
        if self.mode.allows_armed() {
            let clipped_now = self.accel_clip_t == Some(t);
            self.imu_ground.update(
                t,
                dt,
                libm::sqrtf(self.accel_mps2.norm_squared()),
                clipped_now,
                libm::sqrtf(st.gyro_rps.norm_squared()),
            );
        } else {
            self.imu_ground = ground::GroundCue::new();
            self.imu_probe = false;
        }
        let low_auto = c <= idle + MAYBE_LANDED_HOVER_SHARE * (hover - idle).max(0.0);
        self.low_thrust_s = if !self.landing_descent() || self.landed {
            0.0
        } else if low_auto {
            self.low_thrust_s + dt
        } else {
            (self.low_thrust_s - dt).max(0.0)
        };
        if !self.mode.allows_armed() {
            self.last_height_m = None;
        } else if st.flags.vertical_valid && st.altitude_m().is_finite() {
            self.last_height_m = Some(st.altitude_m() - self.home_alt_m);
        }
        self.stick_landing = false;
        let (collective, torque, control_mode) = match self.mode {
            FlightMode::Stabilize if self.hop.is_some() => {
                self.fly_hop(t, &st, hover, &mut out.events)
            }
            FlightMode::Manual
            | FlightMode::Stabilize
            | FlightMode::AltHold
            | FlightMode::PositionHold => {
                let yaw_rate_only = self.yaw_rate_only();
                if yaw_rate_only {
                    // No heading is held: the target follows the measured
                    // heading, so a mode that holds one starts from here.
                    self.yaw_sp = st.att.to_euler().z;
                }
                let sp = if self.mode == FlightMode::PositionHold {
                    self.position_attitude_setpoint(&st, dt, true)
                } else {
                    self.stick_attitude_setpoint(dt)
                };
                let sp = if suspected {
                    self.ground_contact_setpoint(&st)
                } else {
                    sp
                };
                let (collective, mode, wants_up, wants_down) = if self.manual_throttle() {
                    let thr = self.stick(RC_THROTTLE).map_or(0.0, |v| 0.5 * (v + 1.0));
                    let at_min = thr < THROTTLE_IDLE_MAX;
                    let c = if at_min {
                        0.0
                    } else if self.mode == FlightMode::Manual {
                        // Rate mode (as PX4 Acro): the stick is the thrust,
                        // whatever the attitude.
                        if thr.is_finite() { thr.max(0.0) } else { 0.0 }
                    } else {
                        tilt_compensate(thr, st.att)
                    };
                    let (up, down) = self.manual_takeoff_landing(&st, climb, at_min, c, hover);
                    self.manual_low_s = if at_min && !self.landed {
                        self.manual_low_s + dt
                    } else {
                        0.0
                    };
                    (
                        c,
                        if self.mode == FlightMode::Manual {
                            ControlMode::RateControl
                        } else {
                            ControlMode::AttitudeControl
                        },
                        up,
                        down,
                    )
                } else {
                    self.manual_low_s = 0.0;
                    let v_sp = self.althold_climb_setpoint(st.altitude_m());
                    let v_sp = self.compliance.limit_climb(&self.fence_input, v_sp);
                    let asked = v_sp;
                    self.stick_landing = self.near_ground
                        && asked < 0.0
                        && (asked >= -SLOW_DESCENT_MPS || climb.abs() <= SLOW_DESCENT_MEASURED_MPS);
                    let v_sp = self.takeoff_ramp_limit(v_sp, dt);
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let c = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    let m = if self.mode == FlightMode::PositionHold {
                        ControlMode::PositionControl
                    } else {
                        ControlMode::VelocityControl
                    };
                    (
                        c,
                        m,
                        asked > 0.3 || self.takeoff_pending,
                        asked < -0.3 && self.takeoff_ramp.is_none(),
                    )
                };
                self.update_landed(t, climb, wants_up, wants_down);
                if self.manual_throttle() && !self.landed && self.manual_low_s >= MANUAL_LOW_LAND_S
                {
                    // PX4's minimum-thrust path: the stick at the bottom
                    // this long is on the ground, also without a height
                    // estimate (a bench or baro-less vehicle) or with a noisy
                    // one; a measured fall is not.
                    // A NaN vertical speed with an estimate counts as a fall.
                    let falling = st.flags.vertical_valid
                        && (climb.is_nan() || climb.abs() >= MANUAL_LOW_LAND_MAX_CLIMB_MPS);
                    if !falling {
                        self.landed = true;
                        self.landing_since = None;
                        self.touchdown = 1.0;
                        self.manual_low_s = 0.0;
                        self.att_ctrl.clear_integrator();
                    }
                }
                if !self.landed {
                    // Off the ground: the take-off command is done.
                    self.takeoff_pending = false;
                }
                if self.landed
                    && self.manual_throttle()
                    && self
                        .stick(RC_THROTTLE)
                        .is_none_or(|v| 0.5 * (v + 1.0) < THROTTLE_IDLE_MAX)
                {
                    // Idling on the ground: the take-off reference follows
                    // the height estimate (baro drift is not a climb).
                    self.landed_alt_m = st.altitude_m();
                }
                // On the ground with an automatic throttle the motors idle
                // whatever the climb controller asks for. With a manual
                // throttle only the stick at the bottom is idle: the
                // thrust in newtons says nothing before the gain is learned.
                let low = if self.manual_throttle() {
                    collective <= 0.0
                } else {
                    collective < 0.6 * hover || self.landed
                };
                self.update_idle_disarm(
                    t,
                    low,
                    params::seconds(self.params.arming.disarm_idle_s),
                    &mut out.events,
                );
                // Bench profile (props off): the sticks still move the
                // motors on the ground, so their response can be checked
                // at any throttle. Nothing flies, so nothing can tip over.
                let bench = self.config.compliance.bench_profile;
                let mut collective = collective;
                // On the ground with the thrust at idle: no moment, the
                // controller settled (the rate integrator would wind up
                // against the ground). In AltHold, if there is no takeoff
                // request, the motors idle. With a manual throttle above
                // the bottom the rate loop runs; its integrator is frozen
                // while maybe landed (ADR-0030).
                if self.landed && !self.manual_throttle() {
                    collective = 0.0;
                }
                // With `ALLOC_AIR_GROUND` 1 and a manual throttle the rate
                // loop runs at the bottom of the stick too (P and D, the
                // integrator held at zero): a stick leans the vehicle on its
                // feet, centred nothing is asked and the motors idle.
                let idle_on_ground =
                    self.landed && !bench && collective <= 0.0 && !self.air_on_ground();
                if self.landed {
                    if idle_on_ground {
                        self.hold_idle(st.gyro_rps, st.att);
                    } else if !bench {
                        // The heading to hold is where the vehicle points
                        // when it leaves the ground (ArduPilot resets its
                        // yaw target while landed for the same reason).
                        self.yaw_sp = st.att.to_euler().z;
                    }
                    self.climb_ctrl.reset();
                    self.vel_ctrl.reset();
                    self.stick_acc = StickAccelerationXy::new();
                    self.alt_sp = st.altitude_m();
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                }
                if idle_on_ground {
                    (collective, Vec3::ZERO, mode)
                } else if self.mode == FlightMode::Manual {
                    // Rate mode: the sticks command body rates; nothing
                    // levels the vehicle.
                    let rate = self.params.manual.rate_dps.to_radians();
                    let yaw_rate = self.params.manual.yaw_rate_dps.to_radians();
                    let e = self.params.manual.expo;
                    let ey = self.params.manual.expo_y;
                    let s = |axis| self.stick(axis).unwrap_or(0.0);
                    let w_sp = Vec3::new(
                        expo(s(RC_ROLL), e) * rate,
                        -expo(s(RC_PITCH), e) * rate,
                        expo(s(RC_YAW), ey) * yaw_rate,
                    );
                    let tq = self.att_ctrl.update_rate(st.gyro_rps, w_sp);
                    (collective, tq, mode)
                } else if yaw_rate_only {
                    // Betaflight angle mode: the yaw stick is a yaw rate;
                    // centred, the yaw rate is only damped.
                    let tq = self.att_ctrl.update_yaw_rate(st.att, st.gyro_rps, &sp);
                    (collective, tq, mode)
                } else {
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    (collective, tq, mode)
                }
            }
            FlightMode::ReturnToLaunch => {
                // Landing is requested only in the landing phase. If Return is
                // selected while on the ground, the vehicle stays on the ground and disarms (home is here anyway).
                let descending = self.rtl_phase == RtlPhase::Descend;
                self.update_landed(t, climb, false, descending);
                if self.landed {
                    self.hold_idle(st.gyro_rps, st.att);
                    self.update_idle_disarm(t, true, FAILSAFE_DISARM_AFTER, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::PositionControl)
                } else {
                    self.advance_return(t, &st);
                    let sticks = self.return_nudge(t);
                    let sp = self.position_attitude_setpoint(&st, dt, sticks);
                    let sp = if suspected {
                        self.ground_contact_setpoint(&st)
                    } else {
                        sp
                    };
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    let v_sp = if descending {
                        -self.land_descent_mps(&st)
                    } else {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        let v = if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, self.params.rtl.climb_vel_mps)
                        } else {
                            0.0
                        };
                        self.compliance.limit_climb(&self.fence_input, v)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    (collective, tq, ControlMode::PositionControl)
                }
            }
            FlightMode::Mission => {
                let item = self.current_item();
                let landing = matches!(item, Some(MissionItem::Land));
                let taking_off = matches!(item, Some(MissionItem::Takeoff { .. }));
                self.update_landed(t, climb, taking_off, landing);
                if self.landed {
                    self.hold_idle(st.gyro_rps, st.att);
                    let after = params::seconds(self.params.arming.disarm_idle_s)
                        .min(Duration::from_millis(1000));
                    self.update_idle_disarm(t, true, after, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::PositionControl)
                } else {
                    self.advance_mission(t, &st, &mut out.events);
                    let sp = self.position_attitude_setpoint(&st, dt, false);
                    let sp = if suspected {
                        self.ground_contact_setpoint(&st)
                    } else {
                        sp
                    };
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    let v_sp = if landing {
                        -self.land_descent_mps(&st)
                    } else {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        let v = if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, self.params.rtl.climb_vel_mps)
                        } else {
                            0.0
                        };
                        self.compliance.limit_climb(&self.fence_input, v)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    (collective, tq, ControlMode::PositionControl)
                }
            }
            FlightMode::SafetyOverride | FlightMode::Land => {
                // One landing for the failsafe and for Land (the operator's
                // "land here"); Land has no hold phase and lets the sticks
                // nudge it while RC is there.
                // No landing is requested in the Hold phase; it is requested in the action (Land/Descend).
                // Without a vertical estimate the climb rate means nothing:
                // "still" would be read as "on the ground" in the air and
                // the motors cut. Landing is then not detected from it; the
                // blind descent below ends it (ADR-0036, H4). Nor with a
                // silent IMU: the climb rate is then the last one predicted.
                let down = !self.fs_hold && st.flags.vertical_valid && !self.imu_lost;
                self.update_landed(t, climb, false, down);
                let blind = !(st.flags.supports_attitude_control() && st.flags.vertical_valid);
                if !blind {
                    // A vertical estimate (back): the closed-loop descent
                    // and its touchdown detection; a blind descent stops.
                    self.blind = None;
                }
                if self.landed {
                    // Touched down: moment is cut, motors drop to idle.
                    self.hold_idle(st.gyro_rps, st.att);
                    self.update_idle_disarm(t, true, FAILSAFE_DISARM_AFTER, &mut out.events);
                    (0.0, Vec3::ZERO, ControlMode::VelocityControl)
                } else if blind {
                    // No height (or no attitude): neither a descent rate
                    // nor a touchdown can be known from a height. The blind
                    // descent (ADR-0036, H4, `blind.rs`): a gentle sink
                    // thrust until the IMU shows the ground (an impact or a
                    // settled 1 g, confirmed by a thrust probe the floor
                    // answers and the air does not) or a time bound from
                    // the last known height passes; then idle. Level with
                    // an attitude (it would otherwise keep the tilt it had
                    // and drift away); rate damping alone without one.
                    let target = self.params.failsafe.descent_vel_mps;
                    let bound = blind::bound_s(self.last_height_m, target);
                    let d = self
                        .blind
                        .get_or_insert_with(|| blind::BlindDescent::new(t, bound));
                    let a = self.accel_mps2;
                    let clipped_now = self.accel_clip_t == Some(t);
                    // A silent IMU measures nothing: its last readings are
                    // not ground cues, nor a sink speed.
                    let (force, rate, sink) = if self.imu_lost {
                        (f32::NAN, f32::NAN, f32::NAN)
                    } else {
                        (
                            libm::sqrtf(a.norm_squared()),
                            libm::sqrtf(st.gyro_rps.norm_squared()),
                            st.vel_ned_mps.z,
                        )
                    };
                    let level = match d.step(
                        t,
                        dt,
                        hover,
                        idle,
                        force,
                        clipped_now && !self.imu_lost,
                        rate,
                        sink,
                        target,
                    ) {
                        blind::Step::Fly(v) => Some(v),
                        blind::Step::Landed => {
                            // The floor carries it: landed, idle, and the
                            // failsafe's disarm 1 s later.
                            self.landed = true;
                            self.landed_by_imu = true;
                            self.att_ctrl.clear_integrator();
                            self.landing_since = None;
                            None
                        }
                        blind::Step::Done => {
                            self.blind = None;
                            self.set_mode(t, FlightMode::Disarmed, &mut out.events);
                            None
                        }
                    };
                    match level {
                        None => {
                            self.hold_idle(st.gyro_rps, st.att);
                            (0.0, Vec3::ZERO, ControlMode::AttitudeControl)
                        }
                        Some(level) if st.flags.supports_attitude_control() => {
                            let sp = AttitudeSetpoint {
                                att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                                yaw_rate_ff_rps: 0.0,
                            };
                            let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                            (
                                tilt_compensate(level, st.att),
                                tq,
                                ControlMode::AttitudeControl,
                            )
                        }
                        Some(level) => {
                            let tq = self.att_ctrl.update_rate(st.gyro_rps, Vec3::ZERO);
                            (level, tq, ControlMode::RateControl)
                        }
                    }
                } else {
                    let nudge = (self.mode == FlightMode::Land && self.rc_ok(t))
                        || self.forced_landing_nudge(t);
                    let sp = if st.flags.supports_position_control() && !self.level_landing {
                        self.position_attitude_setpoint(&st, dt, nudge)
                    } else if nudge {
                        // Level with the sticks centred; the pilot may tilt
                        // it as in Stabilize.
                        self.stick_attitude_setpoint(dt)
                    } else {
                        AttitudeSetpoint {
                            att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                            yaw_rate_ff_rps: 0.0,
                        }
                    };
                    let sp = if suspected {
                        self.ground_contact_setpoint(&st)
                    } else {
                        sp
                    };
                    let tq = self.att_ctrl.update(st.att, st.gyro_rps, &sp);
                    let v_sp = if self.fs_hold {
                        let v = ALT_P * (self.alt_sp - st.altitude_m());
                        if v.is_finite() {
                            v.clamp(-ALT_HOLD_MAX_MPS, ALT_HOLD_MAX_MPS)
                        } else {
                            0.0
                        }
                    } else {
                        -self.land_descent_mps(&st)
                    };
                    let a = self.climb_ctrl.update(v_sp, climb, dt, self.last_sat);
                    let collective = tilt_compensate(hover * (1.0 + a / GRAVITY_MPS2), st.att);
                    (collective, tq, ControlMode::VelocityControl)
                }
            }
            _ => {
                // Disarmed (or a mode unreachable in this version): safe output.
                self.takeoff_ramp = None;
                self.att_ctrl.reset(st.gyro_rps);
                self.last_unallocated = Vec3::ZERO;
                self.last_collective = 0.0;
                self.last_collective_sp = 0.0;
                self.climb_ctrl.reset();
                self.yaw_sp = st.att.to_euler().z;
                self.last_sat = SaturationFlags::default();
                self.last_actuators = self.config.vehicle.safe_state();
                out.actuators = self.last_actuators;
                out.control_mode = ControlMode::Passthrough;
                return;
            }
        };

        // While armed, the control logic may have switched to disarm (landing detection).
        if !self.mode.allows_armed() {
            self.last_actuators = self.config.vehicle.safe_state();
            out.actuators = self.last_actuators;
            out.control_mode = ControlMode::Passthrough;
            return;
        }

        // A suspected touchdown lowers the thrust before it is believed.
        // Not with a manual throttle: the pilot's hand is the thrust.
        let collective = if self.manual_throttle() {
            collective
        } else {
            collective * self.touchdown
        };
        // A silent IMU: the gyro reading is the last one, not the vehicle's
        // rate, and a rate loop on it would hold one torque for ever. No
        // torque, and the loop starts from nothing on the first sample that
        // comes back (this runs on that step too: its filter and derivative
        // take the new reading as their start, not as a jump from the old).
        let torque = if self.imu_lost {
            self.att_ctrl.reset(st.gyro_rps);
            Vec3::ZERO
        } else {
            torque
        };
        let Ok(mixer) = &self.mixer else {
            // Not reachable: no mixer refuses arming. Stop, do not guess.
            self.last_actuators = self.config.vehicle.safe_state();
            out.actuators = self.last_actuators;
            out.control_mode = ControlMode::Passthrough;
            return;
        };
        // A suspected touchdown (ADR-0036): no airmode, so the torque comes
        // down with the thrust instead of raising the motors on one side
        // against the floor (ArduPilot's throttle mix at its minimum in a
        // landing descent; PX4's `MC_AIRMODE` default 0). Landed, airmode
        // is off too unless `ALLOC_AIR_GROUND` keeps it (DL-new-airground):
        // only in the air does the thrust rise for the torques.
        let airmode = if suspected || (self.landed && !self.params.allocation.air_ground) {
            Airmode::Off
        } else {
            Airmode::from_code(self.params.allocation.airmode).unwrap_or_default()
        };
        let bench = self.config.compliance.bench_profile;
        // A thrust hop is not under the bench profile's motor cap (owner,
        // 2026-11-19: 30 % and then 50 % did not lift the first vehicle;
        // the limit of a hop is the ceiling the operator commands). Its
        // outputs are what the allocation chose, with the full torque
        // authority; the cap's squeeze below is for every other mode.
        let hop_free = bench && self.hop.is_some();
        // Into the mixer's units: the collective over all motors, each
        // torque axis by PX4's normalisation; the actuator values are the
        // motor commands (PX4's default linear thrust model,
        // `THR_MDL_FAC` 0).
        #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
        let n = self.unit.motors() as f32;
        let a = self.authority;
        let demand = Wrench {
            force_n: Vec3::new(0.0, 0.0, -collective * n),
            torque_nm: Vec3::new(torque.x * a.x, torque.y * a.y, torque.z * a.z),
        };
        let r = mixer.allocate(&demand, &Limits::uniform(idle, 1.0), airmode);
        let mut act = ActuatorSet::disarmed();
        for (i, v) in r.value.iter().enumerate().take(mixer.actuators()) {
            act.set_motor(i, *v);
        }
        act.saturation = r.saturation;
        act.sanitize();
        if act.saturation.any_torque() {
            out.events.push(t, Event::ActuatorSaturated);
        }
        self.last_sat = act.saturation;
        let u = r.unallocated.torque_nm;
        let per = |v: f32, k: f32| if k > 0.0 { v / k } else { 0.0 };
        self.last_unallocated = Vec3::new(per(u.x, a.x), per(u.y, a.y), per(u.z, a.z));
        self.last_collective = if n > 0.0 {
            -r.achieved.force_n.z / n
        } else {
            0.0
        };
        self.last_collective_sp = if collective.is_finite() {
            collective
        } else {
            0.0
        };
        if bench && !hop_free {
            for m in &mut act.motors {
                *m = bench_scale(*m);
            }
        }
        self.last_actuators = act;
        out.actuators = act;
        out.actuators.sanitize();
        out.control_mode = control_mode;
        out.demanded_wrench = Wrench {
            force_n: Vec3::new(0.0, 0.0, -collective),
            torque_nm: torque,
        };
        // What the rate loop ran on this step (zero when it did not run:
        // the idle paths reset the controller).
        out.rate_sp_rps = self.att_ctrl.rate_setpoint_rps();
    }

    /// One step of a thrust hop (Stabilize with `self.hop`): the level
    /// motor command of the profile as a collective thrust (every motor at
    /// that command when level; no tilt compensation, so a tilted vehicle
    /// gets no more thrust), the attitude held level with the yaw rate at
    /// zero. The rate loop is the same PID as every mode's (ADR-0030), its
    /// integrator held at zero until the level says the vehicle left the
    /// ground, and frozen at idle as PX4 freezes it while maybe landed. The
    /// sticks are not read. The hold's end ends the hop ([`Self::end_hop`]:
    /// Land, or the ramp down); the end of a ramp down disarms.
    fn fly_hop(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        hover: f32,
        events: &mut EventQueue,
    ) -> (f32, Vec3, ControlMode) {
        let Some(h) = self.hop else {
            return (0.0, Vec3::ZERO, ControlMode::AttitudeControl);
        };
        let level = match h.level(t) {
            hop::Level::HoldOver => {
                self.end_hop(t, HopEnd::Completed, events);
                // Handed to Land (no hop left): it flies from the next
                // step, this one keeps the level.
                self.hop
                    .map_or(hop::Level::Fly(h.ceiling()), |h| h.level(t))
            }
            l => l,
        };
        let hop::Level::Fly(level) = level else {
            // The ramp down reached idle.
            self.set_mode(t, FlightMode::Disarmed, events);
            return (0.0, Vec3::ZERO, ControlMode::AttitudeControl);
        };
        // Every motor at `level` when level: the collective is the motor
        // command (ADR-0030).
        let collective = level;
        if let Some(h) = self.hop.as_mut()
            && !h.airborne
            && collective >= HOP_AIRBORNE_HOVER_FRACTION * hover
        {
            h.airborne = true;
            self.landed = false;
            self.landed_by_imu = false;
        }
        let torque = if st.flags.supports_attitude_control() {
            self.yaw_sp = st.att.to_euler().z;
            let sp = AttitudeSetpoint {
                att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
                yaw_rate_ff_rps: 0.0,
            };
            self.att_ctrl.update_yaw_rate(st.att, st.gyro_rps, &sp)
        } else {
            self.att_ctrl.update_rate(st.gyro_rps, Vec3::ZERO)
        };
        (
            if collective.is_finite() {
                collective
            } else {
                0.0
            },
            torque,
            ControlMode::AttitudeControl,
        )
    }

    /// PX4's take-off ramp (`TakeoffHandling`): after a take-off command the
    /// upward climb set point is limited to a value that ramps over
    /// [`TAKEOFF_RAMP_S`] from the one at which the climb controller asks
    /// for no thrust at all (`-g / k_p`) to the climb asked for, so the
    /// thrust rises smoothly from zero instead of stepping to hover; the
    /// climb integrator is held at zero meanwhile.
    fn takeoff_ramp_limit(&mut self, v_sp: f32, dt: f32) -> f32 {
        let Some(p) = self.takeoff_ramp else {
            return v_sp;
        };
        let init = -GRAVITY_MPS2 / self.climb_ctrl.kp();
        // Deviation from PX4, which resets the climb integrator only before
        // the ramp: here the ramp ends at the climb a short take-off asks
        // for (0.3 m: 0.4 m/s), not at PX4's 1.5 m/s take-off speed, and an
        // integrator wound down over the ramp's 3 s then kept the nano on
        // the ground for seconds more. It is held at zero through the ramp.
        self.climb_ctrl.reset();
        let p = (p + dt / TAKEOFF_RAMP_S).min(1.0);
        self.takeoff_ramp = (p < 1.0).then_some(p);
        v_sp.min(init + p * (v_sp - init))
    }

    fn hold_idle(&mut self, gyro: Vec3, att: core_types::Quat) {
        self.att_ctrl.reset(gyro);
        self.yaw_sp = att.to_euler().z;
    }

    /// Stabilize and AltHold: the yaw is a rate only and no heading is held
    /// (as PX4, DL70). Every other mode holds its heading.
    fn yaw_rate_only(&self) -> bool {
        matches!(self.mode, FlightMode::Stabilize | FlightMode::AltHold)
    }

    /// Attitude target from the RC sticks (shared by Stabilize and AltHold).
    fn stick_attitude_setpoint(&mut self, dt: f32) -> AttitudeSetpoint {
        let tilt_max = self
            .params
            .stabilize
            .tilt_max_deg
            .to_radians()
            .min(self.tilt_cap_rad());
        let roll = self.stick(RC_ROLL).unwrap_or(0.0) * tilt_max;
        let pitch = -self.stick(RC_PITCH).unwrap_or(0.0) * tilt_max;
        let yaw_rate =
            self.stick(RC_YAW).unwrap_or(0.0) * self.params.stabilize.yaw_rate_dps.to_radians();
        self.yaw_sp = wrap_pi(self.yaw_sp + yaw_rate * dt);
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
    }

    /// PositionHold attitude target: position → speed → acceleration → tilt.
    ///
    /// If `sticks` is set and the roll/pitch sticks are outside the dead zone, they
    /// command an acceleration in the yaw frame that settles at `POS_VEL_MAX`
    /// (PX4's acceleration-based stick, `StickAccelerationXy`); the position
    /// target follows the vehicle. Released, it brakes within `POS_ACC_HOR`,
    /// `POS_JERK_MAX` and the tilt limit and holds where it stops.
    /// `sticks == false` (failsafe) only holds the target.
    fn position_attitude_setpoint(
        &mut self,
        st: &core_types::State,
        dt: f32,
        sticks: bool,
    ) -> AttitudeSetpoint {
        let yaw_rate = if sticks {
            self.stick(RC_YAW).unwrap_or(0.0) * self.params.stabilize.yaw_rate_dps.to_radians()
        } else {
            0.0
        };
        self.yaw_sp = wrap_pi(self.yaw_sp + yaw_rate * dt);
        let pos = [st.pos_ned_m.x, st.pos_ned_m.y];
        let vel = [st.vel_ned_mps.x, st.vel_ned_mps.y];
        let (sr, sp) = if sticks {
            (
                self.stick(RC_ROLL).unwrap_or(0.0),
                self.stick(RC_PITCH).unwrap_or(0.0),
            )
        } else {
            (0.0, 0.0)
        };
        let yaw = st.att.to_euler().z;
        let stick = sr.abs() > ALT_DEADBAND || sp.abs() > ALT_DEADBAND;
        // A forced Return's cruise keeps its target (home); the stick only
        // adds a sideways speed (ADR-0035 amendment).
        let cruise = self.mode == FlightMode::ReturnToLaunch && self.rtl_phase == RtlPhase::Return;
        // Stick: forward = pitch stick up, right = roll stick right.
        let stick_ne = {
            let (fwd, right) = if stick { (sp, sr) } else { (0.0, 0.0) };
            let (s, c) = (libm::sinf(yaw), libm::cosf(yaw));
            [c * fwd - s * right, s * fwd + c * right]
        };
        let v_max = self.params.position.vel_max_mps;
        let stick_v = [stick_ne[0] * v_max, stick_ne[1] * v_max];
        let tilt_max = self
            .params
            .position
            .tilt_max_deg
            .to_radians()
            .min(self.tilt_cap_rad());
        // The stick shapes a velocity set point (DL122) while it is out and
        // while the vehicle brakes after it; then the position is held
        // where the set point reached zero.
        let shaping = sticks && !cruise && (stick || self.stick_acc.moving());
        let mut accel_ff = [0.0f32; 2];
        let v_sp = if shaping {
            if !self.stick_acc.moving() {
                // From a hold: start from the velocity flown.
                self.stick_acc.reset(vel);
            }
            let lim = StickLimits {
                vel_max_mps: v_max,
                accel_mps2: self.params.position.acc_hor_mps2,
                jerk_mps3: self.params.position.jerk_max_mps3,
                accel_tilt_mps2: GRAVITY_MPS2 * libm::tanf(tilt_max),
            };
            self.stick_acc.update(stick_ne, &lim, dt);
            self.pos_sp_ne = pos;
            if self.fence_forced && stick {
                // Released, it brakes and holds where it stops: the
                // position loop never pulls it back out (ADR-0035).
                self.brake_to_stop = true;
            }
            accel_ff = self.stick_acc.acceleration();
            self.stick_acc.velocity()
        } else {
            self.stick_acc = StickAccelerationXy::new();
            if self.brake_to_stop {
                // Braking: the target rides with the vehicle (speed target
                // zero) until it is slow; that point is where it lands.
                if libm::sqrtf(vel[0] * vel[0] + vel[1] * vel[1]) > BRAKE_DONE_MPS {
                    self.pos_sp_ne = pos;
                } else {
                    self.brake_to_stop = false;
                }
            }
            let v = [
                POS_P * (self.pos_sp_ne[0] - pos[0]),
                POS_P * (self.pos_sp_ne[1] - pos[1]),
            ];
            let n = libm::sqrtf(v[0] * v[0] + v[1] * v[1]);
            if n > POS_HOLD_MAX_MPS && n.is_finite() {
                [v[0] * POS_HOLD_MAX_MPS / n, v[1] * POS_HOLD_MAX_MPS / n]
            } else if n.is_finite() {
                v
            } else {
                [0.0; 2]
            }
        };
        let v_sp = if stick && cruise {
            let side = self.compliance.sideways_only_ne(&self.fence_input, stick_v);
            [v_sp[0] + side[0], v_sp[1] + side[1]]
        } else {
            v_sp
        };
        // Geofence: the outward speed is capped so the vehicle stops inside
        // (beyond the boundary it drives it back in). Not in the fence's
        // own forced landing: that lands where it stopped, outside
        // (ADR-0035). A stick during a forced action may not take the
        // vehicle further out, wherever it is.
        let v_sp = if self.fence_forced && stick {
            self.compliance.limit_outward_ne(&self.fence_input, v_sp)
        } else if self.fence_forced && self.mode == FlightMode::SafetyOverride {
            v_sp
        } else {
            self.compliance.limit_velocity_ne(
                &self.fence_input,
                v_sp,
                self.params.position.acc_hor_mps2,
                self.params.position.jerk_max_mps3,
            )
        };
        if shaping {
            // A limit applied to the set point is the shaping's state too,
            // its push into the limit removed (as PX4's collision
            // prevention acts inside its stick shaping).
            self.stick_acc.limit_velocity(v_sp);
            accel_ff = self.stick_acc.acceleration();
        }
        let a = self.vel_ctrl.update(v_sp, vel, dt, self.tilt_sat);
        let a = [a[0] + accel_ff[0], a[1] + accel_ff[1]];
        let (roll, pitch, sat) = tilt_from_accel(a, yaw, GRAVITY_MPS2, tilt_max);
        self.tilt_sat = sat;
        AttitudeSetpoint {
            att: attitude_from_euler(roll, pitch, self.yaw_sp),
            yaw_rate_ff_rps: yaw_rate,
        }
    }

    /// AltHold vertical-speed target (up positive), m/s.
    ///
    /// While the throttle stick is in the dead zone, altitude is held (P loop); outside it,
    /// the stick gives speed and the altitude target follows the current altitude, so the vehicle
    /// is held where the stick was released.
    fn althold_climb_setpoint(&mut self, alt_m: f32) -> f32 {
        let s = self.stick(RC_THROTTLE).unwrap_or(0.0);
        if s.abs() <= ALT_DEADBAND {
            let v = ALT_P * (self.alt_sp - alt_m);
            if v.is_finite() {
                v.clamp(-ALT_HOLD_MAX_MPS, ALT_HOLD_MAX_MPS)
            } else {
                0.0
            }
        } else {
            self.alt_sp = alt_m;
            let k = (s.abs() - ALT_DEADBAND) / (1.0 - ALT_DEADBAND);
            if s > 0.0 {
                k * self.params.altitude.vel_up_mps
            } else {
                -k * self.params.altitude.vel_down_mps
            }
        }
    }

    /// Learns the hover thrust in flight (ADR-0030, PX4's estimator in
    /// `hover`): the vertical acceleration (the accelerometer rotated to
    /// the world, gravity added back) against the vertical share of the
    /// collective the mixer delivered. As PX4: armed and in the air only
    /// (here: not landed and no touchdown suspected); also not under the
    /// bench profile (propellers off) nor in a thrust hop (no land
    /// detector).
    fn learn_hover(&mut self, st: &core_types::State, dt: f32) {
        if self.landed || !self.mode.allows_armed() {
            self.in_air = false;
        } else if st.flags.vertical_valid && st.altitude_m() - self.landed_alt_m > HOVER_IN_AIR_M {
            self.in_air = true;
        }
        if self.config.compliance.bench_profile
            || !self.in_air
            || self.hop.is_some()
            || self.touchdown < 1.0
            || (self.landing_since.is_some() && !self.manual_throttle())
        {
            return;
        }
        let f = self.accel_mps2 - st.accel_bias_mps2;
        let f_ned = st.att.rotate(f);
        let a_up = -(f_ned.z + GRAVITY_MPS2);
        let up_body = st.att.rotate(Vec3::new(0.0, 0.0, -1.0));
        let thrust_up = self.last_collective * (-up_body.z);
        self.hover.update(a_up, thrust_up, dt);
        if self.hover.variance() < hover::VALID_VAR {
            self.hover_learned_s += dt;
        }
    }

    /// Landing and take-off detection.
    ///
    /// **Take-off:** a take-off request (`wants_up`) or a clear climb ends
    /// the landed state. **Landing:** while a descent is wanted
    /// (`wants_down`: low thrust or a negative climb setpoint), a vertical
    /// speed of about zero for `LANDING_CONFIRM` *suggests* the ground is
    /// holding the vehicle. It is not proof: a vehicle whose climb is
    /// turning into a descent is just as still for a moment (measured:
    /// with a model 50 % off, AltHold cut the motors at the top of an
    /// overshoot). So with an automatic throttle the thrust is then ramped
    /// to zero over `TOUCHDOWN_RAMP_S`: in the air the vehicle starts to
    /// sink within a few centimetres, is no longer still, and gets its
    /// thrust back; on the ground it stays still and is landed when the
    /// ramp ends. PX4 (ground contact, maybe landed, landed) and ArduPilot
    /// (motors at the lower limit before land complete) stage it the same
    /// way. With a manual throttle (Stabilize, Manual) landed does not cut
    /// the motors, so the confirm time alone decides; what counts as a
    /// take-off or landing request there is in
    /// [`Self::manual_takeoff_landing`].
    /// The thrust itself is not looked at: on the ground the rate loop may
    /// build up torque and the allocation may raise the thrust to make room.
    fn update_landed(&mut self, t: Timestamp, climb: f32, wants_up: bool, wants_down: bool) {
        // Shortly after an accelerometer clip (HL2) the vertical speed is
        // not acted on: a hard touchdown above the sensor's range leaves a
        // false one in the estimate. A suspicion under way carries on, none
        // starts, and landed stays landed unless a take-off is asked for.
        let clipped = self
            .accel_clip_t
            .is_some_and(|c| t >= c && t.duration_since(c) < ACCEL_CLIP_HOLD);
        // A NaN vertical speed is not "still".
        let still = if clipped {
            self.landing_since.is_some()
        } else {
            !climb.is_nan() && climb.abs() < STILL_CLIMB_MPS
        };
        let dt = self.config.dt_s();
        if self.landed {
            self.touchdown = 1.0;
            self.imu_probe = false;
            let climbing = !clipped && !self.landed_by_imu && climb > 2.0 * STILL_CLIMB_MPS;
            if wants_up || climbing {
                self.landed = false;
                self.landed_by_imu = false;
                self.landing_since = None;
            }
            return;
        }
        // HL3: the IMU's way to the touchdown, independent of the height
        // estimate (ArduPilot's land detector reads no EKF height; PX4 has
        // a ground-contact path and a minimum-thrust time). With an
        // automatic throttle in a descent, a cue (an impact, or a steady
        // 1 g with the rotation quiet) with the estimate under the arming
        // height (where, on flat ground, nothing can be), or any cue after
        // `LOW_THRUST_CUE_S` of low thrust in a landing descent, starts the touchdown ramp as the probe; the floor keeps
        // the specific force where it was, the air does not, and only the
        // accelerometer calls this ramp off.
        let auto = !self.manual_throttle() && self.hop.is_none();
        if auto && wants_down && self.imu_probe {
            if self.imu_ground.air() {
                self.imu_ground.abort(t);
                self.imu_probe = false;
                self.landing_since = None;
            } else if self.touchdown > 0.0 {
                self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
                return;
            } else {
                self.imu_ground.end_probe();
                self.imu_probe = false;
                self.landed = true;
                self.landed_by_imu = true;
                self.att_ctrl.clear_integrator();
                self.landing_since = None;
                self.touchdown = 1.0;
                return;
            }
        } else if self.imu_probe {
            // The descent is no longer wanted (a take-off asked for).
            self.imu_ground.end_probe();
            self.imu_probe = false;
            self.landing_since = None;
        }
        let low_long = self.low_thrust_s >= LOW_THRUST_CUE_S;
        if auto
            && wants_down
            && self.landing_since.is_none()
            && (self.below_arming || low_long)
            && self.imu_ground.cue(t)
        {
            self.imu_ground.start_probe();
            self.imu_probe = true;
            // The confirm is the cue's own settle time: the ramp starts now.
            self.landing_since = Some(Timestamp::from_micros(
                t.as_micros()
                    .saturating_sub(LANDING_CONFIRM.as_micros().unsigned_abs()),
            ));
            self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
            return;
        }
        if !(wants_down && still) {
            self.landing_since = None;
            self.touchdown = (self.touchdown + dt / TOUCHDOWN_RECOVER_S).min(1.0);
            return;
        }
        let since = *self.landing_since.get_or_insert(t);
        if t.duration_since(since) < LANDING_CONFIRM {
            return;
        }
        if !self.manual_throttle() && self.touchdown > 0.0 {
            self.touchdown = (self.touchdown - dt / TOUCHDOWN_RAMP_S).max(0.0);
            return;
        }
        self.landed = true;
        self.landing_since = None;
        self.touchdown = 1.0;
        // Landed again: the integrator wound up in the air is not carried
        // on the ground (it is frozen, not reset, only in the air: DL343).
        self.att_ctrl.clear_integrator();
    }

    /// Take-off and landing requests with a manual throttle, as
    /// `(wants_up, wants_down)` for [`Self::update_landed`].
    ///
    /// The core does not know the vehicle's thrust-to-weight until it has
    /// learned the hover thrust in flight (`THR_HOVER`), so the command is
    /// no sure guide to "below hover": a thrust-to-weight 6.5 quad hovers at
    /// 15 % stick, which a default hover of 0.5 reads as a share of hover, and a
    /// level hover looked like "wants down and still" and latched landed in
    /// the air. So, as PX4 and ArduPilot effectively require:
    /// - **Landing** needs the stick at the bottom (`at_min`) and a
    ///   vertical estimate (without it "still" means nothing, as in
    ///   SafetyOverride).
    /// - **Take-off** needs the stick above the bottom and one of: the
    ///   thrust at 90 % of the (learned) hover, a climb above
    ///   `STILL_CLIMB_MPS`, or a rise of `TAKEOFF_RISE_M` over the height
    ///   the vehicle last idled at. Without a vertical estimate nothing
    ///   can tell the ground from the air; the stick above the bottom is
    ///   then a take-off, because losing the torque in the air is the worse
    ///   mistake (on the ground the rate loop may build up some torque).
    fn manual_takeoff_landing(
        &self,
        st: &core_types::State,
        climb: f32,
        at_min: bool,
        c: f32,
        hover: f32,
    ) -> (bool, bool) {
        let vertical = st.flags.vertical_valid;
        let rise = st.altitude_m() - self.landed_alt_m;
        let up = !at_min
            && (c >= 0.9 * hover || !vertical || climb > STILL_CLIMB_MPS || rise > TAKEOFF_RISE_M);
        (up, at_min && vertical)
    }

    /// Whether rotor wash on the barometer is to be expected (HL1; the
    /// estimator's ground-effect dead zone, `set_ground_effect`): armed and
    /// on the ground (ArduPilot expects take-off from the arm on), in a
    /// thrust hop (its ramp up starts on the floor), in a commanded take-off
    /// (PX4: its take-off ramp), or with a landing descent commanded (PX4: a
    /// descent near the ground; ArduPilot: touchdown expected): Land, the
    /// failsafe's descent, Return's descent, a mission's Land. Read from
    /// the previous step's state, as the ground hint is.
    ///
    /// Since ADR-0036 (H3) also, as ArduPilot: armed and landed in any mode
    /// (a stick take-off is expected from the ground; the estimator holds
    /// the dead zone 10 s after it leaves), and a stick landing in AltHold
    /// or PositionHold: a descent asked for, slow (at most
    /// [`SLOW_DESCENT_MPS`] asked, or at most [`SLOW_DESCENT_MEASURED_MPS`]
    /// measured), within [`NEAR_GROUND_M`] of the height it was armed at.
    /// Deviation: ArduPilot also asks for slow horizontal motion; not here
    /// (the dead zone only holds a barometer that reads below the estimate).
    fn ground_effect_expected(&self) -> bool {
        if !self.mode.allows_armed() {
            return false;
        }
        let stick_landing = self.stick_landing
            && matches!(self.mode, FlightMode::AltHold | FlightMode::PositionHold);
        self.landed
            || self.hop.is_some()
            || self.takeoff_pending
            || self.takeoff_ramp.is_some()
            || self.landing_descent()
            || stick_landing
    }

    /// A landing descent is commanded (HL1): Land, the failsafe's descent,
    /// Return's descent, a mission's Land.
    fn landing_descent(&self) -> bool {
        match self.mode {
            FlightMode::Land => true,
            FlightMode::SafetyOverride => !self.fs_hold,
            FlightMode::ReturnToLaunch => self.rtl_phase == RtlPhase::Descend,
            FlightMode::Mission => matches!(self.current_item(), Some(MissionItem::Land)),
            _ => false,
        }
    }

    /// The tilt limit in force near the ground (ADR-0036): PX4's
    /// [`LAND_TILT_MAX_RAD`] in a landing descent within [`NEAR_GROUND_M`]
    /// of the height it was armed at and through a commanded take-off's
    /// ramp; no limit (infinity) otherwise.
    fn tilt_cap_rad(&self) -> f32 {
        if (self.landing_descent() && self.near_ground) || self.takeoff_ramp.is_some() {
            LAND_TILT_MAX_RAD
        } else {
            f32::INFINITY
        }
    }

    /// A touchdown is suspected (ADR-0036, H1): with an automatic throttle,
    /// not landed, and a descent wanted with the vehicle still for
    /// [`LANDING_CONFIRM`] (the moment [`Self::update_landed`] starts taking
    /// the thrust away; PX4's ground contact, which holds its conditions
    /// 0.35 s). Read from the previous step, as the ground hint is.
    fn touchdown_suspected(&self, t: Timestamp) -> bool {
        !self.landed
            && !self.manual_throttle()
            && self.hop.is_none()
            && self
                .landing_since
                .is_some_and(|s| t >= s && t.duration_since(s) >= LANDING_CONFIRM)
    }

    /// The attitude target while a touchdown is suspected (ADR-0036, H1):
    /// level at the held heading, whatever the position loop or the sticks
    /// ask for, with the horizontal velocity integrators cleared and the
    /// position target moved to where the vehicle is, every step. PX4 at
    /// ground contact: an empty set point and its integrators reset;
    /// ArduPilot: its position target decays to the vehicle and its I term
    /// is held while it may be landed. If the vehicle turns out to be
    /// flying, control resumes from here: no old target to jump back to,
    /// no integrator to unwind.
    fn ground_contact_setpoint(&mut self, st: &core_types::State) -> AttitudeSetpoint {
        self.vel_ctrl.reset();
        self.stick_acc = StickAccelerationXy::new();
        self.tilt_sat = false;
        self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        AttitudeSetpoint {
            att: attitude_from_euler(0.0, 0.0, self.yaw_sp),
            yaw_rate_ff_rps: 0.0,
        }
    }

    /// Disarms if it stays on the ground at low thrust for `after`.
    fn update_idle_disarm(
        &mut self,
        t: Timestamp,
        low_thrust: bool,
        after: Duration,
        events: &mut EventQueue,
    ) {
        if !(self.landed && low_thrust) {
            self.idle_since = None;
            return;
        }
        let since = *self.idle_since.get_or_insert(t);
        if t.duration_since(since) >= after {
            self.idle_since = None;
            self.set_mode(t, FlightMode::Disarmed, events);
        }
    }

    /// Angle between the body's z axis and the vertical, rad.
    fn tilt_rad(&self, t: Timestamp) -> f32 {
        let z = self
            .estimator
            .state(t)
            .att
            .rotate(Vec3::new(0.0, 0.0, 1.0))
            .z
            .clamp(-1.0, 1.0);
        libm::acosf(z)
    }

    /// The pilot's stick is the thrust (Stabilize, Manual).
    fn manual_throttle(&self) -> bool {
        matches!(self.mode, FlightMode::Stabilize | FlightMode::Manual)
    }

    /// `ALLOC_AIR_GROUND` applies: landed with a manual throttle and no
    /// thrust hop. The rate integrator is held at zero, P and D act on the
    /// sticks and airmode stays on (DL-new-airground).
    fn air_on_ground(&self) -> bool {
        self.landed
            && self.manual_throttle()
            && self.hop.is_none()
            && self.params.allocation.air_ground
    }

    fn attitude_ok(&self, t: Timestamp) -> bool {
        self.estimator.state(t).flags.supports_attitude_control()
    }

    fn rc_ok(&self, t: Timestamp) -> bool {
        match (self.rc, self.rc_t) {
            (Some(rc), Some(at)) => {
                !rc.link.failsafe
                    && t.duration_since(at) <= params::seconds(self.params.failsafe.rc_timeout_s)
            }
            _ => false,
        }
    }

    /// An RC stick `[-1, 1]`; `axis` is `RC_ROLL` .. `RC_YAW`, the
    /// receiver channel comes from `RC_MAP_*`. `None` without the channel,
    /// and while the last frame is not fresh (`rc_ok` at the step's time,
    /// `rc_fresh`): a stale frame's stick is not the pilot's hand now.
    /// With `RC_NEED` 1 a stale frame has already started the failsafe;
    /// with 0 a frame seen once before arming must not tilt a commanded
    /// hover.
    fn stick(&self, axis: usize) -> Option<f32> {
        if !self.rc_fresh {
            return None;
        }
        let ch = self.params.rc.map().get(axis).copied().unwrap_or(0) - 1;
        self.rc
            .and_then(|r| r.normalized(usize::try_from(ch).ok()?))
    }

    /// A raw receiver channel, 1-based as in the parameters; `None` for 0,
    /// a missing channel, or a lost link.
    fn rc_channel_us(&self, ch: i32) -> Option<u16> {
        let rc = self.rc?;
        if rc.link.failsafe {
            return None;
        }
        rc.raw(usize::try_from(ch - 1).ok()?)
    }

    /// The kill switch is high (above 1700 us). Off without the channel or
    /// with a lost link.
    fn kill_switch_on(&self) -> bool {
        self.rc_channel_us(self.params.rc.kill_ch)
            .is_some_and(|us| us >= 1700)
    }

    /// The arm and mode switches (ADR-0015), on every fresh RC frame. They
    /// act through `handle_command`, so a switch gets exactly the checks a
    /// ground station command gets.
    fn rc_switches(&mut self, t: Timestamp, events: &mut EventQueue) {
        let cmd = |command| StampedCommand {
            t,
            source: CommandSource::Rc,
            command,
        };
        // Kill switch (PX4's kill switch): high stops the motors at once,
        // wherever the vehicle is; `arm_reject_reason` keeps it from
        // arming, whoever asks.
        if self.kill_switch_on() && self.mode.allows_armed() {
            self.handle_command(t, &cmd(Command::EmergencyStop { confirm: true }), events);
        }
        // Arm switch: high above 1700 us, low below 1300 us, unchanged in
        // between (no chatter at the edge).
        if let Some(us) = self.rc_channel_us(self.params.rc.arm_ch) {
            let high = match us {
                0..1300 => false,
                1700.. => true,
                _ => self.arm_sw.unwrap_or(false),
            };
            // The first reading sets the state without an edge: a switch
            // already high at boot must be cycled. Said once, so the pilot
            // knows why the vehicle does not arm.
            let rising = self.arm_sw == Some(false) && high;
            if self.arm_sw.is_none() && high && self.mode == FlightMode::Disarmed {
                events.push(
                    t,
                    Event::ArmRejected {
                        reason: RejectReason::ArmSwitchHigh,
                    },
                );
            }
            self.arm_sw = Some(high);
            if rising && self.mode == FlightMode::Disarmed {
                self.handle_command(t, &cmd(Command::Arm), events);
                // A refused arm keeps the switch high: cycle it to retry.
            } else if !high && self.mode.allows_armed() {
                // A bumped switch does not cut the motors in flight: low
                // disarms on the ground, or in Stabilize with the throttle
                // at the bottom (the motors are at idle then anyway). With
                // an automatic throttle the stick at the bottom is a normal
                // descent, so only the ground counts.
                let throttle_low = self.manual_throttle()
                    && self
                        .stick(RC_THROTTLE)
                        .is_some_and(|v| 0.5 * (v + 1.0) < THROTTLE_IDLE_MAX);
                if self.landed || throttle_low {
                    self.handle_command(t, &cmd(Command::Disarm), events);
                }
            }
        }
        // Return switch: tracked on every frame, armed or not, and the
        // first reading sets the state without an edge (as the arm switch):
        // arming with it already high does not start Return.
        let rtl = self.rc_channel_us(self.params.rc.rtl_ch).map(|us| {
            let high = match us {
                0..1300 => false,
                1700.. => true,
                _ => self.rtl_sw.unwrap_or(false),
            };
            (high, self.rtl_sw.replace(high))
        });
        // Mode switch: acts on a change of position, and once after arming.
        // In the failsafe only on a change (PX4's takeover by the mode
        // switch, DL268): one that has not moved since does nothing, and a
        // mode the vehicle cannot fly now is refused by its own checks.
        if !self.mode.allows_armed() {
            self.mode_pos = None;
            return;
        }
        // Return switch: a rising edge starts Return; back to low hands the
        // mode back to the mode switch's position. While Return flies, the
        // mode switch waits; a refused Return does not take it away.
        if let Some((high, was)) = rtl {
            if high && was == Some(false) {
                self.handle_command(t, &cmd(Command::ReturnToLaunch), events);
            } else if !high && was == Some(true) {
                self.mode_pos = None;
            }
            if high && self.mode == FlightMode::ReturnToLaunch {
                return;
            }
        }
        let Some(us) = self.rc_channel_us(self.params.rc.mode_ch) else {
            return;
        };
        let pos = mode_switch_position(us);
        if self.mode_pos == Some(pos) {
            return;
        }
        let first = self.mode_pos.is_none();
        self.mode_pos = Some(pos);
        if first && self.mode == FlightMode::SafetyOverride {
            // The position the failsafe found is not a request.
            return;
        }
        if let Some(m) =
            params::mode_from_code(self.params.rc.modes().get(pos).copied().unwrap_or(0))
            && m != self.mode
        {
            self.handle_command(t, &cmd(Command::SetMode(m)), events);
        }
    }

    /// Acts on what a sample did to the accelerometer calibration: a
    /// measured side is reported; the end writes `ACC_OFF_*` and
    /// `ACC_SCALE_*` (in effect at once, stored by the next save).
    fn accel_cal_progress(
        &mut self,
        t: Timestamp,
        p: accel_cal::Progress,
        events: &mut EventQueue,
    ) {
        use accel_cal::Progress;
        match p {
            Progress::None => {}
            Progress::Side { side, done } => events.push(t, Event::AccelCalSide { side, done }),
            Progress::Finished(r) => {
                self.accel_cal = None;
                let ok = r.is_some_and(|r| {
                    params::set_vec3(
                        &mut self.params,
                        params::AccelCalParams::DEFS.iter(),
                        r.offset,
                    ) && params::set_vec3(
                        &mut self.params,
                        params::AccelCalParams::DEFS.iter().skip(3),
                        r.scale,
                    )
                });
                events.push(t, Event::AccelCalibration { ok });
            }
            Progress::TimedOut => {
                self.accel_cal = None;
                events.push(t, Event::AccelCalibration { ok: false });
            }
        }
    }

    /// Acts on what a sample did to the compass calibration: an octant is
    /// reported; a good end writes `MAG_OFF_*` and `MAG_SCALE_*` (in
    /// effect at once, stored by the next save), a refused one changes
    /// nothing.
    fn mag_cal_progress(&mut self, t: Timestamp, p: mag_cal::Progress, events: &mut EventQueue) {
        use mag_cal::Progress;
        let end = |outcome, field_mg| Event::MagCalibration { outcome, field_mg };
        match p {
            Progress::None => {}
            Progress::Octant { done } => events.push(t, Event::MagCalProgress { done }),
            Progress::Finished(r) => {
                self.mag_cal = None;
                events.push(t, Event::MagCalProgress { done: 0xFF });
                let written = r.ok().filter(|f| {
                    params::set_vec3(
                        &mut self.params,
                        params::MagCalParams::DEFS.iter(),
                        f.offset,
                    ) && params::set_vec3(
                        &mut self.params,
                        params::MagCalParams::DEFS.iter().skip(3),
                        f.scale,
                    )
                });
                events.push(
                    t,
                    match (r, written) {
                        (Ok(_), Some(f)) => {
                            #[allow(
                                clippy::cast_possible_truncation,
                                clippy::cast_sign_loss,
                                reason = "0.15..0.85 G"
                            )]
                            let mg = (f.field_g * 1000.0) as u16;
                            end(MagCalOutcome::Done, mg)
                        }
                        (Ok(_), None) => end(MagCalOutcome::OutOfRange, 0),
                        (Err(o), _) => end(o, 0),
                    },
                );
            }
            Progress::TimedOut => {
                self.mag_cal = None;
                events.push(t, end(MagCalOutcome::TimedOut, 0));
            }
        }
    }

    /// Applies this step's parameter changes; a refused change raises
    /// `ParamRejected` and leaves the value as it was.
    fn apply_params(&mut self, t: Timestamp, input: &Inputs<'_>, events: &mut EventQueue) {
        let armed = self.mode.allows_armed();
        for p in input.params.iter().take(MAX_PARAM_UPDATES_PER_STEP) {
            if self.params.set(&p.id, p.value, armed).is_err() {
                events.push(t, Event::ParamRejected { id: p.id });
            }
        }
        for p in input.params.iter().skip(MAX_PARAM_UPDATES_PER_STEP) {
            events.push(t, Event::ParamRejected { id: p.id });
        }
    }

    /// Replaces the stored mission (atomic); not while it is being flown.
    fn upload_mission(&mut self, t: Timestamp, items: &[MissionItem], events: &mut EventQueue) {
        let result = if self.mode == FlightMode::Mission {
            Err(MissionError::Busy)
        } else {
            self.mission.replace(items)
        };
        match result {
            Ok(()) => {
                self.mis_index = 0;
                self.mis_done = false;
                events.push(
                    t,
                    Event::MissionAccepted {
                        count: u16::try_from(items.len()).unwrap_or(u16::MAX),
                    },
                );
            }
            Err(reason) => events.push(t, Event::MissionRejected { reason }),
        }
    }

    /// Stored mission (ground station download, tests).
    #[must_use]
    pub const fn mission(&self) -> &Mission {
        &self.mission
    }

    /// Index of the item being flown.
    #[must_use]
    pub const fn mission_index(&self) -> usize {
        self.mis_index
    }

    fn current_item(&self) -> Option<MissionItem> {
        if self.mis_done {
            None
        } else {
            self.mission.get(self.mis_index)
        }
    }

    /// Enters Mission at item `from` if everything an autonomous flight
    /// needs is there.
    fn start_mission(&mut self, t: Timestamp, from: usize, events: &mut EventQueue) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        let first = self.mission.get(from);
        if !self.attitude_ok(t) {
            reject(events, RejectReason::EstimatorNotReady);
        } else if !self.mode.allows_armed() {
            reject(events, RejectReason::NotArmed);
        } else if self.mode == FlightMode::Mission {
            reject(events, RejectReason::AlreadyInState);
        } else if first.is_none() {
            reject(events, RejectReason::OutOfRange);
        } else if !self.can_return(t) {
            reject(events, RejectReason::MissingSensorForMode);
        } else if self.fence_forced || !self.fence_step.verdict.geofence.allows_autonomous() {
            reject(events, RejectReason::ComplianceDenied);
        } else if self.landed && !matches!(first, Some(MissionItem::Takeoff { .. })) {
            // PX4: a mission started on the ground must begin with a take-off.
            reject(events, RejectReason::OutOfRange);
        } else {
            self.vel_ctrl.reset();
            self.stick_acc = StickAccelerationXy::new();
            self.landing_since = None;
            self.idle_since = None;
            self.set_mode(t, FlightMode::Mission, events);
            self.begin_item(t, from, events);
        }
    }

    /// Sets the targets of item `i`.
    fn begin_item(&mut self, t: Timestamp, i: usize, events: &mut EventQueue) {
        self.mis_index = i;
        self.mis_reached = None;
        self.mis_done = false;
        events.push(
            t,
            Event::MissionItemStarted {
                index: u16::try_from(i).unwrap_or(u16::MAX),
            },
        );
        let st = self.estimator.state(t);
        match self.mission.get(i) {
            Some(MissionItem::Takeoff { alt_m }) => {
                self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                self.alt_sp = self.home_alt_m + alt_m;
            }
            Some(MissionItem::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                ..
            }) => match core_mission::local_target(&st, self.home_alt_m, lat_1e7, lon_1e7, alt_m) {
                Some(p) => {
                    self.pos_sp_ne = [p.x, p.y];
                    self.alt_sp = -p.z;
                }
                None => self.enter_failsafe(t, false, events),
            },
            Some(MissionItem::Land) => {
                self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
            }
            Some(MissionItem::ReturnToLaunch) => self.enter_return(t, events),
            None => {}
        }
        if let Some(c) = self.compliance.ceiling_m() {
            self.alt_sp = self.alt_sp.min(self.home_alt_m + c);
        }
    }

    /// Moves to the next item when the current one is done.
    fn advance_mission(&mut self, t: Timestamp, st: &core_types::State, events: &mut EventQueue) {
        let done = match self.current_item() {
            Some(MissionItem::Takeoff { .. }) => st.altitude_m() >= self.alt_sp - 0.5,
            Some(MissionItem::Waypoint {
                hold_s,
                accept_radius_m,
                ..
            }) => {
                let dn = st.pos_ned_m.x - self.pos_sp_ne[0];
                let de = st.pos_ned_m.y - self.pos_sp_ne[1];
                let there = libm::sqrtf(dn * dn + de * de)
                    < core_mission::accept_radius(accept_radius_m)
                    && (st.altitude_m() - self.alt_sp).abs() < 1.0;
                if there && self.mis_reached.is_none() {
                    self.mis_reached = Some(t);
                }
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "validated hold, at most an hour"
                )]
                let hold = Duration::from_micros((hold_s * 1e6) as i64);
                self.mis_reached
                    .is_some_and(|r| t.duration_since(r) >= hold)
            }
            // Land ends on the ground (disarm); nothing to advance.
            _ => false,
        };
        if !done {
            return;
        }
        let next = self.mis_index + 1;
        if next < self.mission.len() {
            self.begin_item(t, next, events);
        } else {
            self.mis_done = true;
            events.push(t, Event::MissionFinished);
        }
    }

    /// Active parameter values (ground station readback, tests).
    #[must_use]
    pub const fn params(&self) -> &Params {
        &self.params
    }

    /// Refuses this step's parameter changes, one `ParamRejected` for each
    /// of the first `MAX_PARAM_UPDATES_PER_STEP`: called in a step where the
    /// clock went backwards, so a change is not silently swallowed there.
    fn reject_params(t: Timestamp, input: &Inputs<'_>, events: &mut EventQueue) {
        for p in input.params.iter().take(MAX_PARAM_UPDATES_PER_STEP) {
            events.push(t, Event::ParamRejected { id: p.id });
        }
    }

    /// Processes this step's commands. Commands over capacity are reported with a single rejection
    /// event.
    ///
    /// If `clock_fault` is set, only commands that stop the vehicle are processed; the others
    /// are rejected with [`RejectReason::ClockFault`].
    fn handle_commands(
        &mut self,
        t: Timestamp,
        input: &Inputs<'_>,
        clock_fault: bool,
        events: &mut EventQueue,
    ) {
        for c in input.commands.iter().take(MAX_COMMANDS_PER_STEP) {
            if clock_fault && !is_stop_command(c.command) {
                events.push(
                    t,
                    Event::CommandRejected {
                        reason: RejectReason::ClockFault,
                    },
                );
            } else {
                self.handle_command(t, c, events);
            }
        }
        if input.commands.len() > MAX_COMMANDS_PER_STEP {
            events.push(
                t,
                Event::CommandRejected {
                    reason: RejectReason::OutOfRange,
                },
            );
        }
    }

    fn handle_command(&mut self, t: Timestamp, c: &StampedCommand, events: &mut EventQueue) {
        let reject = |events: &mut EventQueue, reason| {
            events.push(t, Event::CommandRejected { reason });
        };
        match c.command {
            Command::CalibrateAccel => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if self.accel_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.accel_cal = Some(accel_cal::AccelCal::new(t));
                }
            }
            Command::CalibrateMag => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if self.mag_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.mag_cal = Some(mag_cal::MagCal::new(t));
                }
            }
            Command::CalibrateGyro => {
                if self.mode != FlightMode::Disarmed {
                    reject(events, RejectReason::NotDisarmed);
                } else if !self.estimator.is_initialized() {
                    // The start-up is measuring the bias itself.
                    reject(events, RejectReason::EstimatorNotReady);
                } else if self.gyro_cal.is_some() {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.gyro_cal = Some(GyroCal::new(t));
                }
            }
            Command::Disarm | Command::SetMode(FlightMode::Disarmed) => {
                if self.mode == FlightMode::Disarmed {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.landed
                    && matches!(
                        c.source,
                        CommandSource::GroundStation | CommandSource::Onboard
                    )
                {
                    // As PX4 and ArduPilot: a ground station disarm in the
                    // air drops the vehicle, so it must be forced
                    // (`EmergencyStop`, MAVLink param2 21196). The RC
                    // switches are the pilot's own cut and stay as they are.
                    reject(events, RejectReason::NotLanded);
                } else {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::SetMode(
                FlightMode::Manual
                | FlightMode::Stabilize
                | FlightMode::AltHold
                | FlightMode::PositionHold
                | FlightMode::Land,
            )
            | Command::Land
                if self.fence_forced && self.mode.allows_armed() =>
            {
                // SHT-İHA: the geofence action cannot be overridden while
                // the vehicle is outside, by any operator mode (Land
                // included), whether the action is Return or the
                // SafetyOverride landing.
                reject(events, RejectReason::ComplianceDenied);
            }
            Command::EmergencyStop { confirm } => {
                if !confirm {
                    reject(events, RejectReason::ConfirmationRequired);
                } else if !matches!(c.source, CommandSource::Rc | CommandSource::GroundStation) {
                    reject(events, RejectReason::UnauthorizedSource);
                } else if self.mode != FlightMode::Disarmed {
                    self.set_mode(t, FlightMode::Disarmed, events);
                }
            }
            Command::Arm => match self.arm_reject_reason(t) {
                Some(reason) => events.push(t, Event::ArmRejected { reason }),
                None => {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.climb_ctrl.reset();
                    self.att_ctrl.reset(st.gyro_rps);
                    self.takeoff_ramp = None;
                    self.last_unallocated = Vec3::ZERO;
                    self.last_collective = 0.0;
                    self.last_collective_sp = 0.0;
                    self.rc_lost = false;
                    self.rc_used = self.rc_needed() || self.rc_ok(t);
                    self.gcs_lost = false;
                    self.landed = true;
                    self.landed_by_imu = false;
                    self.landing_since = None;
                    self.idle_since = None;
                    self.home_ne = st
                        .flags
                        .supports_position_control()
                        .then_some([st.pos_ned_m.x, st.pos_ned_m.y]);
                    self.home_alt_m = st.altitude_m();
                    self.landed_alt_m = st.altitude_m();
                    self.armed_at = Some(t);
                    self.hop = None;
                    self.tilt_since = None;
                    self.bat_handled = false;
                    self.bat_forced = false;
                    // Every flight starts from the stored hover thrust (a
                    // ground station may have reset it since the last one).
                    self.hover = hover::HoverThrust::new(stored_hover(&self.params));
                    self.hover_learned_s = 0.0;
                    self.set_mode(t, FlightMode::Stabilize, events);
                    if self.home_ne.is_none() && self.params.arming.pos_req != 2 {
                        // ADR-0035 amendment: allowed (ARM_POS_REQ 1), and
                        // the pilot is told (2: not told, PX4's
                        // "allow arming, no warning"); the ceiling still works.
                        events.push(t, Event::ArmedWithoutPosition);
                    }
                }
            },
            Command::SetMode(FlightMode::PositionHold) => {
                let flags = self.estimator.state(t).flags;
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::PositionHold {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else if !flags.supports_position_control() {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.alt_sp = st.altitude_m();
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    self.climb_ctrl.reset();
                    self.vel_ctrl.reset();
                    self.stick_acc = StickAccelerationXy::new();
                    self.set_mode(t, FlightMode::PositionHold, events);
                }
            }
            Command::SetMode(FlightMode::AltHold) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::AltHold {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else if !self.estimator.state(t).flags.vertical_valid {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.alt_sp = st.altitude_m();
                    self.climb_ctrl.reset();
                    self.set_mode(t, FlightMode::AltHold, events);
                }
            }
            Command::SetMode(FlightMode::Manual) => {
                if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Manual {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    // The rate loop is not reset: its integrator holds the
                    // trim torque the vehicle needs now, and Manual runs
                    // the same rate loop. Reset to zero, the trim would be
                    // lost (a torque step at the switch).
                    self.set_mode(t, FlightMode::Manual, events);
                }
            }
            Command::SetMode(FlightMode::Stabilize) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Stabilize {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    let st = self.estimator.state(t);
                    self.yaw_sp = st.att.to_euler().z;
                    self.set_mode(t, FlightMode::Stabilize, events);
                }
            }
            Command::ReturnToLaunch | Command::SetMode(FlightMode::ReturnToLaunch) => {
                if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::ReturnToLaunch {
                    reject(events, RejectReason::AlreadyInState);
                } else if self.fence_forced {
                    // The fence's forced landing (action Land, or Return
                    // that was impossible at the breach) is not swapped for
                    // a Return either: the configured action stands while
                    // the vehicle is outside (ADR-0035).
                    reject(events, RejectReason::ComplianceDenied);
                } else if !self.can_return(t) {
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    self.enter_return(t, events);
                }
            }
            Command::MissionStart { from_item } => {
                self.start_mission(t, usize::from(from_item), events);
            }
            Command::SetMode(FlightMode::Mission) => {
                // PX4: switching to Mission resumes at the current item.
                let from = if self.mis_index < self.mission.len() {
                    self.mis_index
                } else {
                    0
                };
                self.start_mission(t, from, events);
            }
            Command::MissionPause => {
                if self.mode != FlightMode::Mission {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.rc_ok(t) {
                    reject(events, RejectReason::RcMissing);
                } else {
                    let st = self.estimator.state(t);
                    self.pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
                    self.alt_sp = st.altitude_m();
                    self.set_mode(t, FlightMode::PositionHold, events);
                }
            }
            Command::Land | Command::SetMode(FlightMode::Land) if self.hop.is_some() => {
                // During a hop Land is its end (`end_hop`: Land itself for
                // a vehicle in the air with a vertical estimate, otherwise
                // the hop's ramp down), then the disarm.
                if self.hop.is_some_and(|h| h.ended().is_some()) {
                    reject(events, RejectReason::AlreadyInState);
                } else {
                    self.end_hop(t, HopEnd::Land, events);
                }
            }
            Command::Land | Command::SetMode(FlightMode::Land) => {
                // "Land here, now" (PX4 Land, ArduPilot LAND) from any
                // armed mode. Armed first, so a disarmed request reads
                // "not armed" whatever the estimate.
                if !self.mode.allows_armed() {
                    reject(events, RejectReason::NotArmed);
                } else if self.mode == FlightMode::Land {
                    reject(events, RejectReason::AlreadyInState);
                } else if !self.attitude_ok(t) {
                    reject(events, RejectReason::EstimatorNotReady);
                } else if !self.estimator.state(t).flags.vertical_valid {
                    // Without a height estimate neither the descent rate
                    // nor the touchdown can be known.
                    reject(events, RejectReason::MissingSensorForMode);
                } else {
                    self.enter_land(t, events);
                }
            }
            Command::Takeoff { alt_m } => self.takeoff(t, alt_m, events),
            Command::ThrustHop {
                ceiling,
                ramp_s,
                hold_s,
            } => self.thrust_hop(t, ceiling, ramp_s, hold_s, events),
            Command::SetMode(_) => {
                let reason = if self.attitude_ok(t) {
                    RejectReason::ModeUnsupportedForVehicle
                } else {
                    RejectReason::EstimatorNotReady
                };
                reject(events, reason);
            }
        }
    }

    /// `Command::Takeoff`: from the ground, armed, in Stabilize or AltHold
    /// with a height estimate, AltHold with its height set point at the
    /// ground reference (`home_alt_m`, frozen at arming: `Outputs::height_m`
    /// reads zero there) plus `alt_m` (`TKO_ALT_MAX` when `alt_m` is NaN),
    /// at most the fence ceiling. AltHold's own climb controller and landing detection fly
    /// it; the attitude is held level (no sticks: centred), no horizontal
    /// position is used. Stays in AltHold until another command.
    fn takeoff(&mut self, t: Timestamp, alt_m: f32, events: &mut EventQueue) {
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
    fn thrust_hop(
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

    /// Why an arm request at `t` would be refused now, by the very check
    /// `Command::Arm` and the arm switch run (`None`: it would be
    /// accepted; armed: `AlreadyInState`). Read-only: nothing changes, no
    /// event is queued. For pre-arm reports (B7a: the `SYS_STATUS` pre-arm
    /// bit and the `prearm:` line); the platform calls it between steps.
    #[must_use]
    pub fn arm_refusal(&self, t: Timestamp) -> Option<RejectReason> {
        self.arm_reject_reason(t)
    }

    /// Whether a sample in which every ESC output answered came within
    /// [`ESC_RPM_ARM_WINDOW_US`] before `t`.
    fn esc_rpm_recent(&self, t: Timestamp) -> bool {
        self.esc_rpm_ok_t
            .is_some_and(|ok| t >= ok && t.as_micros() - ok.as_micros() <= ESC_RPM_ARM_WINDOW_US)
    }

    /// Reason arming was rejected; `None` means arming is allowed.
    fn arm_reject_reason(&self, t: Timestamp) -> Option<RejectReason> {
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
        } else if self.mixer.is_err()
            || !params::motor_outputs_valid(
                &self.params,
                self.config.vehicle.frame(),
                self.config.board_outputs,
                &self.config.board_functions,
            )
        {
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
        } else if !self.fence_step.verdict.allows_arm() {
            Some(RejectReason::ComplianceDenied)
        } else if self.params.arming.pos_req == 0
            && !self.estimator.state(t).flags.supports_position_control()
        {
            // Strict (ADR-0035 amendment; PX4 with a Return fence action,
            // ArduPilot's "Fence requires position"): no horizontal fence
            // and no Return without a position.
            Some(RejectReason::NoPosition)
        } else if self.battery.below_warning(params::battery(&self.params)) {
            // Only with a battery sample: no sensor and USB power never
            // block arming.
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

    fn set_mode(&mut self, t: Timestamp, to: FlightMode, events: &mut EventQueue) {
        let from = self.mode;
        self.mode = to;
        self.takeoff_pending = false;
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
    fn store_hover(&mut self, t: Timestamp, events: &mut EventQueue) {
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

/// The normalised vehicle the mixer works in (ADR-0030): the frame of
/// `v`, every motor's full thrust 1, the lever 1, the yaw moment per
/// thrust 1 with the sign of `v`'s (negative: the rotors turn the other way
/// from the frame table, ADR-0024 / the board file's spin). Nothing of
/// `v`'s size or mass reaches the control path.
fn unit_vehicle(v: &Vehicle) -> MultirotorParams {
    let Vehicle::Multirotor(p) = *v;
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
fn is_operator_mode(m: FlightMode) -> bool {
    matches!(
        m,
        FlightMode::Manual | FlightMode::Stabilize | FlightMode::AltHold | FlightMode::PositionHold
    )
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
mod tests_fence;
#[cfg(test)]
mod tests_gcs;
#[cfg(test)]
mod tests_hop;
#[cfg(test)]
mod tests_touchdown;
