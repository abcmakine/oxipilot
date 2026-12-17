// SPDX-License-Identifier: BSD-3-Clause
//! SITL runner.
//!
//! Physics, the vehicle model, the sensor models and the core run in **lockstep**: at each
//! step the sensors are sampled, `Autopilot::step()` is called, and the resulting motor
//! commands go to the vehicle model and from there to the physics. Real time is not awaited;
//! the simulation advances as fast as the processor allows (accelerated time).
//! This is a direct payoff of ADR-0003's "time is an argument" rule.
//!
//! The conversion between simulation types (`sim-*`) and core types
//! (`core-types`) is done in this crate.
//!
//! For now physics and control run at the same rate (1:1). Physics sub-steps
//! (e.g. 4 kHz physics / 1 kHz control) will be added when needed.
//!
//! If [`Sim::set_log`] is given, the input and output of every step are written in the input-complete log
//! schema (`oxi-log`, ADR-0006); the `replay` tool re-runs this log in the core.
//!
//!
//! The [`scenario`] module runs TOML scenario files (timed fault injection +
//! structured checks) on this simulation.

use core_autopilot::params::Table as _;
use std::io::{self, Write};

use core_autopilot::{Autopilot, Config};
use core_types::{
    BaroSample, Command, CommandSource, ComplianceConfig, FenceItem, GnssFix, GnssFixType,
    ImuSample, Inputs, MagSample, MissionItem, Outputs, ParamId, ParamUpdate, ParamValue, RcInput,
    RemoteIdReport, SensorId, Severity, StampedCommand, Timestamp, Vec3,
};
use sim_physics::{BodyState, Environment, V3};

/// Mission items the SITL's core takes: the largest MCU table's `[plans]
/// mission` (the H7's, `mcu/stm32h743.toml`; ADR-0057 NP1).
pub const SITL_MISSION_ITEMS: usize = 1000;
/// Fence items the SITL keeps (the H7's `[plans] fence`).
pub const SITL_FENCE_ITEMS: usize = 128;
/// Rally points the SITL keeps (the H7's `[plans] rally`).
pub const SITL_RALLY_POINTS: usize = 32;

/// A core with its mission and fence storage lent, as the firmware lends its static
/// (here allocated once per core and never freed: a process runs a few).
#[must_use]
pub fn new_core(cfg: Config) -> Autopilot {
    let mut ap = Autopilot::new(cfg);
    ap.lend_mission_storage(Box::leak(
        vec![MissionItem::Land; SITL_MISSION_ITEMS].into_boxed_slice(),
    ));
    ap.lend_fence_storage(Box::leak(
        vec![core_autopilot::FencePoint::EMPTY; SITL_FENCE_ITEMS].into_boxed_slice(),
    ));
    ap
}
use sim_sensors::{BaroReading, GeoOrigin, GnssReading, ImuReading, MagReading, SensorSuite};
use sim_vehicles::{QuadParams, QuadX};

/// Run configuration.
#[derive(Clone, Copy, Debug)]
pub struct SimConfig {
    /// Duration to simulate, s.
    pub duration_s: f32,
    /// Master seed: the sensor noises and the core RNG are derived from it.
    pub seed: u64,
    /// Initial height, m.
    pub initial_alt_m: f32,
    /// Control and physics rate, Hz.
    pub rate_hz: f32,
    /// Local NED origin.
    pub origin: GeoOrigin,
    /// Environment.
    pub env: Environment,
    /// Vehicle.
    pub quad: QuadParams,
    /// Wind gusts (on top of the mean wind `env.wind_ned_mps`).
    pub gust: GustConfig,
    /// Compliance configuration of the autopilot (geofence, Remote ID).
    pub compliance: ComplianceConfig,
    /// The autopilot's `GYRO_LPF_HZ` at boot; `None`: the default.
    pub gyro_lpf_hz: Option<f32>,
    /// The parameter table the autopilot boots with, as a board loads it
    /// from storage (a restart: the table of an earlier run); `None`: the
    /// defaults. `gyro_lpf_hz` applies on top.
    pub params: Option<core_autopilot::params::Params>,
    /// The battery pack and its voltage monitor (10 Hz samples to the
    /// core); `None` (default): no battery sensor, as on a board without
    /// one.
    pub battery: Option<sim_vehicles::battery::BatteryParams>,
    /// Slope of the floor the vehicle starts on, `[roll, pitch]` rad: the
    /// body starts with this attitude and the plant's ground holds it
    /// there until the thrust lifts it (the ground model has no tipping and
    /// no sliding). Level by default.
    pub floor_tilt_rad: [f32; 2],
    /// Propeller wash on the barometer near the ground; off by default.
    pub baro_wash: BaroWash,
    /// Motor vibration on the accelerometer; off by default.
    pub imu_vibration: ImuVibration,
    /// A plane plant in place of the quad (ADR-0052 FW4); `None`
    /// (default): the quad of `quad`.
    pub plane: Option<sim_vehicles::plane::PlaneParams>,
    /// The body starts held still at its initial height (a hand, a
    /// launcher) until [`Sim::launch`]; off by default.
    pub held: bool,
    /// Speed along the body's nose at the start, m/s (a plane thrown at
    /// once); 0 by default.
    pub initial_speed_mps: f32,
}

/// Motor vibration on the accelerometer (HL3): what a soft-mounted IMU on
/// brushed motors shows and an ideal one does not. Per unit mean motor
/// command (so nothing at rest, where a gyro and accelerometer calibration
/// or the estimator's start see none of it): a steady shift of the
/// specific force, body frame, m/s² (rectification: an asymmetric
/// vibration, a sensor nonlinearity, aliasing into the sampled band all
/// leave a mean that is not there at rest), and white noise of that 1σ,
/// m/s². Zero (default): off.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct ImuVibration {
    /// Specific-force shift per unit mean motor command, body FRD, m/s².
    pub bias_mps2_per_cmd: V3,
    /// Noise 1σ per unit mean motor command, m/s².
    pub noise_mps2_per_cmd: f32,
}

/// Propeller wash on the barometer near the ground (HL1): a static
/// pressure rise of `pa_per_cmd` × the mean motor command, full on the
/// floor and fading linearly to nothing at `height_m` above it. The
/// barometer then reads low, more so with more thrust. Fitted to one bench
/// observation only (Crazyflie 2.1+, 2026-11-19, weighted down on a desk,
/// ADR-0024 6.7): +2.5 Pa at idle (8 %), +10..14 Pa at 25..29 %, which a
/// line through zero at 44 Pa per unit command meets within about 1 Pa.
/// The height fade is not measured: 0.5 m is where PX4 and ArduPilot
/// expect ground effect on the barometer (`EKF2_GND_MAX_HGT`,
/// `GNDEFF_ALT`). Zero `pa_per_cmd` (default): off.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct BaroWash {
    /// Pressure rise on the floor per unit mean motor command, Pa.
    pub pa_per_cmd: f32,
    /// Height above the floor where the rise has faded to zero, m.
    pub height_m: f32,
    /// The wash follows the mean motor command with this time constant, s
    /// (HL3: the air in and around the board takes time to build up and
    /// to clear; 0: at once, HL1's model).
    pub tau_s: f32,
}

impl BaroWash {
    /// The pressure rise for a mean motor command `cmd` at `height_m`
    /// above the floor, Pa.
    #[must_use]
    pub fn rise_pa(&self, cmd: f32, height_m: f32) -> f32 {
        if self.pa_per_cmd <= 0.0 || self.height_m <= 0.0 || !cmd.is_finite() {
            return 0.0;
        }
        let fade = (1.0 - height_m.max(0.0) / self.height_m).max(0.0);
        self.pa_per_cmd * cmd.max(0.0) * fade
    }
}

/// Gust model: a first-order Gauss-Markov process per axis.
///
/// `x_{k+1} = a·x_k + σ·√(1−a²)·n_k`, `a = e^{−dt/τ}`: stationary standard
/// deviation `σ`, correlation time `τ`. The vertical axis uses half the horizontal σ.
/// It is seeded (derived from the run seed), hence deterministic.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct GustConfig {
    /// Horizontal gust standard deviation, m/s (0: no gusts).
    pub sigma_mps: f32,
    /// Correlation time, s.
    pub tau_s: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            duration_s: 10.0,
            seed: 1,
            initial_alt_m: 0.0,
            rate_hz: 1000.0,
            origin: GeoOrigin::default(),
            env: Environment::default(),
            quad: QuadParams::quad_x_2kg(),
            gust: GustConfig::default(),
            compliance: ComplianceConfig::sitl(),
            gyro_lpf_hz: None,
            params: None,
            battery: None,
            floor_tilt_rad: [0.0; 2],
            baro_wash: BaroWash::default(),
            imu_vibration: ImuVibration::default(),
            plane: None,
            held: false,
            initial_speed_mps: 0.0,
        }
    }
}

/// Record of one step.
#[derive(Clone, Copy, Debug)]
pub struct StepRecord {
    /// Step time, µs.
    pub t_us: u64,
    /// True state after the step.
    pub truth: BodyState,
    /// The IMU sample given to the core in this step.
    pub imu: Option<ImuSample>,
    /// The core's output.
    pub outputs: Outputs,
    /// Impact speed if the vehicle touched the ground in this step, m/s.
    pub impact_speed_mps: Option<f32>,
    /// Whether a sample was given to the core in this step: `[imu, baro, gnss, mag]`.
    pub sampled: [bool; 4],
    /// The core's attitude target in this step, `None` when its attitude
    /// loop did not run (HL2: the commanded tilt at a touchdown).
    pub att_sp: Option<core_types::Quat>,
    /// What the motors applied in this step (body frame, N and N·m).
    pub wrench: sim_physics::Wrench,
    /// The plane's air data after the step; `None` for the quad.
    pub air: Option<sim_vehicles::plane::AirData>,
}

/// Run summary.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Summary {
    /// Number of steps.
    pub steps: u64,
    /// Simulated time, s.
    pub sim_time_s: f32,
    /// First ground contact: `(time s, impact speed m/s)`.
    pub touchdown: Option<(f32, f32)>,
    /// Highest altitude reached, m.
    pub max_alt_m: f32,
    /// Event counts by severity: `[info, warning, critical]`.
    pub events: [u32; 3],
    /// Number of events dropped due to capacity overflow.
    pub dropped_events: u32,
    /// Sample counts given to the core: `[imu, baro, gnss, mag]`.
    pub samples: [u64; 4],
    /// Largest motor command seen.
    pub max_motor_cmd: f32,
}

/// Lockstep simulation.
pub struct Sim {
    cfg: SimConfig,
    body: BodyState,
    quad: QuadX,
    /// The plane plant, which flies in place of `quad` when present.
    plane: Option<sim_vehicles::plane::Plane>,
    /// The body is held still until [`Sim::launch`].
    held: bool,
    /// A throw in progress: the hand's acceleration (NED, m/s²) and the
    /// time it still pushes, s.
    throw: Option<(V3, f32)>,
    sensors: SensorSuite,
    ap: Autopilot,
    period_us: u64,
    k: u64,
    sample_counts: [u64; 4],
    imu_corrupt: bool,
    log: Option<LogSink>,
    motor_override: Option<[f32; 8]>,
    rc_sticks: Option<[u16; 4]>,
    remote_id: Option<RemoteIdReport>,
    gust: V3,
    gust_rng: sim_sensors::SimRng,
    /// The vibration noise's own stream (HL3).
    vib_rng: sim_sensors::SimRng,
    /// The mean motor command the barometer's wash follows (its lag).
    wash_cmd: f32,
    rc_next_us: u64,
    pending: Vec<StampedCommand>,
    pending_params: Vec<ParamUpdate>,
    pending_mission: Option<Vec<MissionItem>>,
    /// A fence plan for the next step (ADR-0057 NP6).
    pending_fence: Option<Vec<FenceItem>>,
    watchdog: watchdog::VirtualWatchdog,
    /// Fault injection: the core is not stepped before this time (a hang).
    hung_until_us: Option<u64>,
    /// Fault injection: the next step's time is stamped this far ahead of
    /// the simulation's (a clock that jumps forward once, [`Sim::jump_clock`]).
    clock_jump_us: u64,
    /// Last core output; held on the actuators while the core hangs.
    last_outputs: Outputs,
    watchdog_resets: u32,
    battery: Option<sim_vehicles::battery::Battery>,
    /// Fault injection: the battery monitor sends no samples.
    battery_silent: bool,
    /// A simulated ground station sends its heartbeat at 1 Hz
    /// ([`Sim::set_gcs_link`]); off by default.
    gcs_link: bool,
    gcs_next_us: u64,
    /// A heartbeat for the next step (the MAVLink bridge got one).
    gcs_heartbeat: bool,
    /// A network's result for the next step (a companion over the MAVLink
    /// bridge, ADR-0054 NNc).
    nn_result: Option<core_types::nn::NnResult>,
}

/// Ground-station heartbeat period of the simulated link (1 Hz, the
/// MAVLink convention).
const GCS_HEARTBEAT_PERIOD_US: u64 = 1_000_000;

/// Battery monitor sample period (10 Hz, a typical ADC task rate).
const BATTERY_PERIOD_US: u64 = 100_000;

/// How long a hand throw ([`Sim::launch`]) pushes, s.
pub const THROW_S: f32 = 0.2;

/// RC frame period (50 Hz, the lower bound of SBUS/CRSF).
const RC_PERIOD_US: u64 = 20_000;

/// Log sink. After the first write error it stops writing and keeps the error
/// for [`Sim::finish_log`]: the simulation does not stop because of the log, but the error
/// is not lost silently.
struct LogSink {
    w: Box<dyn Write>,
    err: Option<io::Error>,
    /// Steps go into blocks (ADR-0013); a block ends before each `OUTPUTS`.
    block: Box<oxi_log::BlockWriter<{ oxi_log::RECOMMENDED_BUF }>>,
    /// `OUTPUTS` every this many steps (1: every step).
    out_every: u64,
    k: u64,
}

impl LogSink {
    fn raw(&mut self, bytes: &[u8]) {
        if self.err.is_none()
            && let Err(e) = self.w.write_all(bytes)
        {
            self.err = Some(e);
        }
    }

    fn flush_block(&mut self) {
        let frame = self.block.finish().to_vec();
        self.raw(&frame);
    }

    /// One step; outputs when due.
    fn step(&mut self, t: Timestamp, inputs: &Inputs<'_>, o: &Outputs) {
        if self.block.push(t, inputs).is_err() {
            self.flush_block();
            if inputs.fence.is_some() {
                // A block has no room for a fence plan: its own `STEP`.
                self.write(|b| oxi_log::write_step(t, inputs, b));
            } else if self.block.push(t, inputs).is_err() {
                self.err = Some(io::Error::other("log: one step does not fit a block"));
            }
        }
        self.k += 1;
        if self.k.is_multiple_of(self.out_every.max(1)) {
            self.flush_block();
            self.write(|b| oxi_log::write_outputs(o, b));
        }
    }

    fn write(&mut self, enc: impl FnOnce(&mut [u8]) -> Result<usize, oxi_log::EncodeError>) {
        if self.err.is_some() {
            return;
        }
        let mut buf = [0u8; oxi_log::RECOMMENDED_BUF];
        let r = enc(&mut buf)
            .map_err(|e| io::Error::other(format!("log encoding: {e:?}")))
            .and_then(|n| self.w.write_all(&buf[..n]));
        if let Err(e) = r {
            self.err = Some(e);
        }
    }
}

impl Sim {
    /// Constructs.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "the period is positive"
    )]
    pub fn new(cfg: SimConfig) -> Self {
        // The core knows the frame (as FRAME_TYPE tells the firmware) and
        // the rotors' spin (as the board file tells it, ADR-0024), nothing
        // of the simulated vehicle's size, mass or motors (ADR-0030): the
        // board builds the same vehicle (`params::vehicle`).
        let frame = core_vehicle::Frame::from_code(i32::from(cfg.quad.frame))
            .unwrap_or(core_vehicle::Frame::QuadX);
        let mut model = core_autopilot::params::vehicle(
            &core_autopilot::params::Params::DEFAULT,
            cfg.quad.spin_reversed,
        );
        model.frame = frame;
        let vehicle = cfg
            .plane
            .as_ref()
            .and_then(plane::core_vehicle)
            .unwrap_or(core_vehicle::Vehicle::Multirotor(model));
        let mut ap_cfg = Config {
            loop_rate_hz: cfg.rate_hz,
            rng_seed: cfg.seed,
            compliance: cfg.compliance,
            vehicle,
            ..Config::sitl()
        };
        if let Some(p) = cfg.params {
            ap_cfg.params = p;
        } else {
            // Without a table of its own the core boots as on an airframe
            // file (PX4's SITL airframes set `MPC_THR_HOVER` the same way):
            // the plant's hover command as `THR_HOVER` and its drag over mass
            // as `EKF_DRAG` (ADR-0030). Tests that give a table measure what
            // that table does.
            let h = QuadX::new(cfg.quad).hover_command(&cfg.env);
            let drag = cfg.quad.drag_ns_per_m / cfg.quad.mass_kg;
            for (name, v) in [
                ("THR_HOVER", h.clamp(0.1, 0.8)),
                ("EKF_DRAG", drag.clamp(0.0, 1.0)),
            ] {
                let _ = ap_cfg.params.set(
                    &core_types::ParamId::from_name(name),
                    core_types::ParamValue::F32(v),
                    false,
                );
            }
        }
        if let Some(p) = &cfg.plane {
            plane::set_class_params(&mut ap_cfg.params, p);
        }
        if let Some(hz) = cfg.gyro_lpf_hz {
            let _ = ap_cfg.params.set(
                &core_types::ParamId::from_name("GYRO_LPF_HZ"),
                core_types::ParamValue::F32(hz),
                false,
            );
        }
        let att = sim_physics::Quat::from_euler(cfg.floor_tilt_rad[0], cfg.floor_tilt_rad[1], 0.0);
        Self {
            body: BodyState {
                att,
                vel_ned_mps: if cfg.initial_speed_mps == 0.0 {
                    V3::ZERO
                } else {
                    att.rotate(V3::new(cfg.initial_speed_mps, 0.0, 0.0))
                },
                ..BodyState::at_altitude(cfg.initial_alt_m)
            },
            quad: QuadX::new(cfg.quad),
            plane: cfg.plane.map(sim_vehicles::plane::Plane::new),
            held: cfg.held,
            throw: None,
            sensors: SensorSuite::new(cfg.seed, cfg.origin),
            ap: new_core(ap_cfg),
            period_us: (1e6 / cfg.rate_hz) as u64,
            k: 0,
            sample_counts: [0; 4],
            imu_corrupt: false,
            log: None,
            motor_override: None,
            rc_sticks: None,
            remote_id: None,
            gust: V3::ZERO,
            gust_rng: sim_sensors::SimRng::new(cfg.seed ^ 0x6057_0000_0000_0001),
            vib_rng: sim_sensors::SimRng::new(cfg.seed ^ 0x7718_0000_0000_0002),
            wash_cmd: 0.0,
            rc_next_us: 0,
            pending: Vec::new(),
            pending_params: Vec::new(),
            pending_mission: None,
            pending_fence: None,
            watchdog: watchdog::VirtualWatchdog::new(watchdog::WATCHDOG_TIMEOUT_US, 0),
            hung_until_us: None,
            clock_jump_us: 0,
            last_outputs: Outputs::default(),
            watchdog_resets: 0,
            battery: cfg.battery.map(sim_vehicles::battery::Battery::new),
            battery_silent: false,
            gcs_link: false,
            gcs_next_us: 0,
            gcs_heartbeat: false,
            nn_result: None,
            cfg,
        }
    }

    /// Writes the following steps to `w` as an input-complete log. The header
    /// is written immediately.
    ///
    /// # Errors
    ///
    /// If the header cannot be written.
    pub fn set_log(&mut self, w: Box<dyn Write>) -> io::Result<()> {
        let c = self.ap.config();
        let params = core_autopilot::params::for_replay_log(&c.params);
        let h = oxi_log::LogHeader {
            loop_rate_hz: c.loop_rate_hz,
            rng_seed: c.rng_seed,
            vehicle: c.vehicle,
            compliance: c.compliance,
            params,
            reset_cause: c.reset_cause,
            board_outputs: c.board_outputs,
            board_functions: c.board_functions,
            platform_fault: c.platform_fault,
        };
        let mut sink = LogSink {
            w,
            err: None,
            block: Box::default(),
            out_every: 1,
            k: 0,
        };
        sink.write(|b| oxi_log::write_header(&h, b));
        for k in 0..h.param_frames() {
            sink.write(|b| oxi_log::write_params(&h.params, k, b));
        }
        if let Some(e) = sink.err.take() {
            return Err(e);
        }
        self.log = Some(sink);
        Ok(())
    }

    /// Writes `OUTPUTS` only every `n`-th step (ADR-0013 thinning; 1, the
    /// default, keeps every step's outputs for an exact comparison).
    pub fn set_log_outputs_every(&mut self, n: u64) {
        if let Some(l) = &mut self.log {
            l.out_every = n.max(1);
        }
    }

    /// Flushes and closes the log; returns the first write error that
    /// occurred during the run.
    ///
    /// # Errors
    ///
    /// A write error that occurred during the run or while flushing.
    pub fn finish_log(&mut self) -> io::Result<()> {
        match self.log.take() {
            None => Ok(()),
            Some(mut s) => {
                // The last block has no OUTPUTS after it; write it now.
                s.flush_block();
                match s.err {
                    Some(e) => Err(e),
                    None => s.w.flush(),
                }
            }
        }
    }

    /// True state.
    #[must_use]
    pub const fn truth(&self) -> &BodyState {
        &self.body
    }

    /// The core (read-only, for diagnostics and tests).
    #[must_use]
    pub const fn autopilot(&self) -> &Autopilot {
        &self.ap
    }

    /// Samples given to the core so far: `[imu, baro, gnss, mag]` (0: that
    /// sensor is not simulated, or has not sampled yet).
    #[must_use]
    pub const fn sample_counts(&self) -> [u64; 4] {
        self.sample_counts
    }

    /// Whether the RC transmitter is on (frames arrive).
    #[must_use]
    pub const fn rc_on(&self) -> bool {
        self.rc_sticks.is_some()
    }

    /// The flight log: `None` without one, `Some(false)` after a write
    /// error.
    #[must_use]
    pub fn logging(&self) -> Option<bool> {
        self.log.as_ref().map(|l| l.err.is_none())
    }

    /// Vehicle model.
    #[must_use]
    pub const fn vehicle(&self) -> &QuadX {
        &self.quad
    }

    /// Vehicle model (e.g. to start the motors at hover speed in a test).
    pub fn vehicle_mut(&mut self) -> &mut QuadX {
        &mut self.quad
    }

    /// The plane plant, when it flies in place of the quad.
    #[must_use]
    pub const fn plane(&self) -> Option<&sim_vehicles::plane::Plane> {
        self.plane.as_ref()
    }

    /// Throws the held body: the hand pushes it along its nose, level and
    /// without turning, to `speed_mps` over [`THROW_S`], then lets it go
    /// (the accelerometer sees the push, as a real throw's). A body already
    /// free is not touched.
    pub fn launch(&mut self, speed_mps: f32) {
        if self.held && speed_mps.is_finite() && speed_mps >= 0.0 {
            self.held = false;
            let nose = self.body.att.rotate(V3::new(1.0, 0.0, 0.0));
            self.throw = Some((nose * (speed_mps / THROW_S), THROW_S));
            self.body.on_ground = false;
        }
    }

    /// Motors of the plant that flies.
    fn motor_count(&self) -> usize {
        self.plane.as_ref().map_or_else(
            || sim_vehicles::frames::geometry(self.quad.params.frame).len(),
            sim_vehicles::plane::Plane::motor_count,
        )
    }

    /// Pins the motor commands independently of the core (`None`:
    /// the core's command applies).
    ///
    /// When there is no controller (Phase 0), this is the way to verify the estimator in flight:
    /// the "fixed motors at the hover command" scenario. The core's input and output
    /// do not change and the log and replay are unaffected; only the command going to the vehicle
    /// model changes.
    pub fn set_motor_override(&mut self, cmd: Option<[f32; 8]>) {
        self.motor_override = cmd;
    }

    /// Sets the RC transmitter: in AETR order (roll, pitch, throttle, yaw) µs
    /// values, 1000..2000. `None` means the transmitter is off (no frames arrive;
    /// RC-loss scenarios). Frames go to the core at 50 Hz.
    pub fn set_rc(&mut self, sticks: Option<[u16; 4]>) {
        self.rc_sticks = sticks;
    }

    /// A simulated ground station: `true` sends its HEARTBEAT to the core
    /// at 1 Hz from the next step (the first at once), `false` stops it
    /// (the link is gone). Off by default: the core sees no ground station.
    pub fn set_gcs_link(&mut self, on: bool) {
        if on && !self.gcs_link {
            self.gcs_next_us = self.k * self.period_us;
        }
        self.gcs_link = on;
    }

    /// A ground-station heartbeat reaches the core at the next step (the
    /// MAVLink bridge received one).
    pub fn gcs_heartbeat(&mut self) {
        self.gcs_heartbeat = true;
    }

    /// A network's result reaches the core at the next step
    /// (`Inputs::nn_result`; the MAVLink bridge received one).
    pub fn set_nn_result(&mut self, r: core_types::nn::NnResult) {
        self.nn_result = Some(r);
    }

    /// Simulated Remote ID transmitter: the report given to the core every
    /// step; `None` = no transmitter (silence).
    pub fn set_remote_id(&mut self, report: Option<RemoteIdReport>) {
        self.remote_id = report;
    }

    /// Time of the next step, µs.
    #[must_use]
    pub const fn step_index_us(&self) -> u64 {
        self.k * self.period_us
    }

    /// Sends a ground-station command to the core at the next step.
    pub fn send_command(&mut self, command: Command) {
        self.pending.push(StampedCommand {
            t: Timestamp::from_micros(self.k * self.period_us),
            source: CommandSource::GroundStation,
            command,
        });
    }

    /// Uploads a mission at the next step (ground station MISSION_*).
    pub fn upload_mission(&mut self, items: Vec<MissionItem>) {
        self.pending_mission = Some(items);
    }

    /// Hands the core a fence plan at the next step (the plan in force
    /// changed: an upload, a clear, the file loaded at start; ADR-0057
    /// NP6).
    pub fn upload_fence(&mut self, items: Vec<FenceItem>) {
        self.pending_fence = Some(items);
    }

    /// Queues a parameter change for the next step (ground station
    /// `PARAM_SET`).
    pub fn set_param(&mut self, id: ParamId, value: ParamValue) {
        self.pending_params.push(ParamUpdate {
            t: Timestamp::from_micros(self.k * self.period_us),
            id,
            value,
        });
    }

    /// The simulated pack (`SimConfig::battery`), to change its charge.
    pub fn battery_mut(&mut self) -> Option<&mut sim_vehicles::battery::Battery> {
        self.battery.as_mut()
    }

    /// Fault injection: the battery monitor stops (`true`) or resumes
    /// sending samples.
    pub fn set_battery_silent(&mut self, silent: bool) {
        self.battery_silent = silent;
    }

    /// Sensor suite (can be modified for fault injection).
    pub fn sensors_mut(&mut self) -> &mut SensorSuite {
        &mut self.sensors
    }

    /// While `true`, IMU samples are given to the core corrupted (NaN): fault injection
    /// that exercises the core's plausibility check. The sensor model's noise
    /// sequence does not change; the corruption is applied on the path to the core.
    pub fn set_imu_corrupt(&mut self, on: bool) {
        self.imu_corrupt = on;
    }

    /// Fault injection: the core stops running for `for_us` from the next
    /// step (a hung loop). Actuators hold the last output, as a stuck MCU's
    /// timers would. Longer than the watchdog timeout, the virtual watchdog
    /// restarts the autopilot.
    pub fn hang_core(&mut self, for_us: u64) {
        self.hung_until_us = Some(self.k * self.period_us + for_us);
    }

    /// Fault injection: the next step reaches the core stamped `by_us` after
    /// the simulation's time (its samples keep their own stamps), and the
    /// steps after it at the simulation's time again: a clock that jumped
    /// forward once and came back, so the core sees a run of steps before
    /// the last one it accepted (`Event::TimeRegression`).
    pub fn jump_clock(&mut self, by_us: u64) {
        self.clock_jump_us = by_us;
    }

    /// How many times the virtual watchdog restarted the autopilot.
    #[must_use]
    pub const fn watchdog_resets(&self) -> u32 {
        self.watchdog_resets
    }

    /// Restart after a watchdog expiry: a fresh core told why it started,
    /// motors stopped. The input log ends here (a new boot is a new log).
    fn watchdog_restart(&mut self, t_us: u64) {
        let cfg = Config {
            reset_cause: core_types::ResetCause::Watchdog,
            ..*self.ap.config()
        };
        self.ap = new_core(cfg);
        self.hung_until_us = None;
        self.last_outputs = Outputs::default();
        self.watchdog.feed(t_us);
        self.watchdog_resets += 1;
        self.log = None;
    }

    /// One lockstep step.
    #[allow(clippy::cast_precision_loss, reason = "the period is small")]
    pub fn step(&mut self) -> StepRecord {
        let t_us = self.k * self.period_us;
        let dt = self.period_us as f32 * 1e-6;
        let mut env = self.cfg.env;
        let g = self.cfg.gust;
        if g.sigma_mps > 0.0 && g.tau_s > 0.0 {
            let a = (-dt / g.tau_s).exp();
            let b = g.sigma_mps * (1.0 - a * a).sqrt();
            let n = V3::new(
                self.gust_rng.gaussian(),
                self.gust_rng.gaussian(),
                0.5 * self.gust_rng.gaussian(),
            );
            self.gust = self.gust * a + n * b;
            env.wind_ned_mps += self.gust;
        }

        let mut r = self.sensors.sample(t_us, &self.body, &env);
        // The motors as last commanded: the wash (with its lag) and the
        // vibration (both off by default).
        let n = self.motor_count();
        let m = &self.last_outputs.actuators.motors[..n];
        #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
        let cmd = if n > 0 {
            m.iter().sum::<f32>() / n as f32
        } else {
            0.0
        };
        let tau = self.cfg.baro_wash.tau_s;
        self.wash_cmd = if tau > 0.0 {
            self.wash_cmd + (cmd - self.wash_cmd) * dt / (tau + dt)
        } else {
            cmd
        };
        if let Some(b) = r.baro.as_mut() {
            b.pressure_pa += self
                .cfg
                .baro_wash
                .rise_pa(self.wash_cmd, self.body.altitude_m());
        }
        let vib = self.cfg.imu_vibration;
        if let Some(i) = r.imu.as_mut()
            && (vib.noise_mps2_per_cmd > 0.0 || vib.bias_mps2_per_cmd.norm() > 0.0)
        {
            let s = vib.noise_mps2_per_cmd * cmd;
            let noise = V3::new(
                self.vib_rng.gaussian(),
                self.vib_rng.gaussian(),
                self.vib_rng.gaussian(),
            ) * s;
            i.accel_mps2 += vib.bias_mps2_per_cmd * cmd + noise;
        }
        let sampled = [
            r.imu.is_some(),
            r.baro.is_some(),
            r.gnss.is_some(),
            r.mag.is_some(),
        ];
        for (n, got) in self.sample_counts.iter_mut().zip(sampled) {
            *n += u64::from(got);
        }
        let corrupt = self.imu_corrupt;
        let imu = r.imu.map(to_imu).map(|mut s| {
            if corrupt {
                s.gyro_rps = Vec3::new(f32::NAN, f32::NAN, f32::NAN);
            }
            s
        });
        let (imu_a, baro_a, gnss_a, mag_a) = (
            imu.map(|s| [s]),
            r.baro.map(|s| [to_baro(s)]),
            r.gnss.map(|s| [to_gnss(s)]),
            r.mag.map(|s| [to_mag(s)]),
        );
        let rc = match self.rc_sticks {
            Some(sticks) if t_us >= self.rc_next_us => {
                self.rc_next_us = t_us + RC_PERIOD_US;
                let mut r = RcInput {
                    t: Timestamp::from_micros(t_us),
                    channel_count: 4,
                    ..RcInput::default()
                };
                r.channels[..4].copy_from_slice(&sticks);
                Some(r)
            }
            _ => None,
        };
        let battery_a = self
            .battery
            .filter(|_| !self.battery_silent && t_us.is_multiple_of(BATTERY_PERIOD_US))
            .map(|b| {
                [core_types::BatterySample {
                    t: Timestamp::from_micros(t_us),
                    id: SensorId(0),
                    voltage_v: b.voltage_v(),
                    current_a: Some(b.current_a()),
                }]
            });
        let mut gcs_heartbeat = core::mem::take(&mut self.gcs_heartbeat);
        if self.gcs_link && t_us >= self.gcs_next_us {
            self.gcs_next_us = t_us + GCS_HEARTBEAT_PERIOD_US;
            gcs_heartbeat = true;
        }
        let commands = core::mem::take(&mut self.pending);
        let params = core::mem::take(&mut self.pending_params);
        let mission = self.pending_mission.take();
        let fence = self.pending_fence.take();
        let inputs = Inputs {
            imu: imu_a.as_ref().map_or(&[], |a| a),
            baro: baro_a.as_ref().map_or(&[], |a| a),
            gnss: gnss_a.as_ref().map_or(&[], |a| a),
            mag: mag_a.as_ref().map_or(&[], |a| a),
            battery: battery_a.as_ref().map_or(&[], |a| a),
            rc,
            commands: &commands,
            params: &params,
            remote_id: self.remote_id,
            mission: mission.as_deref(),
            fence: fence.as_deref(),
            gcs_heartbeat,
            nn_result: self.nn_result.take(),
            ..Inputs::empty()
        };

        let t = Timestamp::from_micros(t_us + core::mem::take(&mut self.clock_jump_us));
        let hung = self.hung_until_us.is_some_and(|until| t_us < until);
        if !hung {
            self.hung_until_us = None;
        }
        if hung && self.watchdog.expired(t_us) {
            self.watchdog_restart(t_us);
        }
        let outputs = if self.hung_until_us.is_some() {
            self.last_outputs
        } else {
            let o = self.ap.step(t, &inputs);
            self.watchdog.feed(t_us);
            if let Some(log) = &mut self.log {
                log.step(t, &inputs, &o);
            }
            self.last_outputs = o;
            o
        };

        let m = &outputs.actuators.motors;
        let n = self.motor_count();
        let mut cmd = [0.0f32; 8];
        cmd[..n].copy_from_slice(&m[..n]);
        let cmd = self.motor_override.unwrap_or(cmd);
        let (wrench, body_params) = if let Some(p) = self.plane.as_mut() {
            let w = p.update(&cmd[..n], &outputs.actuators.servos, &self.body, &env, dt);
            if let Some(b) = self.battery.as_mut() {
                b.update(&p.motor_speeds()[..n], dt);
            }
            (w, p.body_params())
        } else {
            let w = self.quad.update(&cmd[..n], &self.body, &env, dt);
            if let Some(b) = self.battery.as_mut() {
                b.update(&self.quad.motor_speeds()[..n], dt);
            }
            (w, self.quad.body_params())
        };
        let info = if self.held {
            // In the hand: still, the accelerometer reads gravity only.
            self.body.vel_ned_mps = V3::ZERO;
            self.body.omega_body_rps = V3::ZERO;
            self.body.accel_ned_mps2 = V3::ZERO;
            sim_physics::StepInfo::default()
        } else if let Some((a, left)) = self.throw {
            // The hand's push: it carries the weight and sets the attitude.
            self.body.accel_ned_mps2 = a;
            self.body.vel_ned_mps += a * dt;
            self.body.pos_ned_m += self.body.vel_ned_mps * dt;
            self.body.omega_body_rps = V3::ZERO;
            self.throw = (left - dt > dt * 0.5).then_some((a, left - dt));
            sim_physics::StepInfo::default()
        } else {
            sim_physics::step(&mut self.body, &body_params, &env, &wrench, dt)
        };

        self.k += 1;
        StepRecord {
            t_us,
            truth: self.body,
            imu,
            outputs,
            impact_speed_mps: info.touched_down.then_some(info.impact_speed_mps),
            sampled,
            att_sp: if hung {
                None
            } else {
                self.ap.attitude_setpoint()
            },
            wrench,
            air: self
                .plane
                .as_ref()
                .map(|_| sim_vehicles::plane::air_data(&self.body, &env)),
        }
    }

    /// Runs for the configured duration.
    pub fn run(&mut self) -> Summary {
        self.run_with(|_| {})
    }

    /// Runs and passes each step's record to `on_step`.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "the step count is small"
    )]
    pub fn run_with(&mut self, mut on_step: impl FnMut(&StepRecord)) -> Summary {
        let steps = (self.cfg.duration_s * self.cfg.rate_hz) as u64;
        let mut sum = Summary::start(self);
        for _ in 0..steps {
            let rec = self.step();
            sum.record(&rec);
            on_step(&rec);
        }
        sum.finish(self);
        sum
    }
}

impl Summary {
    /// At the start of a run, with `sim`'s current state.
    fn start(sim: &Sim) -> Self {
        Self {
            max_alt_m: sim.body.altitude_m(),
            ..Self::default()
        }
    }

    /// Folds a step into the summary.
    #[allow(clippy::cast_precision_loss, reason = "the durations are small")]
    fn record(&mut self, rec: &StepRecord) {
        let o = &rec.outputs;
        self.steps += 1;
        self.max_alt_m = self.max_alt_m.max(rec.truth.altitude_m());
        if let (None, Some(v)) = (self.touchdown, rec.impact_speed_mps) {
            self.touchdown = Some((rec.t_us as f32 * 1e-6, v));
        }
        for (_, e) in o.events.iter() {
            let i = match e.severity() {
                Severity::Info => 0,
                Severity::Warning => 1,
                Severity::Critical => 2,
            };
            self.events[i] += 1;
        }
        self.dropped_events += u32::from(o.events.dropped());
        self.max_motor_cmd = o
            .actuators
            .motors
            .iter()
            .fold(self.max_motor_cmd, |a, &b| a.max(b));
    }

    /// Writes the duration and sample counts at the end of a run.
    #[allow(clippy::cast_precision_loss, reason = "the step count is small")]
    fn finish(&mut self, sim: &Sim) {
        self.sim_time_s = self.steps as f32 / sim.cfg.rate_hz;
        self.samples = sim.sample_counts;
    }
}

// ------------------------------------------------------------ type conversion

fn v3(v: V3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn to_imu(r: ImuReading) -> ImuSample {
    ImuSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        gyro_rps: v3(r.gyro_rps),
        accel_mps2: v3(r.accel_mps2),
        temp_c: r.temp_c,
        gyro_clipped: false,
        accel_clipped: false,
    }
}

fn to_baro(r: BaroReading) -> BaroSample {
    BaroSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        pressure_pa: r.pressure_pa,
        temp_c: r.temp_c,
    }
}

fn to_gnss(r: GnssReading) -> GnssFix {
    GnssFix {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        fix_type: GnssFixType::Fix3d,
        lat_1e7: r.lat_1e7,
        lon_1e7: r.lon_1e7,
        alt_mm: r.alt_mm,
        vel_ned_mps: v3(r.vel_ned_mps),
        h_acc_m: r.h_acc_m,
        v_acc_m: r.v_acc_m,
        s_acc_mps: r.s_acc_mps,
        satellites: r.satellites,
        // There is no UTC in the simulation; the scenario will supply it once Remote ID tests exist.
        utc_us: 0,
    }
}

fn to_mag(r: MagReading) -> MagSample {
    MagSample {
        t: Timestamp::from_micros(r.t_us),
        id: SensorId(0),
        field_gauss: v3(r.field_gauss),
    }
}

pub mod external;
pub mod external_plane;
pub mod mavlink_link;
pub mod plane;
pub mod scenario;
pub mod watchdog;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_airframe;
#[cfg(test)]
mod tests_battery;
#[cfg(test)]
mod tests_compliance;
#[cfg(test)]
mod tests_dead_reckoning;
#[cfg(test)]
mod tests_estimator;
#[cfg(test)]
mod tests_flight;
#[cfg(test)]
mod tests_mission;
#[cfg(test)]
mod tests_mission_speed;
#[cfg(test)]
mod tests_nano;
#[cfg(test)]
mod tests_plane;
#[cfg(test)]
mod tests_takeoff;
#[cfg(test)]
mod tests_timing;
#[cfg(test)]
mod tests_timing_ekf;
#[cfg(test)]
mod tests_watchdog;
