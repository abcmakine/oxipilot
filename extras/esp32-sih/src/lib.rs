// SPDX-License-Identifier: BSD-3-Clause
//! Simulation-in-hardware on any target: the physics, the sensor models and
//! the core in lockstep, as `sim-runner` does on the host, with no `std` and
//! no allocation. It is split in two halves that talk only through two
//! messages ([`frame`]): the [`Plant`] (sensor models and physics) and the
//! [`Pilot`] (the core). They run one after the other on one core
//! ([`fly`]), or on two cores over `oxi-bus` `Smp` topics (ADR-0031): the
//! host's test with two threads, the ESP32 binary with its two cores.
//! Every way prints the same report, so they compare line by line.
//!
//! The flight: a ground station is up from the start (its heartbeat once a
//! second, `RC_NEED` 0), it arms at 5 s, commands a take-off to 2 m at 5.5 s,
//! lands at 15 s, and the run ends at 22 s.
#![no_std]

pub mod frame;

use core_autopilot::params::Table as _;
use core_autopilot::{Autopilot, Config};
use core_types::{
    BaroSample, Command, CommandSource, FlightMode, GnssFix, GnssFixType, ImuSample, Inputs,
    MagSample, ParamId, ParamValue, SensorId, Severity, StampedCommand, Timestamp, Vec3,
};
use frame::{MotorFrame, SensorFrame};
use oxi_bus::{Smp, Topic};
use sim_physics::{BodyState, Environment};
use sim_sensors::{GeoOrigin, SensorSuite};
use sim_vehicles::{QuadParams, QuadX};

/// Control and physics rate, Hz.
pub const RATE_HZ: u32 = 1000;
/// Step period, µs.
pub const PERIOD_US: u64 = 1_000_000 / RATE_HZ as u64;
/// Steps of the whole run (22 s).
pub const STEPS: u32 = 22 * RATE_HZ;
const SEED: u64 = 1;
const HEARTBEAT_US: u64 = 1_000_000;
const ARM_US: u64 = 5_000_000;
const TAKEOFF_US: u64 = 5_500_000;
const LAND_US: u64 = 15_000_000;
const HOVER_CHECK_US: u64 = 14_000_000;
const TAKEOFF_ALT_M: f32 = 2.0;

/// The topics between the two halves when they run on two cores.
pub static SENSORS: Topic<SensorFrame, 2, Smp> = Topic::new();
/// See [`SENSORS`].
pub static MOTORS: Topic<MotorFrame, 2, Smp> = Topic::new();

/// What the plant saw: the true flight.
#[derive(Clone, Copy, Debug, Default)]
pub struct PlantReport {
    /// Highest true altitude, m.
    pub max_alt_m: f32,
    /// True altitude at 14 s (in the hover), m.
    pub hover_alt_m: f32,
    /// First touchdown after the take-off: time, s, and speed, m/s.
    pub touchdown: Option<(f32, f32)>,
}

/// What the pilot saw: the core's side.
#[derive(Clone, Copy, Debug, Default)]
pub struct PilotReport {
    /// Steps run.
    pub steps: u32,
    /// The core's mode at the end.
    pub final_mode: Option<FlightMode>,
    /// Events the core raised: info, warning, critical.
    pub events: [u32; 3],
    /// A sum of the motor commands of every step: one number that differs
    /// when any step's output differs.
    pub motor_sum: f32,
}

/// The sensor models, the vehicle and the physics.
pub struct Plant {
    env: Environment,
    body: BodyState,
    vehicle: QuadX,
    sensors: SensorSuite,
    n: usize,
    /// What it measured so far.
    pub report: PlantReport,
}

impl Default for Plant {
    fn default() -> Self {
        Self::new()
    }
}

impl Plant {
    /// The 2 kg quad standing on the ground.
    #[must_use]
    pub fn new() -> Self {
        let quad = QuadParams::quad_x_2kg();
        Self {
            env: Environment::default(),
            body: BodyState::at_altitude(0.0),
            vehicle: QuadX::new(quad),
            sensors: SensorSuite::new(SEED, GeoOrigin::default()),
            n: sim_vehicles::frames::geometry(quad.frame).len(),
            report: PlantReport::default(),
        }
    }

    /// The readings of step `k`.
    pub fn sense(&mut self, k: u32) -> SensorFrame {
        let r = self.sensors.sample(t_us(k), &self.body, &self.env);
        SensorFrame::new(k, &r)
    }

    /// Applies the motor commands of step `m.k` for one period.
    #[allow(clippy::cast_precision_loss, reason = "times are small")]
    pub fn act(&mut self, m: &MotorFrame) {
        let dt = PERIOD_US as f32 * 1e-6;
        let cmd = &m.motors[..self.n];
        let wrench = self.vehicle.update(cmd, &self.body, &self.env, dt);
        let info = sim_physics::step(
            &mut self.body,
            &self.vehicle.body_params(),
            &self.env,
            &wrench,
            dt,
        );
        let t = t_us(m.k);
        let rep = &mut self.report;
        rep.max_alt_m = rep.max_alt_m.max(self.body.altitude_m());
        if t == HOVER_CHECK_US {
            rep.hover_alt_m = self.body.altitude_m();
        }
        if rep.touchdown.is_none() && t > TAKEOFF_US && info.touched_down {
            rep.touchdown = Some((t as f32 * 1e-6, info.impact_speed_mps));
        }
    }
}

/// The core and the ground station's script.
pub struct Pilot {
    ap: Autopilot,
    n: usize,
    /// What it measured so far.
    pub report: PilotReport,
}

impl Default for Pilot {
    fn default() -> Self {
        Self::new()
    }
}

impl Pilot {
    /// The core configured as `sim-runner` configures it for the 2 kg quad.
    #[must_use]
    pub fn new() -> Self {
        let quad = QuadParams::quad_x_2kg();
        Self {
            ap: Autopilot::new(config(&quad, &Environment::default())),
            n: sim_vehicles::frames::geometry(quad.frame).len(),
            report: PilotReport::default(),
        }
    }

    /// One step of the core on the readings of step `s.k`.
    pub fn step(&mut self, s: &SensorFrame) -> MotorFrame {
        let t = t_us(s.k);
        let imu = s.imu.map(|r| {
            [ImuSample {
                t: Timestamp::from_micros(r.t_us),
                id: SensorId(0),
                gyro_rps: v3(r.gyro_rps),
                accel_mps2: v3(r.accel_mps2),
                temp_c: r.temp_c,
                gyro_clipped: false,
                accel_clipped: false,
            }]
        });
        let baro = s.baro.map(|r| {
            [BaroSample {
                t: Timestamp::from_micros(r.t_us),
                id: SensorId(0),
                pressure_pa: r.pressure_pa,
                temp_c: r.temp_c,
            }]
        });
        let gnss = s.gnss.map(|r| {
            [GnssFix {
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
                utc_us: 0,
            }]
        });
        let mag = s.mag.map(|r| {
            [MagSample {
                t: Timestamp::from_micros(r.t_us),
                id: SensorId(0),
                field_gauss: v3(r.field_gauss),
            }]
        });
        let command = match t {
            ARM_US => Some(Command::Arm),
            TAKEOFF_US => Some(Command::Takeoff {
                alt_m: TAKEOFF_ALT_M,
            }),
            LAND_US => Some(Command::Land),
            _ => None,
        };
        let stamped = command.map(|command| {
            [StampedCommand {
                t: Timestamp::from_micros(t),
                source: CommandSource::GroundStation,
                command,
            }]
        });
        let inputs = Inputs {
            imu: imu.as_ref().map_or(&[], |a| a),
            baro: baro.as_ref().map_or(&[], |a| a),
            gnss: gnss.as_ref().map_or(&[], |a| a),
            mag: mag.as_ref().map_or(&[], |a| a),
            commands: stamped.as_ref().map_or(&[], |a| a),
            gcs_heartbeat: t.is_multiple_of(HEARTBEAT_US),
            ..Inputs::empty()
        };
        let out = self.ap.step(Timestamp::from_micros(t), &inputs);

        let mut m = MotorFrame {
            k: s.k,
            motors: [0.0; 8],
            sent_us: 0,
        };
        m.motors[..self.n].copy_from_slice(&out.actuators.motors[..self.n]);
        let rep = &mut self.report;
        rep.steps += 1;
        for (_, e) in out.events.iter() {
            let i = match e.severity() {
                Severity::Info => 0,
                Severity::Warning => 1,
                Severity::Critical => 2,
            };
            rep.events[i] += 1;
        }
        rep.motor_sum += m.motors[..self.n].iter().sum::<f32>();
        rep.final_mode = Some(self.ap.mode());
        m
    }
}

/// Time spent, µs of the clock given: total and worst of each half.
#[derive(Clone, Copy, Debug, Default)]
pub struct Timing {
    /// The core's step: total, worst.
    pub pilot_us: (u64, u64),
    /// Sensor models and physics: total, worst.
    pub plant_us: (u64, u64),
}

impl Timing {
    fn add(v: &mut (u64, u64), d: u64) {
        v.0 += d;
        v.1 = v.1.max(d);
    }
}

/// The whole flight on one core: plant and pilot one after the other.
/// `now_us` is the target's clock, only for the timing.
pub fn fly(plant: &mut Plant, pilot: &mut Pilot, mut now_us: impl FnMut() -> u64) -> Timing {
    let mut tm = Timing::default();
    for k in 0..STEPS {
        let t0 = now_us();
        let s = plant.sense(k);
        let t1 = now_us();
        let m = pilot.step(&s);
        let t2 = now_us();
        plant.act(&m);
        let t3 = now_us();
        Timing::add(&mut tm.pilot_us, t2 - t1);
        Timing::add(&mut tm.plant_us, (t1 - t0) + (t3 - t2));
    }
    tm
}

/// The plant's side of a two-core run.
#[derive(Clone, Copy, Debug, Default)]
pub struct PlantLoop {
    /// Sensor models and physics: total, worst, µs.
    pub work_us: (u64, u64),
    /// From the pilot's publish of the motors to the plant's receipt,
    /// across the cores: total, worst, µs.
    pub latency_us: (u64, u64),
}

/// The plant's half on its own core: send the readings of step `k`, wait
/// for the motors of step `k`, apply them.
pub fn plant_loop(plant: &mut Plant, mut now_us: impl FnMut() -> u64) -> PlantLoop {
    let mut motors = MOTORS.subscribe();
    let mut st = PlantLoop::default();
    for k in 0..STEPS {
        let t0 = now_us();
        let s = plant.sense(k);
        let t1 = now_us();
        SENSORS.publish(s);
        let m = loop {
            if let Some(m) = motors.try_recv()
                && m.k == k
            {
                break m;
            }
            core::hint::spin_loop();
        };
        let t2 = now_us();
        plant.act(&m);
        let t3 = now_us();
        Timing::add(&mut st.work_us, (t1 - t0) + (t3 - t2));
        Timing::add(&mut st.latency_us, t2.saturating_sub(m.sent_us));
    }
    st
}

/// The pilot's side of a two-core run.
#[derive(Clone, Copy, Debug, Default)]
pub struct PilotLoop {
    /// The core's step: total, worst, µs.
    pub step_us: (u64, u64),
    /// Paced runs: how late each step started after its tick: total,
    /// worst, µs.
    pub late_us: (u64, u64),
    /// Paced runs: steps whose readings were not there at the tick.
    pub frame_late: u32,
    /// Paced runs: steps that ended after the next tick.
    pub overruns: u32,
}

/// The pilot's half on its own core. With `period_us` it runs as a flight
/// controller does: each step starts at its tick (`k * period_us` after the
/// first), busy-waiting for it; without, as fast as the plant allows.
pub fn pilot_loop(
    pilot: &mut Pilot,
    period_us: Option<u64>,
    mut now_us: impl FnMut() -> u64,
) -> PilotLoop {
    let mut sensors = SENSORS.subscribe_from_oldest();
    let mut st = PilotLoop::default();
    let start = now_us();
    for k in 0..STEPS {
        let tick = period_us.map(|p| start + u64::from(k) * p);
        if let Some(tick) = tick {
            while now_us() < tick {
                core::hint::spin_loop();
            }
        }
        let ready = sensors.pending() > 0;
        let s = wait_frame(&mut sensors, k);
        let t0 = now_us();
        let mut m = pilot.step(&s);
        let t1 = now_us();
        m.sent_us = t1;
        MOTORS.publish(m);
        Timing::add(&mut st.step_us, t1 - t0);
        if let (Some(tick), Some(p)) = (tick, period_us) {
            Timing::add(&mut st.late_us, t0 - tick);
            st.frame_late += u32::from(!ready);
            st.overruns += u32::from(t1 > tick + p);
        }
    }
    st
}

/// Waits for the readings of step `k`.
pub fn wait_frame(sub: &mut oxi_bus::Subscriber<'_, SensorFrame, 2, Smp>, k: u32) -> SensorFrame {
    loop {
        if let Some(s) = sub.try_recv()
            && s.k == k
        {
            return s;
        }
        core::hint::spin_loop();
    }
}

/// The core's configuration as `sim-runner` builds it for this vehicle,
/// with a ground station in place of the transmitter.
#[allow(clippy::cast_precision_loss, reason = "the rate is small")]
fn config(quad: &QuadParams, env: &Environment) -> Config {
    let frame =
        core_vehicle::Frame::from_code(i32::from(quad.frame)).unwrap_or(core_vehicle::Frame::QuadX);
    let mut model = core_autopilot::params::vehicle(
        &core_autopilot::params::Params::DEFAULT,
        quad.spin_reversed,
    );
    model.frame = frame;
    let mut cfg = Config {
        loop_rate_hz: RATE_HZ as f32,
        rng_seed: SEED,
        vehicle: core_vehicle::Vehicle::Multirotor(model),
        ..Config::sitl()
    };
    let hover = QuadX::new(*quad).hover_command(env);
    let drag = quad.drag_ns_per_m / quad.mass_kg;
    for (name, v) in [
        ("THR_HOVER", ParamValue::F32(hover.clamp(0.1, 0.8))),
        ("EKF_DRAG", ParamValue::F32(drag.clamp(0.0, 1.0))),
        ("RC_NEED", ParamValue::I32(0)),
    ] {
        let _ = cfg.params.set(&ParamId::from_name(name), v, false);
    }
    cfg
}

const fn t_us(k: u32) -> u64 {
    k as u64 * PERIOD_US
}

const fn v3(v: [f32; 3]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// Writes the flight's lines, the same on every target and every split.
///
/// # Errors
///
/// When the writer fails.
pub fn write_flight(
    w: &mut impl core::fmt::Write,
    target: &str,
    plant: &PlantReport,
    pilot: &PilotReport,
) -> core::fmt::Result {
    writeln!(w, "oxipilot sih on {target}")?;
    writeln!(w, "steps        : {}", pilot.steps)?;
    writeln!(w, "max altitude : {:.3} m", plant.max_alt_m)?;
    writeln!(w, "hover at 14 s: {:.3} m", plant.hover_alt_m)?;
    match plant.touchdown {
        Some((t, v)) => writeln!(w, "touchdown    : {t:.3} s at {v:.3} m/s")?,
        None => writeln!(w, "touchdown    : none")?,
    }
    writeln!(w, "final mode   : {:?}", pilot.final_mode)?;
    writeln!(
        w,
        "events       : {} info, {} warning, {} critical",
        pilot.events[0], pilot.events[1], pilot.events[2]
    )?;
    writeln!(w, "motor sum    : {:.6e}", pilot.motor_sum)
}

/// Writes the timing lines.
///
/// # Errors
///
/// When the writer fails.
pub fn write_timing(w: &mut impl core::fmt::Write, steps: u32, tm: &Timing) -> core::fmt::Result {
    let n = u64::from(steps.max(1));
    writeln!(
        w,
        "core step    : {} us mean, {} us worst",
        tm.pilot_us.0 / n,
        tm.pilot_us.1
    )?;
    writeln!(
        w,
        "plant step   : {} us mean, {} us worst",
        tm.plant_us.0 / n,
        tm.plant_us.1
    )
}
