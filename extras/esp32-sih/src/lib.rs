// SPDX-License-Identifier: BSD-3-Clause
//! Simulation-in-hardware on any target: the physics, the sensor models and
//! the core in lockstep, as `sim-runner` does on the host, with no `std` and
//! no allocation. The same flight runs on the host (`cargo test`) and on an
//! ESP32 (`src/bin/esp32.rs`); both print the same report, so the two can be
//! compared line by line.
//!
//! The flight: a ground station is up from the start (its heartbeat once a
//! second, `RC_NEED` 0), it arms at 5 s, commands a take-off to 2 m at 5.5 s,
//! lands at 15 s, and the run ends at 22 s.
#![no_std]

use core_autopilot::params::Table as _;
use core_autopilot::{Autopilot, Config};
use core_types::{
    BaroSample, Command, CommandSource, FlightMode, GnssFix, GnssFixType, ImuSample, Inputs,
    MagSample, ParamId, ParamValue, SensorId, Severity, StampedCommand, Timestamp, Vec3,
};
use sim_physics::{BodyState, Environment, V3};
use sim_sensors::{BaroReading, GeoOrigin, GnssReading, ImuReading, MagReading, SensorSuite};
use sim_vehicles::{QuadParams, QuadX};

/// Control and physics rate, Hz.
pub const RATE_HZ: f32 = 1000.0;
/// Steps of the whole run (22 s at 1 kHz).
pub const STEPS: u64 = 22_000;
const PERIOD_US: u64 = 1_000;
const SEED: u64 = 1;
const HEARTBEAT_US: u64 = 1_000_000;
const ARM_US: u64 = 5_000_000;
const TAKEOFF_US: u64 = 5_500_000;
const LAND_US: u64 = 15_000_000;
const TAKEOFF_ALT_M: f32 = 2.0;

/// What the run measured.
#[derive(Clone, Copy, Debug, Default)]
pub struct Report {
    /// Steps run.
    pub steps: u64,
    /// Highest true altitude, m.
    pub max_alt_m: f32,
    /// True altitude at 14 s (in the hover), m.
    pub hover_alt_m: f32,
    /// First touchdown after the take-off: time, s, and speed, m/s.
    pub touchdown: Option<(f32, f32)>,
    /// The core's mode at the end.
    pub final_mode: Option<FlightMode>,
    /// Events the core raised: info, warning, critical.
    pub events: [u32; 3],
    /// A sum of the motor commands of every step: one number that differs
    /// when any step's output differs.
    pub motor_sum: f32,
    /// Time in `Autopilot::step`: total and worst, µs of the clock given.
    pub core_us: (u64, u64),
    /// Time in the sensor models and physics: total, µs.
    pub sim_us: u64,
}

/// Runs the flight. `now_us` is the target's clock (only for the timing;
/// the flight itself runs on simulated time).
#[allow(
    clippy::cast_precision_loss,
    reason = "step counts and times are small"
)]
pub fn fly(mut now_us: impl FnMut() -> u64) -> Report {
    let quad = QuadParams::quad_x_2kg();
    let env = Environment::default();
    let mut ap = Autopilot::new(config(&quad, &env));
    let mut body = BodyState::at_altitude(0.0);
    let mut vehicle = QuadX::new(quad);
    let mut sensors = SensorSuite::new(SEED, GeoOrigin::default());
    let n = sim_vehicles::frames::geometry(quad.frame).len();
    let dt = PERIOD_US as f32 * 1e-6;
    let mut rep = Report::default();

    for k in 0..STEPS {
        let t_us = k * PERIOD_US;
        let t0 = now_us();
        let r = sensors.sample(t_us, &body, &env);
        let imu = r.imu.map(|s| [to_imu(s)]);
        let baro = r.baro.map(|s| [to_baro(s)]);
        let gnss = r.gnss.map(|s| [to_gnss(s)]);
        let mag = r.mag.map(|s| [to_mag(s)]);
        let command = match t_us {
            ARM_US => Some(Command::Arm),
            TAKEOFF_US => Some(Command::Takeoff {
                alt_m: TAKEOFF_ALT_M,
            }),
            LAND_US => Some(Command::Land),
            _ => None,
        };
        let stamped = command.map(|command| {
            [StampedCommand {
                t: Timestamp::from_micros(t_us),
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
            gcs_heartbeat: t_us.is_multiple_of(HEARTBEAT_US),
            ..Inputs::empty()
        };

        let t1 = now_us();
        let out = ap.step(Timestamp::from_micros(t_us), &inputs);
        let t2 = now_us();

        let mut cmd = [0.0f32; 8];
        cmd[..n].copy_from_slice(&out.actuators.motors[..n]);
        let wrench = vehicle.update(&cmd[..n], &body, &env, dt);
        let info = sim_physics::step(&mut body, &vehicle.body_params(), &env, &wrench, dt);
        let t3 = now_us();

        rep.steps += 1;
        let core = t2 - t1;
        rep.core_us.0 += core;
        rep.core_us.1 = rep.core_us.1.max(core);
        rep.sim_us += (t1 - t0) + (t3 - t2);
        rep.max_alt_m = rep.max_alt_m.max(body.altitude_m());
        if t_us == 14_000_000 {
            rep.hover_alt_m = body.altitude_m();
        }
        if rep.touchdown.is_none() && t_us > TAKEOFF_US && info.touched_down {
            rep.touchdown = Some((t_us as f32 * 1e-6, info.impact_speed_mps));
        }
        for (_, e) in out.events.iter() {
            let i = match e.severity() {
                Severity::Info => 0,
                Severity::Warning => 1,
                Severity::Critical => 2,
            };
            rep.events[i] += 1;
        }
        rep.motor_sum += cmd[..n].iter().sum::<f32>();
    }
    rep.final_mode = Some(ap.mode());
    rep
}

/// The core's configuration as `sim-runner` builds it for this vehicle,
/// with a ground station in place of the transmitter.
fn config(quad: &QuadParams, env: &Environment) -> Config {
    let frame =
        core_vehicle::Frame::from_code(i32::from(quad.frame)).unwrap_or(core_vehicle::Frame::QuadX);
    let mut model = core_autopilot::params::vehicle(
        &core_autopilot::params::Params::DEFAULT,
        quad.spin_reversed,
    );
    model.frame = frame;
    let mut cfg = Config {
        loop_rate_hz: RATE_HZ,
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

/// Writes the report as the lines both targets print.
///
/// # Errors
///
/// When the writer fails.
pub fn write_report(w: &mut impl core::fmt::Write, target: &str, r: &Report) -> core::fmt::Result {
    writeln!(w, "oxipilot sih on {target}")?;
    writeln!(w, "steps        : {}", r.steps)?;
    writeln!(w, "max altitude : {:.3} m", r.max_alt_m)?;
    writeln!(w, "hover at 14 s: {:.3} m", r.hover_alt_m)?;
    match r.touchdown {
        Some((t, v)) => writeln!(w, "touchdown    : {t:.3} s at {v:.3} m/s")?,
        None => writeln!(w, "touchdown    : none")?,
    }
    writeln!(w, "final mode   : {:?}", r.final_mode)?;
    writeln!(
        w,
        "events       : {} info, {} warning, {} critical",
        r.events[0], r.events[1], r.events[2]
    )?;
    writeln!(w, "motor sum    : {:.6e}", r.motor_sum)?;
    let steps = r.steps.max(1);
    writeln!(
        w,
        "core step    : {} us mean, {} us worst",
        r.core_us.0 / steps,
        r.core_us.1
    )?;
    writeln!(w, "sim per step : {} us mean", r.sim_us / steps)
}
