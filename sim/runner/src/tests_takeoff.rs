// SPDX-License-Identifier: BSD-3-Clause
//! Level take-off with the errors of a real small vehicle present
//! (ADR-0029): per-motor thrust mismatch, a centre of gravity off the
//! centre, a tilted floor, an accelerometer offset, gyro and accelerometer
//! noise at the level measured on the Crazyflie, a yaw moment that grows
//! with thrust, slower motors than the model, and a floor that lets the
//! vehicle turn in yaw. The nano plant at 500 Hz, the core built from the
//! parameters a user sets (the defaults, ADR-0030), barometer only.
//!
//! The three take-offs share the mechanism and are measured the same way:
//! the thrust hop, the commanded take-off (`NAV_TAKEOFF` into AltHold) and
//! a pilot's take-off in Stabilize. Each test prints its numbers; they are
//! the simulation's, not a vehicle's.

use core_autopilot::params::Params;
use core_autopilot::params::Table as _;
use core_types::{Command, FlightMode, ParamId, ParamValue};
use sim_physics::{BodyState, V3};
use sim_vehicles::QuadParams;

use crate::{GustConfig, Sim, SimConfig, StepRecord};

const RATE_HZ: f32 = 500.0;

/// The errors put into the plant and the sensors.
#[derive(Clone, Copy, Debug)]
pub struct Errors {
    /// Per-motor thrust multiplier (core order: front right, rear left,
    /// front left, rear right).
    pub thrust_scale: [f32; 4],
    /// Centre of gravity from the motors' centre, body frame, m.
    pub cg_offset_m: V3,
    /// Floor slope `[roll, pitch]`, degrees.
    pub floor_deg: [f32; 2],
    /// Fixed accelerometer offset, m/s².
    pub accel_offset_mps2: V3,
    /// White gyro noise per sample, rad/s.
    pub gyro_noise_rps: f32,
    /// White accelerometer noise per sample, m/s².
    pub accel_noise_mps2: f32,
    /// Yaw moment per newton of thrust, m.
    pub yaw_per_thrust_m: f32,
    /// Motor time constant of the plant, s (the model says 30 ms).
    pub motor_tau_s: f32,
    /// Viscous yaw friction of the floor, N·m·s (`None`: the floor holds
    /// the yaw).
    pub yaw_friction_nms: Option<f32>,
    /// The plant the errors are put into (500 Hz loop for every class).
    pub plant: QuadParams,
}

impl Errors {
    /// None at all: the plant is the model.
    pub const NONE: Self = Self {
        thrust_scale: [1.0; 4],
        cg_offset_m: V3::ZERO,
        floor_deg: [0.0; 2],
        accel_offset_mps2: V3::ZERO,
        gyro_noise_rps: 0.003,
        accel_noise_mps2: 0.03,
        yaw_per_thrust_m: 0.0,
        motor_tau_s: 0.03,
        yaw_friction_nms: None,
        plant: QuadParams::quad_nano(),
    };

    /// What the Crazyflie bench showed, all at once (bench notes
    /// 2026-11-19): motors a few percent apart (right side stronger), the
    /// centre of gravity 2 mm behind and 1 mm left of the motors' centre,
    /// the floor 1 degree off level, the uncalibrated accelerometer's
    /// 0.05 / -0.04 m/s² (about 0.3 degrees), gyro noise 1 rad/s and
    /// accelerometer noise 10 m/s² per sample (white; the bench's standard
    /// deviations were 0.2..4 rad/s and 3.5..18 m/s² with the motors
    /// running), a yaw moment that turns the vehicle at about 0.3 rad/s
    /// against the proportional yaw loop near hover, motors at 50 ms
    /// instead of the model's 30, and a floor that lets it turn.
    pub const BENCH: Self = Self {
        thrust_scale: [1.03, 0.97, 0.98, 1.02],
        cg_offset_m: V3::new(-0.002, -0.001, 0.0),
        floor_deg: [1.0, -0.7],
        accel_offset_mps2: V3::new(0.05, -0.04, 0.0),
        gyro_noise_rps: 0.2,
        accel_noise_mps2: 5.0,
        yaw_per_thrust_m: 5.0e-4,
        motor_tau_s: 0.05,
        yaw_friction_nms: Some(2.0e-4),
        plant: QuadParams::quad_nano(),
    };

    /// No errors on another plant (its own motor time constant kept).
    #[must_use]
    pub const fn none_on(plant: QuadParams) -> Self {
        Self {
            motor_tau_s: plant.motor_tau_s,
            plant,
            ..Self::NONE
        }
    }

    /// The plant's hover command (every motor, level).
    #[must_use]
    pub fn hover_cmd(&self) -> f32 {
        let p = &self.plant;
        let mean: f32 = self.thrust_scale.iter().sum::<f32>() / 4.0;
        libm::sqrtf(p.mass_kg * 9.806_65 / (4.0 * p.max_thrust_n * mean))
    }
}

/// What a take-off is measured by.
#[derive(Clone, Copy, Debug, Default)]
pub struct Metrics {
    /// Time from the start of the take-off to the first step in the air, s.
    pub liftoff_s: Option<f32>,
    /// True tilt at lift-off, degrees.
    pub tilt_at_liftoff_deg: f32,
    /// Largest true tilt in the first second in the air, degrees.
    pub tilt_first_s_deg: f32,
    /// Horizontal speed one second after lift-off, m/s.
    pub speed_1s_mps: f32,
    /// Horizontal distance from the start one second after lift-off, m.
    pub drift_1s_m: f32,
    /// Heading change from the start of the take-off to one second after
    /// lift-off, degrees.
    pub yaw_change_deg: f32,
    /// Largest spread between the motor commands while on the ground.
    pub spread_ground: f32,
    /// Largest spread between the motor commands overall.
    pub spread_max: f32,
    /// Largest commanded roll/pitch torque on the ground (normalised).
    pub ground_moment_nm: f32,
    /// Highest true altitude, m.
    pub max_alt_m: f32,
}

impl core::fmt::Display for Metrics {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "lift-off {:?} s, tilt at lift-off {:.2} deg, first second {:.2} deg, speed after 1 s {:.3} m/s, drift {:.3} m, yaw {:.1} deg, spread ground {:.3} / max {:.3}, ground torque {:.3}, highest {:.3} m",
            self.liftoff_s.map(|t| (t * 100.0).round() / 100.0),
            self.tilt_at_liftoff_deg,
            self.tilt_first_s_deg,
            self.speed_1s_mps,
            self.drift_1s_m,
            self.yaw_change_deg,
            self.spread_ground,
            self.spread_max,
            self.ground_moment_nm,
            self.max_alt_m,
        )
    }
}

fn tilt_deg(b: &BodyState) -> f32 {
    let z = b.att.rotate(V3::new(0.0, 0.0, 1.0)).z.clamp(-1.0, 1.0);
    libm::acosf(z).to_degrees()
}

fn yaw_of(b: &BodyState) -> f32 {
    let q = b.att;
    libm::atan2f(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )
}

fn table(rc_need: bool) -> Params {
    let mut p = Params::DEFAULT;
    p.set(
        &ParamId::from_name("FS_HOLD_T"),
        ParamValue::F32(0.0),
        false,
    )
    .expect("FS_HOLD_T");
    if !rc_need {
        p.set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
            .expect("RC_NEED");
    }
    // Tuning runs: the gains from the environment.
    for (name, var) in [
        ("RATE_RP_P", "OXI_RP_P"),
        ("RATE_RP_D", "OXI_RP_D"),
        ("RATE_RP_I", "OXI_RP_I"),
        ("THR_HOVER", "OXI_HOVER"),
        ("GYRO_DLPF_HZ", "OXI_DLPF"),
    ] {
        if let Some(v) = std::env::var(var).ok().and_then(|v| v.parse::<f32>().ok()) {
            p.set(&ParamId::from_name(name), ParamValue::F32(v), false)
                .expect(name);
        }
    }
    p
}

/// The nano plant with `e` and the core of a nano vehicle.
pub fn sim(seed: u64, e: &Errors, rc_need: bool) -> Sim {
    let mut quad = e.plant;
    quad.thrust_scale[..4].copy_from_slice(&e.thrust_scale);
    quad.cg_offset_m = e.cg_offset_m;
    quad.yaw_torque_per_thrust_m = e.yaw_per_thrust_m;
    quad.motor_tau_s = e.motor_tau_s;
    let p = table(rc_need);
    let mut d = SimConfig::default();
    d.env.ground_yaw_friction_nms = e.yaw_friction_nms;
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        rate_hz: RATE_HZ,
        quad,
        gust: GustConfig {
            sigma_mps: 0.1,
            tau_s: 1.0,
        },
        params: Some(p),
        floor_tilt_rad: [e.floor_deg[0].to_radians(), e.floor_deg[1].to_radians()],
        ..d
    });
    let sn = s.sensors_mut();
    sn.gnss.cfg.common.enabled = false;
    sn.mag.cfg.common.enabled = false;
    sn.baro.cfg.noise_pa = 1.3;
    sn.imu.cfg.accel_offset_mps2 = e.accel_offset_mps2;
    s
}

/// The vibration of running motors: the sensor noise of `e` from now on
/// (at rest, before arming, the bench showed 0.01 rad/s and 0.04 m/s²).
fn motors_running(s: &mut Sim, e: &Errors) {
    let sn = s.sensors_mut();
    sn.imu.cfg.gyro_noise_rps = e.gyro_noise_rps;
    sn.imu.cfg.accel_noise_mps2 = e.accel_noise_mps2;
}

/// Folds steps into [`Metrics`].
struct Meter {
    m: Metrics,
    k: u32,
    start_xy: Option<(f32, f32)>,
    start_yaw: Option<f32>,
    air_k: Option<u32>,
    done: bool,
}

impl Meter {
    const fn new() -> Self {
        Self {
            m: Metrics {
                liftoff_s: None,
                tilt_at_liftoff_deg: 0.0,
                tilt_first_s_deg: 0.0,
                speed_1s_mps: 0.0,
                drift_1s_m: 0.0,
                yaw_change_deg: 0.0,
                spread_ground: 0.0,
                spread_max: 0.0,
                ground_moment_nm: 0.0,
                max_alt_m: 0.0,
            },
            k: 0,
            start_xy: None,
            start_yaw: None,
            air_k: None,
            done: false,
        }
    }

    #[allow(
        clippy::cast_precision_loss,
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "step counts"
    )]
    fn step(&mut self, r: &StepRecord) {
        let b = &r.truth;
        let (x0, y0) = *self.start_xy.get_or_insert((b.pos_ned_m.x, b.pos_ned_m.y));
        let yaw0 = *self.start_yaw.get_or_insert(yaw_of(b));
        self.k += 1;
        self.m.max_alt_m = self.m.max_alt_m.max(b.altitude_m());
        let mot = &r.outputs.actuators.motors[..4];
        let armed = r.outputs.mode != FlightMode::Disarmed;
        let spread = if armed {
            mot.iter().copied().fold(f32::MIN, f32::max)
                - mot.iter().copied().fold(f32::MAX, f32::min)
        } else {
            0.0
        };
        self.m.spread_max = self.m.spread_max.max(spread);
        if self.air_k.is_none() {
            if b.on_ground || b.altitude_m() < 0.002 {
                self.m.spread_ground = self.m.spread_ground.max(spread);
                let t = r.outputs.demanded_wrench.torque_nm;
                if armed {
                    self.m.ground_moment_nm = self
                        .m
                        .ground_moment_nm
                        .max(libm::sqrtf(t.x * t.x + t.y * t.y));
                }
            } else {
                self.air_k = Some(self.k);
                self.m.liftoff_s = Some(self.k as f32 / RATE_HZ);
                self.m.tilt_at_liftoff_deg = tilt_deg(b);
            }
        }
        if let Some(a) = self.air_k
            && !self.done
        {
            self.m.tilt_first_s_deg = self.m.tilt_first_s_deg.max(tilt_deg(b));
            let mut dyaw = (yaw_of(b) - yaw0).to_degrees();
            if dyaw > 180.0 {
                dyaw -= 360.0;
            } else if dyaw < -180.0 {
                dyaw += 360.0;
            }
            self.m.yaw_change_deg = dyaw.abs().max(self.m.yaw_change_deg);
            if self.k >= a + RATE_HZ as u32 {
                self.done = true;
                let v = b.vel_ned_mps;
                self.m.speed_1s_mps = libm::sqrtf(v.x * v.x + v.y * v.y);
                let (dx, dy) = (b.pos_ned_m.x - x0, b.pos_ned_m.y - y0);
                self.m.drift_1s_m = libm::sqrtf(dx * dx + dy * dy);
            }
        }
    }
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations"
)]
fn run(s: &mut Sim, seconds: f32, mut f: impl FnMut(&mut Sim, &StepRecord)) {
    for _ in 0..(seconds * RATE_HZ) as u32 {
        let r = s.step();
        f(s, &r);
    }
}

/// Armed by the ground station after 5 s on the ground, no RC.
fn arm_by_command(s: &mut Sim) {
    s.set_gcs_link(true);
    run(s, 5.0, |_, _| {});
    s.send_command(Command::Arm);
    run(s, 0.1, |_, _| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::Stabilize,
        "not armed: {:?}",
        s.autopilot()
            .arm_refusal(core_types::Timestamp::from_micros(s.step_index_us()))
    );
}

/// A thrust hop to `ceiling` (ramp 1.5 s, `hold_s`), measured until it
/// disarms or `seconds` pass.
pub fn hop(e: &Errors, seed: u64, ceiling: f32, hold_s: f32, seconds: f32) -> Metrics {
    let mut s = sim(seed, e, false);
    arm_by_command(&mut s);
    motors_running(&mut s, e);
    s.send_command(Command::ThrustHop {
        ceiling,
        ramp_s: 1.5,
        hold_s,
    });
    let mut m = Meter::new();
    run(&mut s, seconds, |_, r| m.step(r));
    m.m
}

/// `NAV_TAKEOFF` to `alt_m` (AltHold), measured for `seconds`.
pub fn commanded(e: &Errors, seed: u64, alt_m: f32, seconds: f32) -> Metrics {
    let mut s = sim(seed, e, false);
    arm_by_command(&mut s);
    motors_running(&mut s, e);
    s.send_command(Command::Takeoff { alt_m });
    let mut m = Meter::new();
    run(&mut s, seconds, |_, r| m.step(r));
    m.m
}

/// A pilot in Stabilize: throttle from the bottom to `stick` (1000..2000
/// µs) over 1.5 s, held, sticks centred; measured for `seconds`.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss,
    reason = "stick values in 1000..2000"
)]
pub fn pilot(e: &Errors, seed: u64, stick: u16, seconds: f32) -> Metrics {
    const MID: u16 = 1500;
    let mut s = sim(seed, e, true);
    s.set_rc(Some([MID, MID, 1000, MID]));
    run(&mut s, 5.0, |_, _| {});
    s.send_command(Command::Arm);
    run(&mut s, 0.1, |_, _| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "not armed");
    motors_running(&mut s, e);
    let mut m = Meter::new();
    let mut k = 0u32;
    run(&mut s, seconds, |s, r| {
        k += 1;
        let x = (k as f32 / (1.5 * RATE_HZ)).min(1.0);
        let thr = 1000.0 + x * (f32::from(stick) - 1000.0);
        s.set_rc(Some([MID, MID, thr as u16, MID]));
        m.step(r);
    });
    m.m
}

/// Held on the ground at 90 % of the model's hover thrust for 4 s (a hop
/// whose ceiling is that thrust, on a tilted floor, every error present):
/// the commanded roll/pitch moment and the motor spread after 1 s and at
/// the end, and whether the vehicle left the ground.
#[allow(clippy::cast_precision_loss, reason = "step counts")]
pub fn held_at_90_percent(e: &Errors, seed: u64) -> (f32, f32, f32, f32, bool) {
    let mut s = sim(seed, e, false);
    arm_by_command(&mut s);
    motors_running(&mut s, e);
    // Every motor at sqrt(0.9) of the hover command when level: the
    // collective is 90 % of the model's hover thrust.
    let hover_cmd = e.hover_cmd();
    s.send_command(Command::ThrustHop {
        ceiling: hover_cmd * libm::sqrtf(0.9),
        ramp_s: 0.5,
        hold_s: 4.5,
    });
    let (mut m1, mut sp1, mut m_end, mut sp_end, mut left) =
        (0.0f32, 0.0f32, 0.0f32, 0.0f32, false);
    let mut k = 0u32;
    run(&mut s, 5.0, |_, r| {
        k += 1;
        left |= !r.truth.on_ground;
        let t = r.outputs.demanded_wrench.torque_nm;
        let mm = libm::sqrtf(t.x * t.x + t.y * t.y);
        let mot = &r.outputs.actuators.motors[..4];
        let sp = mot.iter().copied().fold(f32::MIN, f32::max)
            - mot.iter().copied().fold(f32::MAX, f32::min);
        let t_s = k as f32 / RATE_HZ;
        if (1.0..1.5).contains(&t_s) {
            m1 = m1.max(mm);
            sp1 = sp1.max(sp);
        }
        if (4.4..4.9).contains(&t_s) {
            m_end = m_end.max(mm);
            sp_end = sp_end.max(sp);
        }
    });
    (m1, sp1, m_end, sp_end, left)
}

/// The take-off table of ADR-0030: hop, commanded take-off and a pilot's
/// take-off on each class, defaults only told to the core; the nano also
/// with every bench error. The pilot's stick and the hop's ceiling are
/// three points of the motor range over the plant's hover command.
#[test]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "stick values in 1000..2000"
)]
fn level_takeoff_numbers() {
    for (name, e) in [
        ("nano, no errors", Errors::NONE),
        ("nano, bench errors", Errors::BENCH),
        (
            "5-inch, no errors",
            Errors::none_on(QuadParams::quad_5inch()),
        ),
        (
            "2 kg, no errors",
            Errors::none_on(QuadParams::quad_x_2kg_realistic()),
        ),
    ] {
        let h = e.hover_cmd();
        for seed in [3, 4] {
            println!("[{name}, seed {seed}, hover command {h:.3}]");
            println!("  hop +0.02 / 0.5 s: {}", hop(&e, seed, h + 0.02, 0.5, 4.0));
            println!("  hop +0.05 / 0.3 s: {}", hop(&e, seed, h + 0.05, 0.3, 4.0));
            println!("  commanded 0.3 m:   {}", commanded(&e, seed, 0.3, 8.0));
            let stick = (1000.0 + 1000.0 * (h + 0.03)) as u16;
            println!("  pilot {stick} us:     {}", pilot(&e, seed, stick, 4.0));
            let (m1, s1, me, se, left) = held_at_90_percent(&e, seed);
            println!(
                "  held at 90 %: torque {m1:.3} -> {me:.3}, spread {s1:.3} -> {se:.3}, left the ground {left}"
            );
        }
    }
}

#[test]
fn level_takeoff_sensitivity() {
    let n = Errors::NONE;
    let b = Errors::BENCH;
    let cases = [
        (
            "thrust mismatch",
            Errors {
                thrust_scale: b.thrust_scale,
                ..n
            },
        ),
        (
            "cg offset",
            Errors {
                cg_offset_m: b.cg_offset_m,
                ..n
            },
        ),
        (
            "floor tilt",
            Errors {
                floor_deg: b.floor_deg,
                ..n
            },
        ),
        (
            "accel offset",
            Errors {
                accel_offset_mps2: b.accel_offset_mps2,
                ..n
            },
        ),
        (
            "noise",
            Errors {
                gyro_noise_rps: b.gyro_noise_rps,
                accel_noise_mps2: b.accel_noise_mps2,
                ..n
            },
        ),
        (
            "yaw moment + floor yaw",
            Errors {
                yaw_per_thrust_m: b.yaw_per_thrust_m,
                yaw_friction_nms: b.yaw_friction_nms,
                ..n
            },
        ),
        (
            "slow motors",
            Errors {
                motor_tau_s: b.motor_tau_s,
                ..n
            },
        ),
    ];
    for (name, e) in cases {
        println!("{name}: hop {}", hop(&e, 3, 0.72, 0.5, 4.0));
        println!("{name}: cmd {}", commanded(&e, 3, 0.3, 4.0));
    }
}

/// A commanded take-off to 1 m and 6 s of hover on `quad` with only the
/// defaults told to the core: the largest tilt after the take-off, the
/// body-rate rms in the hover (deg/s) and the height error at the end.
#[allow(
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "step counts"
)]
pub fn class_hover(quad: QuadParams, rate_hz: f32, seed: u64) -> (f32, f32, f32, f32) {
    let p = table(false);
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        rate_hz,
        quad,
        gust: GustConfig {
            sigma_mps: 0.2,
            tau_s: 1.0,
        },
        params: Some(p),
        ..SimConfig::default()
    });
    s.sensors_mut().gnss.cfg.common.enabled = false;
    s.sensors_mut().mag.cfg.common.enabled = false;
    arm_by_command(&mut s);
    s.send_command(Command::Takeoff { alt_m: 1.0 });
    let (mut tilt, mut rr, mut n, mut err) = (0.0f32, 0.0f32, 0u32, 0.0f32);
    let steps = (8.0 * rate_hz) as u32;
    for k in 0..steps {
        let r = s.step();
        if k as f32 > 2.0 * rate_hz {
            tilt = tilt.max(tilt_deg(&r.truth));
            let w = r.truth.omega_body_rps;
            rr += w.x * w.x + w.y * w.y + w.z * w.z;
            n += 1;
            err = (r.truth.altitude_m() - 1.0).abs();
        }
    }
    let hover = s.autopilot().hover_thrust();
    (
        tilt,
        libm::sqrtf(rr / n.max(1) as f32).to_degrees(),
        err,
        hover,
    )
}

#[test]
fn class_hover_numbers() {
    for (name, q, hz) in [
        ("nano", QuadParams::quad_nano(), 500.0),
        ("5-inch", QuadParams::quad_5inch(), 1000.0),
        ("2 kg", QuadParams::quad_x_2kg(), 1000.0),
    ] {
        let (t, r, e, h) = class_hover(q, hz, 5);
        println!(
            "{name}: tilt max {t:.2} deg, rate rms {r:.2} deg/s, height error {e:.3} m, hover learned {h:.3}"
        );
    }
}
