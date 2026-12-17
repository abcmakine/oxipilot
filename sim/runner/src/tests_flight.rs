// SPDX-License-Identifier: BSD-3-Clause
//! Closed-loop flight tests: estimation + PX4's rate loop (ADR-0030) + allocation, against the true state
//! (ground truth).
//!
//! RC order is AETR, µs: `[roll, pitch, throttle, yaw]`. 1408 µs throttle ≈ hover
//! (2 kg, 4×12 N): `0.408 × 48 N ≈ 19.6 N`.

use super::*;
use core_types::{Event, FlightMode, RejectReason};
use sim_physics::V3;

#[path = "tests_althold.rs"]
mod althold;
#[path = "tests_disturbance.rs"]
mod disturbance;
#[path = "tests_gnss_loss.rs"]
mod gnss_loss;
#[path = "tests_land.rs"]
mod land;
#[path = "tests_poshold.rs"]
mod poshold;
#[path = "tests_return_home.rs"]
mod return_home;
#[path = "tests_stabilize.rs"]
mod stabilize;
#[path = "tests_thrust.rs"]
mod thrust;
#[path = "tests_vehicles.rs"]
mod vehicles;

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;
const THROTTLE_HOVER: u16 = 1639;
const THROTTLE_CLIMB: u16 = 1693;

fn sim(seed: u64) -> Sim {
    Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        ..SimConfig::default()
    })
}

/// Sets a 10 m Return altitude for a test whose question is not the
/// Return's height (DL82: the script sets the value it needs and says
/// why): its 60 s window is sized for a short Return. The Return from
/// PX4's 60 m is `rtl_command_climbs_returns_home_lands_and_disarms`.
fn short_return(s: &mut Sim) {
    s.set_param(
        core_types::ParamId::from_name("RTL_RETURN_ALT"),
        core_types::ParamValue::F32(10.0),
    );
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations are small and positive"
)]
fn run_for(s: &mut Sim, seconds: f32, mut each_step: impl FnMut(&StepRecord)) {
    let n = (seconds * 1000.0) as usize;
    for _ in 0..n {
        let r = s.step();
        each_step(&r);
    }
}

/// Angle of the body z axis from vertical, degrees.
fn tilt_deg(b: &BodyState) -> f32 {
    let z = b.att.rotate(V3::new(0.0, 0.0, 1.0)).z.clamp(-1.0, 1.0);
    libm::acosf(z).to_degrees()
}

/// Heading of the body x axis in the horizontal plane, degrees.
fn yaw_deg(b: &BodyState) -> f32 {
    let x = b.att.rotate(V3::new(1.0, 0.0, 0.0));
    libm::atan2f(x.y, x.x).to_degrees()
}

/// Roll for small pitch, degrees (world z component of the body y axis).
fn roll_deg(b: &BodyState) -> f32 {
    libm::asinf(b.att.rotate(V3::new(0.0, 1.0, 0.0)).z.clamp(-1.0, 1.0)).to_degrees()
}

/// The estimate converges on the ground, the vehicle arms and climbs to `alt_m`.
fn take_off(s: &mut Sim, alt_m: f32) {
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "did not arm");
    s.set_rc(Some([MID, MID, THROTTLE_CLIMB, MID]));
    let mut step_count = 0;
    while s.truth().altitude_m() < alt_m {
        let _ = s.step();
        step_count += 1;
        assert!(step_count < 20_000, "did not reach {alt_m} m in 20 s");
    }
    s.set_rc(Some([MID, MID, THROTTLE_HOVER, MID]));
}

/// A vehicle degraded relative to the nominal one: +20% mass, +30% inertia, -15% thrust,
/// +50% motor lag.
fn degraded_vehicle() -> sim_vehicles::QuadParams {
    let n = sim_vehicles::QuadParams::quad_x_2kg();
    sim_vehicles::QuadParams {
        mass_kg: n.mass_kg * 1.2,
        inertia_kgm2: n.inertia_kgm2 * 1.3,
        max_thrust_n: n.max_thrust_n * 0.85,
        motor_tau_s: n.motor_tau_s * 1.5,
        ..n
    }
}

fn sim_with(seed: u64, quad: sim_vehicles::QuadParams, wind: V3, gust: GustConfig) -> Sim {
    let d = SimConfig::default();
    Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        quad,
        env: sim_physics::Environment {
            wind_ned_mps: wind,
            ..d.env
        },
        gust,
        ..d
    })
}

/// Take-off straight from the ground in AltHold (the integrator closes the throttle offset).
fn althold_take_off(s: &mut Sim, alt_m: f32) {
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(s, 0.3, |_| {});
    s.send_command(Command::SetMode(FlightMode::AltHold));
    run_for(s, 0.1, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::AltHold,
        "could not select AltHold"
    );
    s.set_rc(Some([MID, MID, 1900, MID]));
    let mut step_count = 0;
    while s.truth().altitude_m() < alt_m {
        let _ = s.step();
        step_count += 1;
        assert!(step_count < 20_000, "did not reach {alt_m} m in 20 s");
    }
    s.set_rc(Some([MID, MID, MID, MID]));
}

/// The largest altitude deviation and tilt in AltHold over `duration_s` (excluding the first
/// 4 s of settling).
fn measure_hold(s: &mut Sim, duration_s: f32) -> (f32, f32) {
    run_for(s, 4.0, |_| {});
    let target = s.truth().altitude_m();
    let (mut dev, mut tilt): (f32, f32) = (0.0, 0.0);
    run_for(s, duration_s, |r| {
        dev = dev.max((r.truth.altitude_m() - target).abs());
        tilt = tilt.max(tilt_deg(&r.truth));
    });
    (dev, tilt)
}

/// A nominal vehicle with realistic drag (0.5 N/(m/s); the default 0.1 makes wind
/// almost ineffective).
fn draggy_vehicle() -> sim_vehicles::QuadParams {
    sim_vehicles::QuadParams {
        drag_ns_per_m: 0.5,
        ..sim_vehicles::QuadParams::quad_x_2kg()
    }
}

/// 8 m/s mean wind + σ = 3 m/s gusts.
const STRONG_GUSTS: GustConfig = GustConfig {
    sigma_mps: 3.0,
    tau_s: 2.0,
};

/// True horizontal position `[north, east]`, m.
fn horizontal_pos(b: &BodyState) -> [f32; 2] {
    [b.pos_ned_m.x, b.pos_ned_m.y]
}

fn distance(a: [f32; 2], b: [f32; 2]) -> f32 {
    libm::sqrtf((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]))
}

/// Takes off in AltHold and switches to PositionHold.
fn poshold_take_off(s: &mut Sim, alt_m: f32) {
    althold_take_off(s, alt_m);
    run_for(s, 1.0, |_| {});
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    run_for(s, 0.1, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::PositionHold,
        "could not select PositionHold"
    );
}

/// The largest horizontal deviation from the reference point over `duration_s`
/// (excluding the first `settle_s`).
fn horizontal_dev(s: &mut Sim, settle_s: f32, duration_s: f32) -> f32 {
    run_for(s, settle_s, |_| {});
    let ref_ = horizontal_pos(s.truth());
    let mut max_tilt_err: f32 = 0.0;
    run_for(s, duration_s, |r| {
        max_tilt_err = max_tilt_err.max(distance(horizontal_pos(&r.truth), ref_))
    });
    max_tilt_err
}

/// Angle between the estimated and the true tilt (gravity direction), degrees.
fn tilt_error_deg(s: &Sim) -> f32 {
    use core_math::QuatExt;
    let t = core_types::Timestamp::ZERO;
    let est = s.autopilot().estimator().state(t).att;
    let tr = s.truth().att;
    let tr = core_types::Quat::new(tr.w, tr.x, tr.y, tr.z);
    let z = core_types::Vec3::new(0.0, 0.0, 1.0);
    let a = est.rotate(z);
    let b = tr.rotate(z);
    let c = (a.x * b.x + a.y * b.y + a.z * b.z).clamp(-1.0, 1.0);
    libm::acosf(c).to_degrees()
}

fn without_gnss(seed: u64) -> Sim {
    let mut s = sim(seed);
    s.sensors_mut().gnss.cfg.common.enabled = false;
    s
}

/// A simulated vehicle of another mass, size and motor thrust; the core
/// is told nothing of it (ADR-0030). Inertia follows mass and arm squared, the
/// rotor's angular momentum the size to the power 1.3 (the 5-inch and
/// 10-inch anchors of `core_vehicle::MultirotorParams::rotor_momentum_nms`).
fn other_vehicle(mass_kg: f32, arm_m: f32, max_thrust_n: f32) -> QuadParams {
    let r = QuadParams::quad_x_2kg();
    let k = (mass_kg / r.mass_kg) * (arm_m / r.arm_m) * (arm_m / r.arm_m);
    QuadParams {
        mass_kg,
        arm_m,
        max_thrust_n,
        inertia_kgm2: V3::new(0.02 * k, 0.02 * k, 0.04 * k),
        yaw_moment_per_thrust_m: r.yaw_moment_per_thrust_m * arm_m / r.arm_m,
        rotor_inertia_kgm2: r.rotor_inertia_kgm2 * (arm_m / r.arm_m).powf(1.3),
        ..r
    }
}

/// The defaults, and what a user must set where the base values do not
/// hold (ADR-0030, the tuning page): `THR_HOVER` where the vehicle's hover
/// command is outside what PX4's estimator learns from the default
/// (0.5 +- 0.2), the weak vehicle; half the rate gains on a small, strong
/// quad (arm under 0.15 m), which PX4's defaults set oscillating.
fn table_for(mass: f32, arm: f32, thrust: f32) -> core_autopilot::params::Params {
    let mut p = core_autopilot::params::Params::DEFAULT;
    if arm < 0.15 {
        p = half_gains(p);
    }
    let h = libm::sqrtf(mass * 9.806_65 / (4.0 * thrust));
    if !(0.3..=0.7).contains(&h) {
        p.set(
            &core_types::ParamId::from_name("THR_HOVER"),
            core_types::ParamValue::F32(h),
            false,
        )
        .expect("THR_HOVER");
    }
    p
}

/// `p` with PX4's default rate gains halved.
fn half_gains(mut p: core_autopilot::params::Params) -> core_autopilot::params::Params {
    for (name, v) in [
        ("RATE_RP_P", 0.075),
        ("RATE_RP_I", 0.1),
        ("RATE_RP_D", 0.0015),
        ("RATE_Y_P", 0.1),
        ("RATE_Y_I", 0.05),
    ] {
        p.set(
            &core_types::ParamId::from_name(name),
            core_types::ParamValue::F32(v),
            false,
        )
        .expect(name);
    }
    p
}

/// A pilot in the loop for Stabilize: the throttle stick around `base_us`,
/// asking a climb rate towards `target_m` (at most 0.4 m/s down), as a
/// hand on the stick does.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a stick value in 1000..=2000"
)]
fn pilot_throttle(b: &BodyState, base_us: f32, target_m: f32) -> u16 {
    let v_sp = (1.5 * (target_m - b.altitude_m())).clamp(-0.4, 0.25);
    let up = -b.vel_ned_mps.z;
    (base_us + 100.0 * (v_sp - up)).clamp(1000.0, 2000.0) as u16
}
