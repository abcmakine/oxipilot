// SPDX-License-Identifier: BSD-3-Clause
//! Closed-loop flight tests: estimation + PX4's rate loop (ADR-0030) + allocation, against the true state
//! (ground truth).
//!
//! RC order is AETR, µs: `[roll, pitch, throttle, yaw]`. 1408 µs throttle ≈ hover
//! (2 kg, 4×12 N): `0.408 × 48 N ≈ 19.6 N`.

use super::*;
use core_types::{Event, FlightMode, RejectReason};
use sim_physics::V3;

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

#[test]
fn stabilize_takes_off_and_stays_level() {
    let mut s = sim(11);
    take_off(&mut s, 3.0);
    let yaw0 = yaw_deg(s.truth());
    let mut max_tilt: f32 = 0.0;
    run_for(&mut s, 10.0, |r| {
        max_tilt = max_tilt.max(tilt_deg(&r.truth))
    });
    assert!(max_tilt < 2.0, "largest tilt {max_tilt:.2}°");
    assert!(
        s.truth().altitude_m() > 1.0,
        "fell: {}",
        s.truth().altitude_m()
    );
    // Yaw stick centred: the yaw rate is damped (Stabilize holds no
    // heading, DL70), so the heading drift in 10 s is small.
    let mut yaw_drift = (yaw_deg(s.truth()) - yaw0).abs();
    if yaw_drift > 180.0 {
        yaw_drift = 360.0 - yaw_drift;
    }
    assert!(yaw_drift < 3.0, "yaw drift {yaw_drift:.2}°");
    assert!(!s.autopilot().mode().is_autonomous());
}

#[test]
fn roll_stick_gives_the_requested_tilt() {
    let mut s = sim(12);
    take_off(&mut s, 3.0);
    // Half stick → 17.5° roll to the right (STAB_TILT_MAX 35°).
    s.set_rc(Some([1750, MID, THROTTLE_HOVER, MID]));
    run_for(&mut s, 1.5, |_| {});
    let roll = roll_deg(s.truth());
    assert!((roll - 17.5).abs() < 1.5, "roll {roll:.2}°");
    // When the stick is released it returns to level.
    s.set_rc(Some([MID, MID, THROTTLE_HOVER, MID]));
    run_for(&mut s, 1.5, |_| {});
    assert!(tilt_deg(s.truth()) < 1.5, "tilt {}", tilt_deg(s.truth()));
}

#[test]
fn tilt_parameter_changed_in_flight_changes_the_stick_response() {
    let mut s = sim(13);
    take_off(&mut s, 3.0);
    s.set_param(
        core_types::ParamId::from_name("STAB_TILT_MAX"),
        core_types::ParamValue::F32(10.0),
    );
    // Half stick: 5 degrees with the new 10 degree maximum (was 15).
    s.set_rc(Some([1750, MID, THROTTLE_HOVER, MID]));
    run_for(&mut s, 1.5, |_| {});
    let roll = roll_deg(s.truth());
    assert!((roll - 5.0).abs() < 1.0, "roll {roll:.2}°");
}

#[test]
fn rc_loss_lands_softly_and_disarms() {
    let mut s = sim(13);
    short_return(&mut s);
    take_off(&mut s, 5.0);
    run_for(&mut s, 1.0, |_| {});
    s.set_rc(None);
    let mut impact = None;
    let mut rc_lost = false;
    run_for(&mut s, 35.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
        rc_lost |= r.outputs.events.iter().any(|(_, e)| e == Event::RcLost);
    });
    assert!(rc_lost, "no RcLost event");
    let v = impact.expect("did not land");
    assert!(v < 1.5, "impact speed {v:.2} m/s");
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::Disarmed,
        "did not disarm on landing"
    );
    assert!(s.vehicle().motor_speeds().iter().all(|m| *m < 0.05));
}

#[test]
fn core_and_simulation_vehicle_models_match() {
    let c = core_vehicle::MultirotorParams::quad_x_2kg();
    let m = sim_vehicles::QuadParams::quad_x_2kg();
    assert_eq!(c.mass_kg, m.mass_kg);
    assert_eq!(
        c.inertia_kgm2.to_array(),
        [m.inertia_kgm2.x, m.inertia_kgm2.y, m.inertia_kgm2.z]
    );
    assert_eq!(c.arm_m, m.arm_m);
    assert_eq!(c.max_thrust_n, m.max_thrust_n);
    assert_eq!(c.yaw_moment_per_thrust_m, m.yaw_moment_per_thrust_m);
    assert_eq!(c.motor_tau_s, m.motor_tau_s);
    assert_eq!(c.drag_ns_per_m, m.drag_ns_per_m);
    // Every frame: same motor positions and spins on both sides, or the
    // simulator flies "right" while the real vehicle reacts the wrong way.
    for f in core_vehicle::Frame::ALL {
        assert_eq!(
            f.geometry(),
            sim_vehicles::frames::geometry(f as u8),
            "{f:?}"
        );
    }
}

/// Takes off in Stabilize and switches to AltHold; the throttle stick centred.
fn althold_hover(s: &mut Sim, alt_m: f32) {
    take_off(s, alt_m);
    s.set_rc(Some([MID, MID, MID, MID]));
    s.send_command(Command::SetMode(FlightMode::AltHold));
    run_for(s, 0.1, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::AltHold,
        "could not select AltHold"
    );
}

#[test]
fn althold_holds_altitude() {
    let mut s = sim(14);
    althold_hover(&mut s, 3.0);
    // Let the climb rate carried over from Stabilize die out.
    run_for(&mut s, 4.0, |_| {});
    let target = s.truth().altitude_m();
    let mut max_dev: f32 = 0.0;
    run_for(&mut s, 10.0, |r| {
        max_dev = max_dev.max((r.truth.altitude_m() - target).abs());
    });
    assert!(max_dev < 0.3, "altitude deviation {max_dev:.3} m");
    assert!(tilt_deg(s.truth()) < 2.0);
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

#[test]
fn althold_climbs_and_descends_with_the_stick_and_disarms() {
    let mut s = sim(15);
    althold_hover(&mut s, 3.0);
    run_for(&mut s, 3.0, |_| {});
    // Full stick up: 3 m/s climb (ALT_VEL_UP).
    s.set_rc(Some([MID, MID, 2000, MID]));
    run_for(&mut s, 3.0, |_| {});
    let climb = -s.truth().vel_ned_mps.z;
    assert!((climb - 3.0).abs() < 0.4, "climb {climb:.2} m/s");
    // When the stick is released it stops at the current altitude.
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 4.0, |_| {});
    assert!(
        s.truth().vel_ned_mps.z.abs() < 0.2,
        "{:?}",
        s.truth().vel_ned_mps
    );
    // Full stick down: 1.5 m/s descent, touchdown, disarm after 5 s.
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    let mut impact = None;
    run_for(&mut s, 25.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
    });
    let v = impact.expect("did not land");
    assert!(v < 1.9, "impact speed {v:.2} m/s");
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::Disarmed,
        "did not disarm on the ground"
    );
}

#[test]
fn nothing_builds_on_the_ground_at_the_idle_throttle() {
    // PX4's rule (ADR-0030): the rate integrator is frozen while the
    // thrust is at most idle + 1 % (maybe landed); the proportional part
    // answers the tilted sticks and stays as it is.
    let mut s = sim(16);
    // Five seconds at idle are watched: the idle disarm (PX4's 2 s) set
    // to the 5 s this test was written against.
    s.set_param(
        core_types::ParamId::from_name("DISARM_IDLE_T"),
        core_types::ParamValue::F32(5.0),
    );
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Throttle just above the bottom (the command stays at idle); the
    // sticks are tilted to the right.
    s.set_rc(Some([1800, MID, 1060, MID]));
    let (mut first, mut last) = (None, 0.0f32);
    run_for(&mut s, 5.0, |r| {
        let m = r.outputs.demanded_wrench.torque_nm.max_abs();
        first.get_or_insert(m);
        last = m;
    });
    let first = first.unwrap_or(0.0);
    assert!(
        last <= first + 1e-3,
        "torque grew on the ground: {first} -> {last}"
    );
    assert!(s.truth().on_ground);
    assert!(tilt_deg(s.truth()) < 0.5);
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "early disarm");
    // Throttle at the bottom: automatic disarm after 5 s.
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 4.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    run_for(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

// ------------------------------------------------- robustness (F4)
//
// The vehicle and environment in the simulation are degraded on purpose; the core keeps
// knowing the nominal 2 kg X-quad (`Config::sitl`).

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

#[test]
fn althold_holds_under_model_error() {
    let mut s = sim_with(21, degraded_vehicle(), V3::ZERO, GustConfig::default());
    althold_take_off(&mut s, 3.0);
    let (dev, tilt) = measure_hold(&mut s, 10.0);
    assert!(dev < 0.4, "altitude deviation {dev:.3} m");
    assert!(tilt < 3.0, "tilt {tilt:.2}°");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

#[test]
fn roll_stick_works_under_model_error() {
    let mut s = sim_with(22, degraded_vehicle(), V3::ZERO, GustConfig::default());
    althold_take_off(&mut s, 3.0);
    run_for(&mut s, 3.0, |_| {});
    s.set_rc(Some([1750, MID, MID, MID]));
    run_for(&mut s, 2.0, |_| {});
    let roll = roll_deg(s.truth());
    assert!((roll - 17.5).abs() < 2.0, "roll {roll:.2}°");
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

#[test]
fn altitude_and_attitude_stay_bounded_in_strong_gusts() {
    let mut s = sim_with(23, draggy_vehicle(), V3::new(8.0, 2.0, 0.0), STRONG_GUSTS);
    althold_take_off(&mut s, 5.0);
    let (dev, tilt) = measure_hold(&mut s, 20.0);
    assert!(dev < 0.6, "altitude deviation {dev:.3} m");
    assert!(tilt < 5.0, "tilt {tilt:.2}°");
}

#[test]
fn the_rate_loop_keeps_balance_with_one_weak_motor() {
    // The front-right motor has 15% missing thrust (damaged propeller). The core does not know; the rate
    // loop's integrator must take up the difference and compensate.
    let mut q = sim_vehicles::QuadParams::quad_x_2kg();
    q.thrust_scale[0] = 0.85;
    let mut s = sim_with(25, q, V3::ZERO, GustConfig::default());
    althold_take_off(&mut s, 3.0);
    let (dev, tilt) = measure_hold(&mut s, 10.0);
    assert!(tilt < 2.0, "tilt {tilt:.2}°");
    assert!(dev < 0.4, "altitude deviation {dev:.3} m");
}

#[test]
fn degraded_vehicle_lands_on_rc_loss_in_gusts() {
    let gust = STRONG_GUSTS;
    let mut s = sim_with(
        24,
        sim_vehicles::QuadParams {
            drag_ns_per_m: 0.5,
            ..degraded_vehicle()
        },
        V3::new(8.0, 0.0, 0.0),
        gust,
    );
    althold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    s.set_rc(None);
    // Hold → Return (climb to home + 10 m, return home) → landing.
    let mut impact = None;
    run_for(&mut s, 90.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
    });
    let v = impact.expect("did not land");
    assert!(v < 2.0, "impact speed {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn gusts_are_deterministic() {
    let gust = GustConfig {
        sigma_mps: 2.0,
        tau_s: 1.0,
    };
    let mut a = sim_with(5, sim_vehicles::QuadParams::quad_x_2kg(), V3::ZERO, gust);
    let mut b = sim_with(5, sim_vehicles::QuadParams::quad_x_2kg(), V3::ZERO, gust);
    a.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    b.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    for _ in 0..2000 {
        let (ra, rb) = (a.step(), b.step());
        assert_eq!(ra.truth, rb.truth);
    }
}

// ------------------------------------------------- PositionHold (F5)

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

#[test]
fn poshold_holds_position_in_strong_wind_althold_drifts() {
    let wind = V3::new(8.0, 2.0, 0.0);
    let mut s = sim_with(31, draggy_vehicle(), wind, STRONG_GUSTS);
    poshold_take_off(&mut s, 5.0);
    let dev = horizontal_dev(&mut s, 5.0, 20.0);
    assert!(dev < 1.5, "PositionHold horizontal deviation {dev:.2} m");
    // 8 m/s wind × 0.5 N/(m/s) ≈ 4 N: holding needs a steady ~11.5° tilt,
    // more in gusts. The criterion is PositionHold's tilt limit.
    assert!(tilt_deg(s.truth()) < 25.0, "tilt {}", tilt_deg(s.truth()));

    // AltHold under the same conditions: it drifts with the wind (comparison).
    let mut a = sim_with(31, draggy_vehicle(), wind, STRONG_GUSTS);
    althold_take_off(&mut a, 5.0);
    let drift = horizontal_dev(&mut a, 5.0, 20.0);
    assert!(
        drift > 5.0 * dev,
        "AltHold {drift:.2} m, PositionHold {dev:.2} m"
    );
}

#[test]
fn poshold_moves_with_the_stick_and_stops_on_release() {
    let mut s = sim_with(
        32,
        sim_vehicles::QuadParams::quad_x_2kg(),
        V3::ZERO,
        GustConfig::default(),
    );
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    let yaw = yaw_deg(s.truth()).to_radians();
    // Full forward stick: POS_VEL_MAX in the direction the vehicle faces.
    s.set_rc(Some([MID, 2000, MID, MID]));
    run_for(&mut s, 5.0, |_| {});
    let v = s.truth().vel_ned_mps;
    let forward = v.x * libm::cosf(yaw) + v.y * libm::sinf(yaw);
    let v_max = s.autopilot().params().position.vel_max_mps;
    assert!(
        (forward - v_max).abs() < 0.8,
        "forward speed {forward:.2} m/s ({v:?})"
    );
    // On release it stops and holds the new point.
    s.set_rc(Some([MID, MID, MID, MID]));
    let release = horizontal_pos(s.truth());
    let mut settled = None;
    let mut k = 0u32;
    run_for(&mut s, 5.0, |r| {
        k += 1;
        let v = r.truth.vel_ned_mps;
        if libm::sqrtf(v.x * v.x + v.y * v.y) >= 0.3 {
            settled = None;
        } else if settled.is_none() {
            settled = Some((k, distance(horizontal_pos(&r.truth), release)));
        }
    });
    std::println!("stop from {forward:.2} m/s: below 0.3 m/s for good after {settled:?} (ms, m)");
    let v = s.truth().vel_ned_mps;
    assert!(libm::sqrtf(v.x * v.x + v.y * v.y) < 0.3, "{v:?}");
    let dev = horizontal_dev(&mut s, 0.0, 5.0);
    assert!(dev < 0.5, "deviation after stopping {dev:.2} m");
    assert!(
        s.truth().altitude_m() > 4.0,
        "altitude {}",
        s.truth().altitude_m()
    );
}

#[test]
fn poshold_rc_loss_in_wind_returns_home_and_lands() {
    let mut s = sim_with(33, draggy_vehicle(), V3::new(8.0, 0.0, 0.0), STRONG_GUSTS);
    short_return(&mut s);
    let home = horizontal_pos(s.truth());
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 5.0, |_| {});
    s.set_rc(None);
    let mut impact = None;
    let mut landing_point = [0.0; 2];
    run_for(&mut s, 60.0, |r| {
        if let Some(v) = r.impact_speed_mps
            && impact.is_none()
        {
            impact = Some(v);
            landing_point = horizontal_pos(&r.truth);
        }
    });
    let v = impact.expect("did not land");
    assert!(v < 2.0, "impact speed {v:.2} m/s");
    let d = distance(landing_point, home);
    assert!(d < 2.0, "landing point {d:.2} m from home");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn gnss_loss_in_flight_falls_back_to_althold_and_poshold_is_rejected() {
    let mut s = sim(34);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    // When the horizontal position estimate flag drops, it switches to AltHold.
    let mut switched = None;
    run_for(&mut s, 30.0, |r| {
        if switched.is_none() && r.outputs.mode == FlightMode::AltHold {
            switched = Some(r.t_us);
        }
    });
    let switched = switched.expect("did not switch to AltHold on GNSS loss");
    // GNSS timeout + covariance growth: within a few seconds.
    assert!(switched > 0);
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    assert!(
        s.truth().altitude_m() > 3.0,
        "altitude {}",
        s.truth().altitude_m()
    );
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    let mut rejected = false;
    run_for(&mut s, 0.1, |r| {
        rejected |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: core_types::RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(rejected, "no MissingSensorForMode rejection");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

// ------------------------------------------------- flight without GNSS (F6)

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

#[test]
fn without_gnss_attitude_is_valid_and_accurate_on_the_ground() {
    let mut s = without_gnss(41);
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, |_| {});
    let f = s
        .autopilot()
        .estimator()
        .state(core_types::Timestamp::ZERO)
        .flags;
    assert!(f.supports_attitude_control(), "{f:?}");
    assert!(
        !f.horizontal_position_valid && !f.horizontal_velocity_valid,
        "{f:?}"
    );
    let mut max_tilt_err: f32 = 0.0;
    run_for(&mut s, 30.0, |_| {});
    for _ in 0..30 {
        run_for(&mut s, 1.0, |_| {});
        max_tilt_err = max_tilt_err.max(tilt_error_deg(&s));
    }
    assert!(
        max_tilt_err < 1.0,
        "tilt error on the ground {max_tilt_err:.3}°"
    );
}

#[test]
fn without_gnss_arms_flies_althold_and_poshold_is_rejected() {
    let mut s = without_gnss(42);
    althold_take_off(&mut s, 3.0);
    let mut max_err: f32 = 0.0;
    let mut position_flag = false;
    run_for(&mut s, 4.0, |_| {});
    let target = s.truth().altitude_m();
    let mut dev: f32 = 0.0;
    for _ in 0..20 {
        run_for(&mut s, 1.0, |r| {
            dev = dev.max((r.truth.altitude_m() - target).abs());
            position_flag |= r.outputs.state.flags.horizontal_position_valid;
        });
        max_err = max_err.max(tilt_error_deg(&s));
    }
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::AltHold,
        "dropped out of the mode in flight"
    );
    assert!(max_err < 2.0, "tilt error in flight {max_err:.3}°");
    assert!(dev < 0.5, "altitude deviation {dev:.3} m");
    assert!(
        !position_flag,
        "a spurious measurement raised the horizontal position flag"
    );
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    let mut rejected = false;
    run_for(&mut s, 0.1, |r| {
        rejected |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: core_types::RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(rejected);
    // Landing: full stick down, touchdown and disarm.
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    let mut impact = None;
    run_for(&mut s, 15.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            impact.get_or_insert(v);
        }
    });
    assert!(impact.expect("did not land") < 2.0);
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

// ------------------------------------------------- PX4 behaviour parity

#[test]
fn rc_loss_holds_first_and_restores_the_mode_if_rc_returns() {
    let mut s = sim(51);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    let point = horizontal_pos(s.truth());
    let altitude = s.truth().altitude_m();
    s.set_rc(None);
    // Hold: stays in place and at altitude for 4 s.
    let (mut max_horiz, mut max_vert): (f32, f32) = (0.0, 0.0);
    run_for(&mut s, 4.0, |r| {
        max_horiz = max_horiz.max(distance(horizontal_pos(&r.truth), point));
        max_vert = max_vert.max((r.truth.altitude_m() - altitude).abs());
    });
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    assert!(
        max_horiz < 0.5 && max_vert < 0.4,
        "Hold: horizontal {max_horiz:.2} m, vertical {max_vert:.2} m"
    );
    // RC returns during Hold: the previous mode (PositionHold) is restored.
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
}

#[test]
fn rc_loss_returns_home_after_hold_and_the_action_continues_if_rc_returns() {
    let mut s = sim(52);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    let altitude = s.truth().altitude_m();
    s.set_rc(None);
    run_for(&mut s, 7.0, |_| {});
    // Hold (5 s) is over, the action (Return) has started: climbing to the return altitude.
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    assert!(
        s.truth().altitude_m() > altitude + 0.5,
        "did not start climbing"
    );
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 0.5, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::ReturnToLaunch,
        "the action was cancelled"
    );
    // If the operator explicitly selects a mode, they take control (PX4: change the mode from RC/GCS).
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
}

#[test]
fn althold_falls_back_to_stabilize_on_height_loss() {
    // No GNSS (F6): AltHold on the barometer; then the barometer is cut off too.
    let mut s = without_gnss(53);
    althold_take_off(&mut s, 3.0);
    run_for(&mut s, 3.0, |_| {});
    s.sensors_mut().baro.cfg.common.enabled = false;
    let mut switched = false;
    run_for(&mut s, 3.0, |r| {
        switched |= r.outputs.mode == FlightMode::Stabilize
    });
    assert!(switched, "did not switch to Stabilize on height loss");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

#[test]
fn attitude_stays_valid_in_a_long_gnss_loss() {
    let mut s = sim(54);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    let mut invalid = false;
    let mut max_err: f32 = 0.0;
    for _ in 0..120 {
        run_for(&mut s, 1.0, |r| {
            invalid |= !r.outputs.state.flags.supports_attitude_control();
        });
        max_err = max_err.max(tilt_error_deg(&s));
    }
    assert!(
        !invalid,
        "attitude became invalid during a 2-minute GNSS loss"
    );
    // Before drag fusion it was ~8° in 120 s (F7 notes); now ~0.3°.
    assert!(max_err < 1.0, "tilt error {max_err:.2}°");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    assert!(s.truth().altitude_m() > 3.0);
}

#[test]
fn long_gnss_loss_stays_bounded_with_drag_error_and_wind() {
    // The true drag is 5 times what the core knows, plus a 5 m/s wind:
    // drag fusion sees the airspeed and the wrong coefficient.
    let mut s = sim_with(
        55,
        draggy_vehicle(),
        V3::new(5.0, 0.0, 0.0),
        GustConfig::default(),
    );
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    let mut invalid = false;
    let mut max_err: f32 = 0.0;
    for _ in 0..120 {
        run_for(&mut s, 1.0, |r| {
            invalid |= !r.outputs.state.flags.supports_attitude_control();
        });
        max_err = max_err.max(tilt_error_deg(&s));
    }
    assert!(!invalid);
    // 3.3 degrees with PX4's rate loop (ADR-0030), 3.0 was INDI's bound.
    assert!(max_err < 4.0, "tilt error {max_err:.2}°");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

// ------------------------------------------------- Return (RTL)

/// Takes off in PositionHold, moves away from home with the forward stick and stops.
/// Returns: the true home position (the take-off point).
fn move_away(s: &mut Sim, alt_m: f32, duration_s: f32) -> [f32; 2] {
    let home = horizontal_pos(s.truth());
    poshold_take_off(s, alt_m);
    run_for(s, 2.0, |_| {});
    s.set_rc(Some([MID, 2000, MID, MID]));
    run_for(s, duration_s, |_| {});
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(s, 4.0, |_| {});
    assert!(
        distance(horizontal_pos(s.truth()), home) > 10.0,
        "did not move far enough from home"
    );
    home
}

/// Highest altitude during the return, and the position and speed of the first touchdown.
fn watch_return(s: &mut Sim, duration_s: f32) -> (f32, Option<([f32; 2], f32)>) {
    let mut max_alt: f32 = 0.0;
    let mut contact = None;
    run_for(s, duration_s, |r| {
        max_alt = max_alt.max(r.truth.altitude_m());
        if let Some(v) = r.impact_speed_mps {
            contact.get_or_insert((horizontal_pos(&r.truth), v));
        }
    });
    (max_alt, contact)
}

#[test]
fn rtl_command_climbs_returns_home_lands_and_disarms() {
    // PX4's defaults: RTL_RETURN_ALT 60 m, and the landing descends at
    // ALT_VEL_DOWN (1.5 m/s) above LAND_SLOW_ALT (10 m), slowing to
    // FS_DESCENT_VEL (0.7 m/s) at LAND_FINAL_ALT (5 m).
    let mut s = sim(41);
    let home = move_away(&mut s, 5.0, 3.0);
    s.send_command(Command::ReturnToLaunch);
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    let mut max_alt: f32 = 0.0;
    let mut top_s = 0.0;
    let mut touchdown = None;
    let mut fast_dn: f32 = 0.0;
    let mut last_dn: f32 = 0.0;
    let mut k = 0u32;
    while touchdown.is_none() && k < 150_000 {
        let r = s.step();
        #[allow(clippy::cast_precision_loss, reason = "a step count")]
        let t = k as f32 / 1000.0;
        let a = r.truth.altitude_m();
        if a > max_alt {
            max_alt = a;
            top_s = t;
        }
        let dn = r.truth.vel_ned_mps.z;
        if a > 20.0 && a < 50.0 && t > top_s {
            fast_dn = fast_dn.max(dn);
        }
        if a > 1.0 && a < 4.0 {
            last_dn = last_dn.max(dn);
        }
        if let Some(v) = r.impact_speed_mps {
            touchdown = Some((horizontal_pos(&r.truth), v, t));
        }
        k += 1;
    }
    // It started from 5 m: climbed to the return altitude of home + 60 m.
    assert!(max_alt > 59.3, "return altitude {max_alt:.2} m");
    let (spot, v, t) = touchdown.expect("did not land in 150 s");
    // From the top to touchdown: 50 m at 1.5 m/s, the slowing stage and
    // 5 m at 0.7 m/s make 45 s (one rate of 0.7 m/s all the way: 86 s).
    let descent_s = t - top_s;
    std::println!("Return from 60 m: {t:.1} s, descent {descent_s:.1} s");
    assert!(
        (40.0..52.0).contains(&descent_s),
        "descent from {max_alt:.1} m took {descent_s:.1} s"
    );
    assert!(
        (fast_dn - 1.5).abs() < 0.3,
        "upper descent {fast_dn:.2} m/s"
    );
    assert!(last_dn < 0.9, "descent below 4 m {last_dn:.2} m/s");
    assert!(
        distance(spot, home) < 1.5,
        "landed {:.2} m from home",
        distance(spot, home)
    );
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
    run_for(&mut s, 3.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn rtl_from_high_returns_without_descending() {
    let mut s = sim(42);
    let home = move_away(&mut s, 14.0, 3.0);
    let start = s.truth().altitude_m();
    s.send_command(Command::ReturnToLaunch);
    // Altitude must be kept during the horizontal return home.
    let mut min_alt = f32::INFINITY;
    let mut step_count = 0;
    while distance(horizontal_pos(s.truth()), home) > 2.0 {
        let _ = s.step();
        min_alt = min_alt.min(s.truth().altitude_m());
        step_count += 1;
        assert!(step_count < 40_000, "did not return home");
    }
    assert!(
        min_alt > start - 0.8,
        "descended during the return: {start:.2} → {min_alt:.2} m"
    );
}

#[test]
fn rc_loss_holds_then_returns_home() {
    let mut s = sim(43);
    short_return(&mut s);
    let home = move_away(&mut s, 5.0, 3.0);
    let departure = horizontal_pos(s.truth());
    s.set_rc(None);
    // Hold: stays in place for 5 s.
    run_for(&mut s, 4.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    assert!(distance(horizontal_pos(s.truth()), departure) < 0.6);
    run_for(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    let (_, contact) = watch_return(&mut s, 60.0);
    let (spot, v) = contact.expect("did not land");
    assert!(
        distance(spot, home) < 1.5,
        "landed {:.2} m from home",
        distance(spot, home)
    );
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn rtl_is_rejected_without_a_position() {
    let mut s = without_gnss(44);
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    s.send_command(Command::ReturnToLaunch);
    let mut rejected = false;
    run_for(&mut s, 0.1, |r| {
        rejected |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(rejected, "RTL was not rejected without a position");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

/// Lands with `Command::Land` from the current hover: returns the drift
/// from where Land started to the touchdown, and the touchdown speed.
fn land_here(s: &mut Sim) -> (f32, f32) {
    let start = horizontal_pos(s.truth());
    s.send_command(Command::Land);
    run_for(s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Land, "Land not entered");
    let mut contact = None;
    let mut modes_ok = true;
    run_for(s, 30.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            contact.get_or_insert((horizontal_pos(&r.truth), v));
        }
        modes_ok &= matches!(r.outputs.mode, FlightMode::Land | FlightMode::Disarmed);
    });
    assert!(modes_ok, "left Land before the disarm");
    let (spot, v) = contact.expect("did not touch down");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
    (distance(spot, start), v)
}

#[test]
fn land_from_position_hold_descends_in_place_and_disarms() {
    let mut s = sim(61);
    poshold_take_off(&mut s, 6.0);
    run_for(&mut s, 2.0, |_| {});
    let (drift, v) = land_here(&mut s);
    assert!(drift < 1.0, "drifted {drift:.2} m while landing");
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
}

#[test]
fn land_without_a_position_estimate_stays_level_touches_down_and_disarms() {
    // No GNSS: Land holds the attitude level (no position to hold) and
    // still detects the touchdown on the barometer's height.
    let mut s = without_gnss(62);
    take_off(&mut s, 5.0);
    run_for(&mut s, 1.0, |_| {});
    let mut max_tilt: f32 = 0.0;
    let start = horizontal_pos(s.truth());
    s.send_command(Command::Land);
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Land);
    let mut contact = None;
    run_for(&mut s, 30.0, |r| {
        if contact.is_none() {
            max_tilt = max_tilt.max(tilt_deg(&r.truth));
        }
        if let Some(v) = r.impact_speed_mps {
            contact.get_or_insert((horizontal_pos(&r.truth), v));
        }
    });
    let (spot, v) = contact.expect("did not touch down");
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
    assert!(max_tilt < 5.0, "tilt while landing {max_tilt:.2} deg");
    assert!(
        distance(spot, start) < 3.0,
        "drifted {:.2} m",
        distance(spot, start)
    );
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn land_is_refused_on_a_disarmed_vehicle() {
    let mut s = sim(63);
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 3.0, |_| {});
    s.send_command(Command::SetMode(FlightMode::Land));
    let mut refused = false;
    run_for(&mut s, 0.1, |r| {
        refused |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::NotArmed,
            }
        });
    });
    assert!(refused);
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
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

/// The core is told nothing of the vehicle's size, mass or motor thrust
/// (ADR-0030; the frame and the spin only). It learns the hover thrust in
/// flight (PX4's estimator), so a height mode works on all of these. Before
/// the hover thrust was learned and before a touchdown had to survive a
/// thrust ramp, AltHold cut the motors in the air at thrust-to-weight 3.6
/// and ran away to 90 m at 6.5.
#[test]
fn vehicles_the_model_does_not_describe_fly_and_land_in_althold() {
    for (name, mass, arm, thrust, _prop) in [
        ("reference", 2.0f32, 0.25f32, 12.0f32, None),
        ("weak, thrust-to-weight 1.6", 2.0, 0.25, 8.0, None),
        ("strong, thrust-to-weight 4.9", 2.0, 0.25, 24.0, None),
        (
            "5 inch, 0.6 kg, thrust-to-weight 6.1",
            0.6,
            0.11,
            9.0,
            Some(5.0),
        ),
        (
            "3 inch, 0.25 kg, thrust-to-weight 6.5",
            0.25,
            0.065,
            4.0,
            Some(3.0),
        ),
        (
            "heavy, 4 kg, thrust-to-weight 2.0",
            4.0,
            0.35,
            20.0,
            Some(14.0),
        ),
    ] {
        // The defaults only (a table of its own, not the SITL airframe's
        // hover thrust): nothing about the vehicle is told to the core.
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 14,
            quad: other_vehicle(mass, arm, thrust),
            params: Some(table_for(mass, arm, thrust)),
            ..SimConfig::default()
        });
        s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
        run_for(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        run_for(&mut s, 0.5, |_| {});
        s.send_command(Command::SetMode(FlightMode::AltHold));
        // Take off from the ground in AltHold: the worst case, nothing
        // learned yet.
        s.set_rc(Some([MID, MID, 1650, MID]));
        let mut n = 0;
        while s.truth().altitude_m() < 3.0 {
            let _ = s.step();
            n += 1;
            assert!(n < 20_000, "{name}: did not reach 3 m in 20 s");
        }
        s.set_rc(Some([MID, MID, MID, MID]));
        let mut top: f32 = 0.0;
        run_for(&mut s, 4.0, |r| top = top.max(r.truth.altitude_m()));
        assert!(top < 3.5, "{name}: overshoot to {top:.2} m");
        let hold = s.truth().altitude_m();
        assert!(hold > 2.5, "{name}: sank to {hold:.2} m");
        let mut dev: f32 = 0.0;
        run_for(&mut s, 5.0, |r| {
            dev = dev.max((r.truth.altitude_m() - hold).abs())
        });
        assert!(dev < 0.15, "{name}: height wanders {dev:.3} m");
        // What was learned is the vehicle's hover command, within PX4's
        // range of the default 0.5 +- 0.2 (a vehicle outside it stops at
        // the bound: known behaviour of the base values, ADR-0030).
        let truth = libm::sqrtf(mass * 9.806_65 / (4.0 * thrust));
        let want = truth;
        let learned = s.autopilot().hover_thrust();
        assert!(
            (learned - want).abs() < 0.05,
            "{name}: hover {learned:.3}, vehicle {truth:.3}"
        );
        // The attitude loop does not mind the size either.
        s.set_rc(Some([1700, MID, MID, MID]));
        run_for(&mut s, 1.5, |_| {});
        let roll = roll_deg(s.truth()).abs();
        assert!((12.0..15.5).contains(&roll), "{name}: roll {roll:.1} deg");
        s.set_rc(Some([MID, MID, MID, MID]));
        run_for(&mut s, 2.0, |_| {});
        // Down with the stick: lands, and the touchdown does not teach the
        // gain anything (the ground, not the motors, carries the vehicle).
        s.set_rc(Some([MID, MID, 1100, MID]));
        let mut i = 0;
        while s.autopilot().mode() != FlightMode::Disarmed {
            let _ = s.step();
            i += 1;
            assert!(i < 20_000, "{name}: did not land and disarm in 20 s");
        }
        assert!(s.truth().altitude_m() < 0.05, "{name}: disarmed in the air");
        let after = s.autopilot().hover_thrust();
        assert!(
            (after / learned - 1.0).abs() < 0.1,
            "{name}: touchdown moved the hover thrust {learned:.3} -> {after:.3}"
        );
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

/// One firmware, every frame (ADR-0016): the core is told the frame, the
/// simulator flies that geometry. Each takes off in AltHold from the
/// ground, holds height, follows a roll step and lands.
#[test]
fn every_frame_takes_off_holds_height_and_lands() {
    for code in 0..6u8 {
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 21,
            quad: QuadParams {
                frame: code,
                ..QuadParams::quad_x_2kg()
            },
            ..SimConfig::default()
        });
        s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
        run_for(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        run_for(&mut s, 0.5, |_| {});
        s.send_command(Command::SetMode(FlightMode::AltHold));
        s.set_rc(Some([MID, MID, 1650, MID]));
        let mut n = 0;
        while s.truth().altitude_m() < 3.0 {
            let _ = s.step();
            n += 1;
            assert!(n < 20_000, "frame {code}: did not reach 3 m");
        }
        s.set_rc(Some([MID, MID, MID, MID]));
        run_for(&mut s, 4.0, |_| {});
        let hold = s.truth().altitude_m();
        let mut dev: f32 = 0.0;
        let mut tilt: f32 = 0.0;
        run_for(&mut s, 5.0, |r| {
            dev = dev.max((r.truth.altitude_m() - hold).abs());
            tilt = tilt.max(tilt_deg(&r.truth));
        });
        assert!(dev < 0.15, "frame {code}: height wanders {dev:.3} m");
        assert!(tilt < 3.0, "frame {code}: tilt {tilt:.2} deg in hover");
        s.set_rc(Some([1700, MID, MID, MID]));
        run_for(&mut s, 1.5, |_| {});
        let roll = roll_deg(s.truth()).abs();
        assert!((12.0..15.5).contains(&roll), "frame {code}: roll {roll:.1}");
        s.set_rc(Some([MID, MID, 1100, MID]));
        let mut i = 0;
        while s.autopilot().mode() != FlightMode::Disarmed {
            let _ = s.step();
            i += 1;
            assert!(i < 20_000, "frame {code}: did not land");
        }
        assert!(s.truth().altitude_m() < 0.05);
    }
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

/// A small, strong quad (thrust-to-weight 6.5) hovers at about 15 % stick;
/// the core does not know where hover is before it learns the hover
/// thrust (`THR_HOVER`, ADR-0030). Before the hover thrust was learned, a level hover in Stabilize was "wants down and
/// still" and latched `landed` in the air within 300 ms, and a gentle
/// take-off never left `landed` at all: no torque, no hover learning, and
/// the vehicle fell over at 1 m. Manual throttle now needs the stick at the
/// bottom to land, and a climb or a rise to take off.
#[test]
fn stabilize_hover_at_a_low_stick_keeps_torque_and_a_real_landing_is_seen() {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed: 31,
        quad: other_vehicle(0.25, 0.065, 4.0),
        params: Some(table_for(0.25, 0.065, 4.0)),
        ..SimConfig::default()
    });
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Hover stick: the motor command (ADR-0030), sqrt(2.45 N / 16 N).
    let hover_us = 1000.0 + 1000.0 * libm::sqrtf((0.25 * 9.806_65) / 16.0);
    // A gentle take-off (0.25 m/s, below the old 0.3 m/s take-off
    // threshold) to a level hover at 1 m, nothing learned: the stick never
    // reaches `THR_HOVER` (0.5 by default).
    let mut zero_torque = 0;
    let mut tilt: f32 = 0.0;
    let mut low: f32 = f32::MAX;
    for i in 0..8000 {
        let thr = pilot_throttle(s.truth(), hover_us, 1.0);
        s.set_rc(Some([MID, MID, thr, MID]));
        let r = s.step();
        let airborne = r.truth.altitude_m() > 0.05;
        zero_torque +=
            usize::from(airborne && r.outputs.demanded_wrench.torque_nm.max_abs() == 0.0);
        tilt = tilt.max(tilt_deg(&r.truth));
        if i > 2000 {
            low = low.min(r.truth.altitude_m());
        }
    }
    assert_eq!(zero_torque, 0, "landed latched in the air");
    assert!(tilt < 5.0, "tilt {tilt:.1} deg in hover");
    assert!(low > 0.3, "sank to {low:.2} m");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Down gently to the ground, then the stick to the bottom: landed.
    let mut n = 0;
    while !s.truth().on_ground {
        let thr = pilot_throttle(s.truth(), hover_us, -1.0);
        s.set_rc(Some([MID, MID, thr, MID]));
        let _ = s.step();
        n += 1;
        assert!(n < 20_000, "did not come down");
    }
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    let mut landed = false;
    run_for(&mut s, 3.0, |r| {
        landed = r.outputs.demanded_wrench.torque_nm.max_abs() == 0.0;
    });
    assert!(landed, "a real landing was not detected");
    assert!(s.truth().on_ground);
}

/// Stabilize to Manual in the air: the rate loop's integrator keeps its trim
/// (a weak motor needs a steady torque), so the switch gives no step.
#[test]
fn stabilize_to_manual_in_the_air_gives_no_torque_step() {
    let mut q = QuadParams::quad_x_2kg();
    q.thrust_scale[0] = 0.85;
    let mut s = sim_with(32, q, V3::ZERO, GustConfig::default());
    take_off(&mut s, 3.0);
    run_for(&mut s, 3.0, |_| {});
    let mut before = core_types::Vec3::ZERO;
    run_for(&mut s, 0.05, |r| {
        before = r.outputs.demanded_wrench.torque_nm
    });
    // Normalised torque (ADR-0030): the weak motor's trim is the integrator.
    assert!(before.max_abs() > 0.01, "no trim torque: {before:?}");
    s.send_command(Command::SetMode(FlightMode::Manual));
    let mut step: f32 = 0.0;
    run_for(&mut s, 0.05, |r| {
        assert_eq!(r.outputs.mode, FlightMode::Manual);
        step = step.max((r.outputs.demanded_wrench.torque_nm - before).max_abs());
    });
    assert!(
        step < 0.3 * before.max_abs(),
        "torque step {step:.3} N m from {before:?}"
    );
}

/// B5: AltHold take-off to 3 m, 5 s hold, stick down to land and disarm.
/// Returns the highest altitude of the climb-and-hold part and whether the
/// disarm raised `HoverThrustLearned`.
fn hop(s: &mut Sim) -> (f32, Option<f32>) {
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(s, 0.5, |_| {});
    s.send_command(Command::SetMode(FlightMode::AltHold));
    s.set_rc(Some([MID, MID, 1650, MID]));
    let mut top: f32 = 0.0;
    let mut n = 0;
    while s.truth().altitude_m() < 3.0 {
        let r = s.step();
        top = top.max(r.truth.altitude_m());
        n += 1;
        assert!(n < 20_000, "did not reach 3 m in 20 s");
    }
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(s, 5.0, |r| top = top.max(r.truth.altitude_m()));
    s.set_rc(Some([MID, MID, 1100, MID]));
    let mut learned = None;
    let mut i = 0;
    while s.autopilot().mode() != FlightMode::Disarmed {
        let r = s.step();
        for (_, e) in r.outputs.events.iter() {
            if let Event::HoverThrustLearned { hover: gain } = e {
                learned = Some(gain);
            }
        }
        i += 1;
        assert!(i < 20_000, "did not land and disarm in 20 s");
    }
    (top, learned)
}

/// B5: the hover thrust learned in a flight is written to `THR_HOVER` at
/// disarm; an autopilot built from that table (a restart: the board loads
/// the saved table) starts from it instead of the default.
#[test]
fn the_learned_thrust_gain_survives_a_restart() {
    let cfg = SimConfig {
        duration_s: 0.0,
        seed: 15,
        quad: other_vehicle(2.0, 0.25, 24.0),
        params: Some(core_autopilot::params::Params::DEFAULT),
        ..SimConfig::default()
    };
    let mut first = Sim::new(cfg);
    assert_eq!(
        first.autopilot().hover_thrust(),
        core_autopilot::params::THR_HOVER_DEFAULT
    );
    let (top1, learned) = hop(&mut first);
    let gain = first.autopilot().hover_thrust();
    assert_eq!(learned, Some(gain));
    // The vehicle hovers at a command of sqrt(19.6 / 96) = 0.452.
    assert!(
        (gain - 0.452).abs() < 0.03,
        "learned {gain:.3}, vehicle 0.452"
    );
    let saved = *first.autopilot().params();
    assert_eq!(saved.hover.thr_hover, gain);

    let mut second = Sim::new(SimConfig {
        params: Some(saved),
        ..cfg
    });
    assert_eq!(second.autopilot().hover_thrust(), gain);
    let (top2, _) = hop(&mut second);
    println!("climb-and-hold top: first boot {top1:.3} m, after restart {top2:.3} m");
    assert!(top2 < 3.5, "after restart: overshoot to {top2:.2} m");
}

/// The yaw torque's low-pass (DL-new-yawlpf). On the 3-inch vehicle, whose
/// rotor momentum is large against its yaw inertia, a Stabilize hover kept a
/// fast yaw limit cycle, with the motors swinging between idle and full and
/// the vehicle turning at up to 4 rad/s. Filtered, the hover holds its yaw
/// and the motors stay together; a yaw stick still turns the vehicle, and
/// the 2 kg quad as well.
#[test]
fn the_yaw_torque_low_pass_stops_the_small_vehicles_yaw_limit_cycle_and_keeps_the_stick() {
    for (name, mass, arm, thrust) in [("3 inch", 0.25, 0.065, 4.0), ("2 kg", 2.0, 0.25, 12.0)] {
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 31,
            quad: other_vehicle(mass, arm, thrust),
            params: Some(table_for(mass, arm, thrust)),
            ..SimConfig::default()
        });
        s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
        run_for(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        run_for(&mut s, 0.5, |_| {});
        let hover_us = 1000.0 + 1000.0 * libm::sqrtf((mass * 9.806_65) / (4.0 * thrust));
        let mut wz_max: f32 = 0.0;
        let mut spread_max: f32 = 0.0;
        for i in 0..8000 {
            let thr = pilot_throttle(s.truth(), hover_us, 1.0);
            s.set_rc(Some([MID, MID, thr, MID]));
            let r = s.step();
            if i > 3000 {
                wz_max = wz_max.max(r.truth.omega_body_rps.z.abs());
                let m = &r.outputs.actuators.motors[..4];
                let hi = m.iter().fold(0.0f32, |h, v| h.max(*v));
                let lo = m.iter().fold(1.0f32, |l, v| l.min(*v));
                spread_max = spread_max.max(hi - lo);
            }
        }
        assert!(
            wz_max < 0.3,
            "{name}: yaw rate up to {wz_max:.2} rad/s in hover"
        );
        assert!(
            spread_max < 0.3,
            "{name}: motor spread up to {spread_max:.2} in hover"
        );
        // Full yaw stick for 1 s: at least half the stick's 150 deg/s.
        let mut peak: f32 = 0.0;
        for _ in 0..1000 {
            let thr = pilot_throttle(s.truth(), hover_us, 1.0);
            s.set_rc(Some([MID, MID, thr, 2000]));
            let r = s.step();
            peak = peak.max(r.truth.omega_body_rps.z.abs());
        }
        assert!(
            peak > 0.5 * 150.0_f32.to_radians(),
            "{name}: yaw rate {peak:.2} rad/s on the stick"
        );
    }
}
