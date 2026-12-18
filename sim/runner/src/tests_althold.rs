// SPDX-License-Identifier: BSD-3-Clause
//! Altitude hold: hover, hold, climb and descent, nothing building on the ground.

use super::*;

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
