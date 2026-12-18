// SPDX-License-Identifier: BSD-3-Clause
//! Stabilize: take-off, stick response, RC loss, the core's model against the plant.

use super::*;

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
