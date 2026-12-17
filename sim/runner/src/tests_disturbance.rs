// SPDX-License-Identifier: BSD-3-Clause
//! Model error, gusts and a weak motor.

use super::*;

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
