// SPDX-License-Identifier: BSD-3-Clause
//! Flight without GNSS and through long GNSS or height losses.

use super::*;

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
