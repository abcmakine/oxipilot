// SPDX-License-Identifier: BSD-3-Clause
//! The fence without a position (review item F1): arming without one,
//! `ARM_POS_REQ`, and a position that arrives later.

use super::*;

#[test]
fn a_pilot_without_a_position_arms_is_told_and_keeps_the_ceiling() {
    let mut a = ap(false);
    let o = run(&mut a, 0, 3000, false);
    assert!(o.state.flags.vertical_valid);
    assert!(!o.state.flags.supports_position_control());
    let o = step(&mut a, 3000, false, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    assert!(events(&o).any(|e| e == Event::ArmedWithoutPosition));
    // A position mode still needs a position.
    let o = step(
        &mut a,
        3001,
        false,
        &[gcs(Command::SetMode(FlightMode::PositionHold))],
    );
    assert!(
        events(&o).any(|e| e
            == Event::CommandRejected {
                reason: RejectReason::MissingSensorForMode
            }),
        "{:?}",
        o.events
    );
    // AltHold does not.
    let o = step(
        &mut a,
        3002,
        false,
        &[gcs(Command::SetMode(FlightMode::AltHold))],
    );
    assert_eq!(o.mode, FlightMode::AltHold);
    // The ceiling is the height above the arming point, with no home: a
    // climb is cut under it.
    assert!(a.nav.home_ne.is_none());
    a.landed = false;
    a.fence_input.height_m = 116.5;
    let c = a.compliance.limit_climb(&a.fence_input, 2.5);
    assert!(c < 1.1, "climb under the ceiling {c}");
    // In Stabilize (no climb loop) the vehicle that goes through it
    // breaches it: the forced action, the ceiling zone.
    a.handle_command(
        t(3_003_000),
        &gcs(Command::SetMode(FlightMode::Stabilize)),
        &mut EventQueue::default(),
    );
    a.nav.home_alt_m -= 125.0;
    let o = step(&mut a, 3003, false, &[]);
    assert!(
        events(&o).any(|e| e
            == Event::GeofenceBreach {
                zone: GeofenceConfig::ZONE_CEILING
            }),
        "{:?}",
        o.compliance.geofence
    );
    assert_eq!(o.mode, FlightMode::SafetyOverride);
}

#[test]
fn without_a_compass_a_pilot_arms_and_flies_stabilize_and_althold_but_no_position_mode() {
    // PX4: no heading source aligned the yaw, a position exists: "No
    // heading reference" blocks the position modes and nothing else.
    let mut a = ap(false);
    for k in 0..3000 {
        let _ = step_with(&mut a, k, true, false, &[]);
    }
    let st = a.estimator.state(t(3_000_000));
    assert!(st.flags.horizontal_position_valid && st.flags.vertical_valid);
    assert!(!a.estimator.yaw_aligned() && !st.flags.heading_valid);
    assert_eq!(a.arm_refusal(t(3_000_000)), None);
    let o = step_with(&mut a, 3000, true, false, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    // Home needs a heading too: the pilot is told the fence and Return
    // are off.
    assert!(events(&o).any(|e| e == Event::ArmedWithoutPosition));
    for (k, mode) in [
        (3001, FlightMode::PositionHold),
        (3002, FlightMode::ReturnToLaunch),
    ] {
        let o = step_with(&mut a, k, true, false, &[gcs(Command::SetMode(mode))]);
        assert!(
            events(&o).any(|e| e
                == Event::CommandRejected {
                    reason: RejectReason::MissingSensorForMode
                }),
            "{mode:?}: {:?}",
            o.events
        );
    }
    let o = step_with(
        &mut a,
        3003,
        true,
        false,
        &[gcs(Command::SetMode(FlightMode::AltHold))],
    );
    assert_eq!(o.mode, FlightMode::AltHold);
}

#[test]
fn the_strict_parameter_refuses_to_arm_without_a_position() {
    let mut a = ap(true);
    let _ = run(&mut a, 0, 3000, false);
    assert_eq!(a.arm_refusal(t(3_000_000)), Some(RejectReason::NoPosition));
    let o = step(&mut a, 3000, false, &[gcs(Command::Arm)]);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::NoPosition
        }));
    assert_eq!(o.mode, FlightMode::Disarmed);
    // With a position it arms, and says nothing about one.
    let o = run(&mut a, 3001, 3000, true);
    assert!(o.state.flags.supports_position_control());
    let o = step(&mut a, 6001, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    assert!(!events(&o).any(|e| e == Event::ArmedWithoutPosition));
}

#[test]
fn arm_pos_req_2_arms_without_a_position_and_without_the_warning() {
    // PX4 COM_ARM_WO_GPS 2: "allow arming, no warning".
    let mut a = ap(false);
    a.params
        .set(
            &ParamId::from_name("ARM_POS_REQ"),
            ParamValue::I32(2),
            false,
        )
        .unwrap();
    let o = run(&mut a, 0, 3000, false);
    assert!(!o.state.flags.supports_position_control());
    let o = step(&mut a, 3000, false, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    assert!(!events(&o).any(|e| e == Event::ArmedWithoutPosition));
}

#[test]
fn a_position_that_arrives_in_the_air_becomes_home_and_says_so() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 3000, false);
    let _ = step(&mut a, 3000, false, &[gcs(Command::Arm)]);
    a.landed = false;
    let ground = a.nav.home_alt_m;
    let mut said = 0;
    for k in 3001..7000 {
        let o = step(&mut a, k, true, &[]);
        said += events(&o).filter(|e| *e == Event::HomeSetInAir).count();
    }
    assert_eq!(said, 1);
    assert!(a.nav.home_ne.is_some());
    // The vertical reference stays the arming point: the ceiling does not
    // move up with an in-air home.
    assert_eq!(a.nav.home_alt_m, ground);
}

#[test]
fn a_position_that_arrives_on_the_ground_is_the_take_off_point_quietly() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 3000, false);
    let _ = step(&mut a, 3000, false, &[gcs(Command::Arm)]);
    assert!(a.landed);
    let mut said = 0;
    for k in 3001..7000 {
        let o = step(&mut a, k, true, &[]);
        said += events(&o).filter(|e| *e == Event::HomeSetInAir).count();
    }
    assert_eq!(said, 0);
    assert!(a.nav.home_ne.is_some());
}
