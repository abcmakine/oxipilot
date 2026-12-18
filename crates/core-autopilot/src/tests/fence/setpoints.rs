// SPDX-License-Identifier: BSD-3-Clause
//! The setpoint paths of the fence (review items F3, F4, F5): an
//! estimator reset carried into the held point, the stick nudge during a
//! forced action, and a link dropout outside the fence.

use super::*;

#[test]
fn a_position_reset_moves_the_held_point_with_the_estimate_not_home() {
    let mut a = flying();
    a.rc = Some(rc(1500, 1500));
    a.rc_t = Some(t(3_000_000));
    a.mode = FlightMode::PositionHold;
    a.pos_sp_ne = [2.0, 3.0];
    a.alt_sp = 10.0;
    a.yaw_sp = 3.0;
    let home = a.nav.home_ne;
    let rep = Report {
        pos_reset_ned_m: Some(Vec3::new(10.0, -4.0, -1.0)),
        heading_reset: true,
        heading_delta_rad: 0.5,
        ..Report::default()
    };
    a.follow_estimator_reset(&rep);
    assert_eq!(a.pos_sp_ne, [12.0, -1.0]);
    assert!((a.alt_sp - 11.0).abs() < 1e-6);
    // The heading wraps.
    assert!((a.yaw_sp - wrap_pi(3.5)).abs() < 1e-6);
    assert_eq!(a.nav.home_ne, home, "home is a place: it stays");
    // Return's cruise flies to home: its target is a place too.
    a.mode = FlightMode::ReturnToLaunch;
    a.nav.rtl_phase = RtlPhase::Return;
    a.pos_sp_ne = [0.0, 0.0];
    a.alt_sp = 20.0;
    a.follow_estimator_reset(&rep);
    assert_eq!(a.pos_sp_ne, [0.0, 0.0]);
    assert_eq!(a.alt_sp, 20.0);
    // Its climb holds where it was: that point moves.
    a.nav.rtl_phase = RtlPhase::Climb;
    a.follow_estimator_reset(&rep);
    assert_eq!(a.pos_sp_ne, [10.0, -4.0]);
    // A NaN delta changes nothing.
    a.follow_estimator_reset(&Report {
        pos_reset_ned_m: Some(Vec3::new(f32::NAN, 0.0, 0.0)),
        ..Report::default()
    });
    assert_eq!(a.pos_sp_ne, [10.0, -4.0]);
}

#[test]
fn a_forced_landing_can_be_nudged_sideways_but_not_further_out() {
    // Heading north (yaw 0): pitch forward is outward, roll right is east.
    let (mut a, st) = forced_landing(1500, 1900);
    assert!(a.forced_landing_nudge(t(3_000_000)));
    let sp = a.position_attitude_setpoint(&st, 0.001, true);
    let e = sp.att.to_euler();
    assert!(
        e.y.abs() < 1e-3,
        "outward stick: no tilt toward outside, pitch {}",
        e.y
    );
    assert_eq!(a.pos_sp_ne, [40.0, 0.0], "the point follows the vehicle");
    assert!(a.brake_to_stop, "released, it brakes where it is");
    // Sideways: it tilts east (the stick asks for an acceleration that
    // rises at POS_JERK_MAX, so it is looked at after 0.3 s).
    let (mut a, st) = forced_landing(1900, 1500);
    let sp = nudge_for(&mut a, &st, 300);
    assert!(sp.att.to_euler().x > 0.01, "sideways stick moves it");
    // Inward (pitch back, south toward home): it tilts back.
    let (mut a, st) = forced_landing(1500, 1100);
    let sp = nudge_for(&mut a, &st, 300);
    assert!(sp.att.to_euler().y > 0.01, "inward stick moves it");
}

/// `steps` control steps of 1 ms with the sticks as they are.
fn nudge_for(a: &mut Autopilot, st: &core_types::State, steps: u32) -> AttitudeSetpoint {
    let mut sp = a.position_attitude_setpoint(st, 0.001, true);
    for _ in 1..steps {
        sp = a.position_attitude_setpoint(st, 0.001, true);
    }
    sp
}

#[test]
fn the_nudge_yields_to_a_suspected_touchdown_and_needs_the_transmitter() {
    let (mut a, _) = forced_landing(1900, 1500);
    a.landing_since = Some(t(3_000_000));
    assert!(!a.forced_landing_nudge(t(3_000_000)));
    let (mut a, _) = forced_landing(1900, 1500);
    a.rc_t = None;
    assert!(!a.forced_landing_nudge(t(3_000_000)));
    // Not forced: the failsafe's landing is not nudged.
    let (mut a, _) = forced_landing(1900, 1500);
    a.fence_forced = false;
    assert!(!a.forced_landing_nudge(t(3_000_000)));
}

#[test]
fn return_is_nudged_in_its_descent_and_sideways_only_in_a_forced_cruise() {
    let (mut a, st) = forced_landing(1900, 1900);
    a.mode = FlightMode::ReturnToLaunch;
    a.nav.rtl_phase = RtlPhase::Return;
    a.pos_sp_ne = [0.0, 0.0];
    assert!(a.return_nudge(t(3_000_000)));
    let _ = a.position_attitude_setpoint(&st, 0.001, true);
    // The target stays home: released, it goes home.
    assert_eq!(a.pos_sp_ne, [0.0, 0.0]);
    assert!(!a.brake_to_stop);
    // Not forced: no nudge before the descent, a nudge in it.
    a.fence_forced = false;
    assert!(!a.return_nudge(t(3_000_000)));
    a.nav.rtl_phase = RtlPhase::Descend;
    assert!(a.return_nudge(t(3_000_000)));
    a.landing_since = Some(t(3_000_000));
    assert!(!a.return_nudge(t(3_000_000)));
}

#[test]
fn a_dropout_outside_keeps_the_action_and_restore_still_works() {
    // F4 at the step: the breach memory survives the dropout, so a mode
    // change stays refused, there is no second breach, and back inside the
    // action ends. The plant stands still: the landing it is forced into
    // would be detected at once, so the test keeps it "descending".
    let mut a = flying();
    a.nav.home_ne = Some([-400.0, 0.0]);
    let mut breaches = 0;
    let mut restored = 0;
    let mut k = 3001;
    let mut count = |a: &mut Autopilot, o: &Outputs| {
        a.landing_since = None;
        a.touchdown = 1.0;
        breaches += events(o)
            .filter(|e| matches!(e, Event::GeofenceBreach { .. }))
            .count();
        restored += events(o).filter(|e| *e == Event::GeofenceRestored).count();
    };
    let o = step(&mut a, k, true, &[]);
    count(&mut a, &o);
    assert!(a.fence_forced);
    // No GNSS for 6 s: past the dead reckoning time (ADR-0037, 5 s) the
    // estimate's horizontal position goes invalid.
    for _ in 0..6000 {
        k += 1;
        let o = step(&mut a, k, false, &[]);
        count(&mut a, &o);
        assert!(o.compliance.geofence.is_outside());
    }
    assert!(
        !a.estimator
            .state(t(k * 1000))
            .flags
            .supports_position_control()
    );
    k += 1;
    let o = step(
        &mut a,
        k,
        false,
        &[gcs(Command::SetMode(FlightMode::Stabilize))],
    );
    count(&mut a, &o);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ComplianceDenied
        }));
    // The fix flickers back, still outside: no second breach.
    for _ in 0..1500 {
        k += 1;
        let o = step(&mut a, k, true, &[]);
        count(&mut a, &o);
    }
    assert!(a.fence_forced);
    // Home moved back near: inside, restored once.
    a.nav.home_ne = Some([0.0, 0.0]);
    for _ in 0..500 {
        k += 1;
        let o = step(&mut a, k, true, &[]);
        count(&mut a, &o);
    }
    assert_eq!(breaches, 1);
    assert_eq!(restored, 1);
    assert!(!a.fence_forced);
}
