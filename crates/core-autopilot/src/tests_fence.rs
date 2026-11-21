// SPDX-License-Identifier: GPL-3.0-or-later
//! The fence without a position, its memory, the estimator reset carried
//! into the setpoints and the stick nudge during a forced action
//! (ADR-0035 amendment, review items F1, F3, F4, F5), at the `step()`
//! contract and on the setpoint paths. The flights are in the SITL
//! scenarios (`scenarios/position/*.toml`).

use super::*;
use core_estimator::Report;
use core_types::{GeofenceConfig, ImuSample, ParamId, ParamValue, RcInput, SensorId};

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn gcs(command: Command) -> StampedCommand {
    StampedCommand {
        t: Timestamp::ZERO,
        source: CommandSource::GroundStation,
        command,
    }
}

fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
    o.events.iter().map(|(_, e)| e)
}

/// The ground station supervises (`RC_NEED` 0), so arming needs no
/// transmitter; `ARM_POS_REQ` as given.
fn ap(strict: bool) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .unwrap();
    a.params
        .set(
            &ParamId::from_name("ARM_POS_REQ"),
            ParamValue::I32(i32::from(strict)),
            false,
        )
        .unwrap();
    a
}

/// One still step at `k` ms: IMU, compass, barometer every 20 ms, GNSS at
/// 10 Hz when `gnss`, a heartbeat, the transmitter with its sticks centred
/// and the throttle low, `commands`.
fn step(a: &mut Autopilot, k: u64, gnss: bool, commands: &[StampedCommand]) -> Outputs {
    let ts = t(k * 1000);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [core_types::MagSample {
        t: ts,
        id: SensorId(0),
        field_gauss: Vec3::new(0.26, 0.0, 0.37),
    }];
    let baro = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 92_000.0,
        temp_c: 25.0,
    }];
    let fix = [core_types::GnssFix {
        t: ts,
        id: SensorId(0),
        fix_type: core_types::GnssFixType::Fix3d,
        lat_1e7: 399_334_000,
        lon_1e7: 328_597_000,
        alt_mm: 938_000,
        vel_ned_mps: Vec3::ZERO,
        h_acc_m: 0.5,
        v_acc_m: 0.8,
        s_acc_mps: 0.1,
        satellites: 14,
        utc_us: 0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &imu,
            mag: &mag,
            baro: if k.is_multiple_of(20) { &baro } else { &[] },
            gnss: if gnss && k.is_multiple_of(100) {
                &fix
            } else {
                &[]
            },
            commands,
            gcs_heartbeat: true,
            rc: Some(rc_thr(1500, 1500, 1000)),
            ..Inputs::empty()
        },
    )
}

/// Runs still for `n` steps from `k0`; the last output.
fn run(a: &mut Autopilot, k0: u64, n: u64, gnss: bool) -> Outputs {
    let mut last = Outputs::default();
    for k in k0..k0 + n {
        last = step(a, k, gnss, &[]);
    }
    last
}

fn rc_thr(roll_us: u16, pitch_us: u16, throttle_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[roll_us, pitch_us, throttle_us, 1500]);
    r.channel_count = 4;
    r
}

fn rc(roll_us: u16, pitch_us: u16) -> RcInput {
    rc_thr(roll_us, pitch_us, 1500)
}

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
    assert!(a.home_ne.is_none());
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
    a.home_alt_m -= 125.0;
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
fn a_position_that_arrives_in_the_air_becomes_home_and_says_so() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 3000, false);
    let _ = step(&mut a, 3000, false, &[gcs(Command::Arm)]);
    a.landed = false;
    let ground = a.home_alt_m;
    let mut said = 0;
    for k in 3001..7000 {
        let o = step(&mut a, k, true, &[]);
        said += events(&o).filter(|e| *e == Event::HomeSetInAir).count();
    }
    assert_eq!(said, 1);
    assert!(a.home_ne.is_some());
    // The vertical reference stays the arming point: the ceiling does not
    // move up with an in-air home.
    assert_eq!(a.home_alt_m, ground);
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
    assert!(a.home_ne.is_some());
}

/// Armed with a position, in the air.
fn flying() -> Autopilot {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 3000, true);
    let o = step(&mut a, 3000, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    a.landed = false;
    a
}

#[test]
fn a_position_reset_moves_the_held_point_with_the_estimate_not_home() {
    let mut a = flying();
    a.rc = Some(rc(1500, 1500));
    a.rc_t = Some(t(3_000_000));
    a.mode = FlightMode::PositionHold;
    a.pos_sp_ne = [2.0, 3.0];
    a.alt_sp = 10.0;
    a.yaw_sp = 3.0;
    let home = a.home_ne;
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
    assert_eq!(a.home_ne, home, "home is a place: it stays");
    // Return's cruise flies to home: its target is a place too.
    a.mode = FlightMode::ReturnToLaunch;
    a.rtl_phase = RtlPhase::Return;
    a.pos_sp_ne = [0.0, 0.0];
    a.alt_sp = 20.0;
    a.follow_estimator_reset(&rep);
    assert_eq!(a.pos_sp_ne, [0.0, 0.0]);
    assert_eq!(a.alt_sp, 20.0);
    // Its climb holds where it was: that point moves.
    a.rtl_phase = RtlPhase::Climb;
    a.follow_estimator_reset(&rep);
    assert_eq!(a.pos_sp_ne, [10.0, -4.0]);
    // A NaN delta changes nothing.
    a.follow_estimator_reset(&Report {
        pos_reset_ned_m: Some(Vec3::new(f32::NAN, 0.0, 0.0)),
        ..Report::default()
    });
    assert_eq!(a.pos_sp_ne, [10.0, -4.0]);
}

/// A forced fence landing 40 m north of home, hovering still there.
fn forced_landing(roll_us: u16, pitch_us: u16) -> (Autopilot, core_types::State) {
    let mut a = flying();
    a.rc = Some(rc(roll_us, pitch_us));
    a.rc_t = Some(t(3_000_000));
    a.fence_forced = true;
    a.enter_failsafe(t(3_000_000), false, &mut EventQueue::default());
    a.home_ne = Some([0.0, 0.0]);
    a.fence_input = FenceInput {
        home_set: true,
        horizontal_valid: true,
        vertical_valid: true,
        offset_ne_m: [40.0, 0.0],
        height_m: 8.0,
    };
    let st = core_types::State {
        pos_ned_m: Vec3::new(40.0, 0.0, -8.0),
        att: core_types::Quat::IDENTITY,
        ..Default::default()
    };
    (a, st)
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
    // Sideways: it tilts east.
    let (mut a, st) = forced_landing(1900, 1500);
    let sp = a.position_attitude_setpoint(&st, 0.001, true);
    assert!(sp.att.to_euler().x > 0.01, "sideways stick moves it");
    // Inward (pitch back, south toward home): it tilts back.
    let (mut a, st) = forced_landing(1500, 1100);
    let sp = a.position_attitude_setpoint(&st, 0.001, true);
    assert!(sp.att.to_euler().y > 0.01, "inward stick moves it");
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
    a.rtl_phase = RtlPhase::Return;
    a.pos_sp_ne = [0.0, 0.0];
    assert!(a.return_nudge(t(3_000_000)));
    let _ = a.position_attitude_setpoint(&st, 0.001, true);
    // The target stays home: released, it goes home.
    assert_eq!(a.pos_sp_ne, [0.0, 0.0]);
    assert!(!a.brake_to_stop);
    // Not forced: no nudge before the descent, a nudge in it.
    a.fence_forced = false;
    assert!(!a.return_nudge(t(3_000_000)));
    a.rtl_phase = RtlPhase::Descend;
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
    a.home_ne = Some([-400.0, 0.0]);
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
    // No GNSS for 2 s: the estimate's horizontal position goes invalid.
    for _ in 0..2000 {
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
    a.home_ne = Some([0.0, 0.0]);
    for _ in 0..500 {
        k += 1;
        let o = step(&mut a, k, true, &[]);
        count(&mut a, &o);
    }
    assert_eq!(breaches, 1);
    assert_eq!(restored, 1);
    assert!(!a.fence_forced);
}
