// SPDX-License-Identifier: BSD-3-Clause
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
            ParamValue::I32(if strict { 0 } else { 1 }),
            false,
        )
        .unwrap();
    a
}

/// One still step at `k` ms: IMU, compass, barometer every 20 ms, GNSS at
/// 10 Hz when `gnss`, a heartbeat, the transmitter with its sticks centred
/// and the throttle low, `commands`.
fn step(a: &mut Autopilot, k: u64, gnss: bool, commands: &[StampedCommand]) -> Outputs {
    step_with(a, k, gnss, true, commands)
}

/// [`step`], with the compass fitted or not.
fn step_with(
    a: &mut Autopilot,
    k: u64,
    gnss: bool,
    compass: bool,
    commands: &[StampedCommand],
) -> Outputs {
    step_full(a, k, gnss, compass, 1000, None, commands)
}

/// [`step_with`], with the throttle stick at `throttle_us` and a fence
/// plan uploaded in this step when `fence` is given.
fn step_full(
    a: &mut Autopilot,
    k: u64,
    gnss: bool,
    compass: bool,
    throttle_us: u16,
    fence: Option<&[core_types::FenceItem]>,
    commands: &[StampedCommand],
) -> Outputs {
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
            mag: if compass { &mag } else { &[] },
            baro: if k.is_multiple_of(20) { &baro } else { &[] },
            gnss: if gnss && k.is_multiple_of(100) {
                &fix
            } else {
                &[]
            },
            commands,
            fence,
            gcs_heartbeat: true,
            rc: Some(rc_thr(1500, 1500, throttle_us)),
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

/// A forced fence landing 40 m north of home, hovering still there.
fn forced_landing(roll_us: u16, pitch_us: u16) -> (Autopilot, core_types::State) {
    let mut a = flying();
    a.rc = Some(rc(roll_us, pitch_us));
    a.rc_t = Some(t(3_000_000));
    a.fence_forced = true;
    a.enter_failsafe(t(3_000_000), false, &mut EventQueue::default());
    a.nav.home_ne = Some([0.0, 0.0]);
    a.fence_input = FenceInput {
        home_set: true,
        horizontal_valid: true,
        vertical_valid: true,
        offset_ne_m: [40.0, 0.0],
        height_m: 8.0,
        plan: core_compliance::PlanDistance::NoZones,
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

// ---------------------------------------------------------------- D7c (F2)

/// A forced Return 40 m north of home, in its cruise.
fn forced_return() -> Autopilot {
    let mut a = flying();
    a.fence_forced = true;
    a.nav.home_ne = Some([0.0, 0.0]);
    a.enter_return(t(3_000_000), &mut EventQueue::default());
    a.nav.rtl_phase = RtlPhase::Return;
    a
}

fn escalate(a: &mut Autopilot) -> EventQueue {
    let mut q = EventQueue::default();
    a.fence_step = StepResult {
        escalated: Some(0),
        ..StepResult::default()
    };
    a.supervise_fence(t(3_000_000), &mut q);
    q
}

#[test]
fn a_return_that_keeps_going_out_becomes_the_forced_landing_then_a_level_one() {
    let mut a = forced_return();
    let q = escalate(&mut a);
    assert!(q.iter().any(|(_, e)| e
        == Event::GeofenceEscalated {
            zone: 0,
            level: false
        }));
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(!a.fs_hold && a.brake_to_stop && !a.level_landing);
    assert!(a.fence_forced, "mode changes stay refused");
    // Still going out 20 m on: level, never a motor cut.
    let q = escalate(&mut a);
    assert!(q.iter().any(|(_, e)| e
        == Event::GeofenceEscalated {
            zone: 0,
            level: true
        }));
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(a.level_landing);
    // A later escalation keeps it so.
    let _ = escalate(&mut a);
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(a.level_landing);
}

#[test]
fn an_escalation_without_a_forced_action_or_on_the_ground_does_nothing() {
    let mut a = forced_return();
    a.fence_forced = false;
    let q = escalate(&mut a);
    assert_eq!(a.mode, FlightMode::ReturnToLaunch);
    assert!(q.iter().next().is_none());
    let mut a = forced_return();
    a.landed = true;
    let _ = escalate(&mut a);
    assert_eq!(a.mode, FlightMode::ReturnToLaunch);
}

#[test]
fn a_breach_found_during_a_landing_does_not_start_return() {
    // PX4: "if already landing, do not go into Return".
    let mut a = flying();
    a.nav.home_ne = Some([0.0, 0.0]);
    a.enter_failsafe(t(3_000_000), false, &mut EventQueue::default());
    let mut q = EventQueue::default();
    a.fence_step = StepResult {
        breached: Some(0),
        ..StepResult::default()
    };
    a.supervise_fence(t(3_000_000), &mut q);
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(a.fence_forced);
}

#[test]
fn a_breach_after_the_pilot_left_the_battery_action_is_acted_on() {
    let breach = |a: &mut Autopilot| {
        a.fence_step = StepResult {
            breached: Some(0),
            ..StepResult::default()
        };
        a.supervise_fence(t(3_000_000), &mut EventQueue::default());
    };
    // The battery's Return in force: the fence does not replace it.
    let mut a = flying();
    a.nav.home_ne = Some([0.0, 0.0]);
    a.bat_forced = true;
    a.enter_return(t(3_000_000), &mut EventQueue::default());
    breach(&mut a);
    assert_eq!(a.mode, FlightMode::ReturnToLaunch);
    // The pilot took the vehicle back from the battery's action (still
    // Stabilize here): a later breach forces the fence's action.
    let mut a = flying();
    a.nav.home_ne = Some([0.0, 0.0]);
    a.bat_forced = true;
    breach(&mut a);
    assert!(a.fence_forced);
    assert_ne!(a.mode, FlightMode::Stabilize);
}

#[test]
fn a_return_that_gets_no_closer_for_20_seconds_stalls() {
    let mut a = forced_return();
    a.fence_forced = false;
    let mut k = 0u64;
    let mut stalled = false;
    // 30 m from home, not moving: the first check only takes the reference.
    while !stalled {
        k += 1;
        stalled = a
            .nav
            .return_stalled(t(3_000_000 + k * 1_000_000), 30.0, false);
        assert!(k <= 21, "no landing after {k} s");
    }
    assert_eq!(k, 21, "the reference, then 20 bad seconds");
}

#[test]
fn a_gusty_return_that_makes_progress_on_the_whole_does_not_stall() {
    let mut a = forced_return();
    let mut d = 60.0;
    for k in 1..=120u64 {
        // One second 2 m closer, the next 0.5 m further (a gust): 0.75 m/s
        // on the whole, above the fifth of the cruise speed.
        d += if k % 2 == 0 { -2.0 } else { 0.5 };
        assert!(
            !a.nav.return_stalled(t(3_000_000 + k * 1_000_000), d, false),
            "stalled at {k} s, {d} m"
        );
        if d < 2.0 {
            break;
        }
    }
}

#[test]
fn a_climb_that_gains_nothing_for_10_seconds_stalls_and_a_slow_one_does_not() {
    let mut a = forced_return();
    a.nav.rtl_phase = RtlPhase::Climb;
    let n = (1..=20u64)
        .position(|k| {
            a.nav
                .return_stalled(t(3_000_000 + k * 1_000_000), 3.0, true)
        })
        .map(|i| i + 1);
    assert_eq!(n, Some(11));
    let mut a = forced_return();
    a.nav.rtl_phase = RtlPhase::Climb;
    a.nav.restart_return_check(t(3_000_000));
    for k in 1..=40u64 {
        #[allow(clippy::cast_precision_loss, reason = "small counts")]
        let h = 3.0 + 0.3 * k as f32;
        assert!(!a.nav.return_stalled(t(3_000_000 + k * 1_000_000), h, true));
    }
}

#[test]
fn a_stalled_return_lands_where_it_is_and_a_forced_one_in_the_forced_landing() {
    for (climb, forced) in [(true, false), (false, false), (false, true)] {
        let mut a = forced_return();
        a.fence_forced = forced;
        let k = 3500;
        let _ = run(&mut a, 3001, k - 3001, true);
        a.landed = false;
        a.fence_forced = forced;
        a.mode = FlightMode::ReturnToLaunch;
        a.nav.rtl_phase = if climb {
            RtlPhase::Climb
        } else {
            RtlPhase::Return
        };
        a.nav.rtl_bad_s = if climb {
            RTL_CLIMB_STALL_S
        } else {
            RTL_PROGRESS_STALL_S
        };
        // The last check saw it higher (or closer): this one is bad too.
        a.nav.rtl_check_ref = if climb { 100.0 } else { 0.0 };
        a.nav.rtl_check_t = Timestamp::ZERO;
        let mut q = EventQueue::default();
        a.supervise_return(t(k * 1000), &mut q);
        assert!(
            q.iter()
                .any(|(_, e)| e == Event::ReturnStalled { climbing: climb })
        );
        if forced {
            assert_eq!(a.mode, FlightMode::SafetyOverride);
            assert!(a.brake_to_stop && !a.level_landing && a.fence_forced);
        } else {
            assert_eq!(a.mode, FlightMode::Land, "climbing {climb}");
        }
    }
}

/// A fence item `n` m north of the test fix (`step_with`'s position).
fn fence_item(shape: core_types::FenceShape, n_m: f32) -> core_types::FenceItem {
    #[allow(clippy::cast_possible_truncation, reason = "test offsets")]
    let dlat = (n_m / 111_320.0 * 1e7) as i32;
    core_types::FenceItem {
        shape,
        lat_1e7: 399_334_000 + dlat,
        lon_1e7: 328_597_000,
    }
}

#[test]
fn arming_inside_an_exclusion_zone_of_the_fence_plan_is_refused_with_its_reason() {
    extern crate std;
    let mut a = ap(false);
    a.lend_fence_storage(std::boxed::Box::leak(std::boxed::Box::new(
        [core_compliance::FencePoint::EMPTY; 8],
    )));
    let _ = run(&mut a, 0, 3000, true);
    let exclusion = [fence_item(
        core_types::FenceShape::CircleExclusion { radius_m: 15.0 },
        0.0,
    )];
    let _ = a.step(
        t(3_000_000),
        &Inputs {
            fence: Some(&exclusion),
            ..Inputs::empty()
        },
    );
    let o = run(&mut a, 3001, 200, true);
    assert_eq!(
        o.compliance.geofence,
        core_types::GeofenceVerdict::Outside {
            zone: core_compliance::ZONE_PLAN_FIRST
        }
    );
    let o = step(&mut a, 3201, true, &[gcs(Command::Arm)]);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::OutsideFence
        }));
    assert_eq!(o.mode, FlightMode::Disarmed);
    // A plan whose circle is 100 m away, as an exclusion: it arms.
    let away = [fence_item(
        core_types::FenceShape::CircleExclusion { radius_m: 15.0 },
        100.0,
    )];
    let _ = a.step(
        t(3_202_000),
        &Inputs {
            fence: Some(&away),
            ..Inputs::empty()
        },
    );
    let _ = run(&mut a, 3203, 200, true);
    let o = step(&mut a, 3403, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
}

/// Armed on the ground with a position, then a fence plan whose exclusion
/// circle covers the vehicle uploaded: the breach is seen while landed.
/// Returns the autopilot and the next step's index.
fn breached_on_the_ground(action: core_types::FenceAction) -> (Autopilot, u64) {
    extern crate std;
    let mut config = Config::sitl();
    config.compliance.geofence.action = action;
    let mut a = Autopilot::new(config);
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .unwrap();
    a.lend_fence_storage(std::boxed::Box::leak(std::boxed::Box::new(
        [core_compliance::FencePoint::EMPTY; 8],
    )));
    let _ = run(&mut a, 0, 3000, true);
    let o = step(&mut a, 3000, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    let exclusion = [fence_item(
        core_types::FenceShape::CircleExclusion { radius_m: 15.0 },
        0.0,
    )];
    let o = step_full(&mut a, 3001, true, true, 1000, Some(&exclusion), &[]);
    let mut breaches = events(&o)
        .filter(|e| matches!(e, Event::GeofenceBreach { .. }))
        .count();
    for k in 3002..3050 {
        let o = step(&mut a, k, true, &[]);
        breaches += events(&o)
            .filter(|e| matches!(e, Event::GeofenceBreach { .. }))
            .count();
        assert!(o.compliance.geofence.is_outside());
    }
    assert_eq!(breaches, 1, "the breach is an edge");
    // On the ground: the event only.
    assert!(a.landed);
    assert_eq!(a.mode, FlightMode::Stabilize);
    assert!(!a.fence_forced);
    (a, 3050)
}

#[test]
fn a_breach_first_seen_on_the_ground_is_acted_on_at_take_off() {
    let (mut a, k0) = breached_on_the_ground(core_types::FenceAction::Return);
    // Full throttle in Stabilize is a take-off: in the air, still outside,
    // the configured action is forced although no new breach edge comes.
    let mut mode = FlightMode::Stabilize;
    for k in k0..k0 + 50 {
        let o = step_full(&mut a, k, true, true, 2000, None, &[]);
        assert!(!events(&o).any(|e| matches!(e, Event::GeofenceBreach { .. })));
        mode = o.mode;
    }
    assert!(!a.landed, "it took off");
    assert!(a.fence_forced);
    // Return if it can, the forced landing if not.
    assert!(
        matches!(
            mode,
            FlightMode::ReturnToLaunch | FlightMode::SafetyOverride
        ),
        "{mode:?}"
    );
    // The pilot cannot leave the action while outside.
    let o = step_full(
        &mut a,
        k0 + 50,
        true,
        true,
        2000,
        None,
        &[gcs(Command::SetMode(FlightMode::Stabilize))],
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ComplianceDenied
        }));
}

#[test]
fn a_warn_only_fence_does_not_act_at_take_off_either() {
    let (mut a, k0) = breached_on_the_ground(core_types::FenceAction::Warn);
    for k in k0..k0 + 50 {
        let _ = step_full(&mut a, k, true, true, 2000, None, &[]);
    }
    assert!(!a.landed, "it took off");
    assert!(!a.fence_forced);
    assert_eq!(a.mode, FlightMode::Stabilize);
}
