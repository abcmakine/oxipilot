// SPDX-License-Identifier: BSD-3-Clause
//! `RC_NEED` 0 (the ground station supervises the flight) and the
//! commanded take-off (`Command::Takeoff`), at the `step()` contract.
//! The flight itself (climb, hover, landing on a plant) is in the SITL
//! tests (`sim/runner/src/tests_nano.rs`).

use super::*;
use core_types::{ImuSample, ParamId, ParamValue, RcInput, SensorId};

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

fn rejected(o: &Outputs) -> Option<RejectReason> {
    events(o).find_map(|e| match e {
        Event::ArmRejected { reason } | Event::CommandRejected { reason } => Some(reason),
        _ => None,
    })
}

/// The SITL core with `RC_NEED` 0 (`rc_need` false) or the default.
fn ap(rc_need: bool) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    if !rc_need {
        a.params
            .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
            .unwrap();
    }
    a
}

/// One still step at `k` ms: IMU, compass and (every 100th) GNSS, so the
/// attitude and the height become valid; plus what `extra` adds.
#[allow(clippy::cast_possible_truncation, reason = "test")]
fn still<'a>(a: &mut Autopilot, k: u64, extra: Inputs<'a>) -> Outputs {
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
    let gnss = [core_types::GnssFix {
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
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            ..extra
        },
    )
}

/// Still steps from `k0` for `n` ms with a 1 Hz ground-station heartbeat
/// (at every whole second) while `heartbeat` is set; the last output.
fn run(a: &mut Autopilot, k0: u64, n: u64, heartbeat: bool) -> Outputs {
    let mut o = Outputs::default();
    for k in k0..k0 + n {
        o = still(
            a,
            k,
            Inputs {
                gcs_heartbeat: heartbeat && k.is_multiple_of(1000),
                ..Inputs::empty()
            },
        );
    }
    o
}

/// A centred-stick RC frame with the throttle at `throttle_us`.
fn rc(throttle_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[1500, 1500, throttle_us, 1500]);
    r.channel_count = 4;
    r
}

/// Arms at `k` ms with a heartbeat in the same step; the output.
fn arm(a: &mut Autopilot, k: u64) -> Outputs {
    let c = [gcs(Command::Arm)];
    still(
        a,
        k,
        Inputs {
            commands: &c,
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    )
}

/// A command at `k` ms, heartbeat in the same step.
fn command(a: &mut Autopilot, k: u64, c: Command) -> Outputs {
    let c = [gcs(c)];
    still(
        a,
        k,
        Inputs {
            commands: &c,
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    )
}

#[test]
fn rc_need_0_arms_without_any_rc_and_needs_the_ground_station_instead() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, false);
    // No heartbeat ever: refused with its own reason, not "no RC".
    assert_eq!(
        a.arm_refusal(t(500_000)),
        Some(RejectReason::NoGroundStation)
    );
    let c = [gcs(Command::Arm)];
    let o = still(
        &mut a,
        500,
        Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(rejected(&o), Some(RejectReason::NoGroundStation));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // A heartbeat 3 s old still counts; older does not.
    let _ = still(
        &mut a,
        501,
        Inputs {
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    let _ = run(&mut a, 502, 2999, false);
    assert_eq!(a.arm_refusal(t(3_501_000)), None);
    let _ = run(&mut a, 3501, 1, false);
    assert_eq!(
        a.arm_refusal(t(3_502_000)),
        Some(RejectReason::NoGroundStation)
    );
    // Fresh heartbeat, no RC frame at all: armed, in Stabilize.
    let o = arm(&mut a, 3502);
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn rc_need_1_keeps_needing_rc_whatever_the_ground_station_does() {
    let mut a = ap(true);
    let _ = run(&mut a, 0, 500, true);
    let o = arm(&mut a, 500);
    assert_eq!(rejected(&o), Some(RejectReason::RcMissing));
    // No heartbeat at all is not a reason with RC_NEED 1.
    let mut a = ap(true);
    let _ = run(&mut a, 0, 500, false);
    let c = [gcs(Command::Arm)];
    let o = still(
        &mut a,
        500,
        Inputs {
            commands: &c,
            rc: Some(rc(1000)),
            ..Inputs::empty()
        },
    );
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn rc_need_0_with_a_transmitter_keeps_the_throttle_low_rule() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let c = [gcs(Command::Arm)];
    let o = still(
        &mut a,
        500,
        Inputs {
            commands: &c,
            rc: Some(rc(1600)),
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    assert_eq!(rejected(&o), Some(RejectReason::ThrottleNotLow));
    let o = still(
        &mut a,
        501,
        Inputs {
            commands: &c,
            rc: Some(rc(1000)),
            ..Inputs::empty()
        },
    );
    assert_eq!(rejected(&o), None);
    assert!(a.mode().allows_armed());
}

#[test]
fn without_sticks_stabilize_idles_on_the_ground_and_stick_modes_are_refused() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let o = arm(&mut a, 500);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // No stick is the throttle at the bottom: the motors idle, no moment.
    assert!(
        o.actuators
            .active_motors()
            .iter()
            .all(|m| (*m - a.params.allocation.mot_idle).abs() < 1e-3),
        "{:?}",
        o.actuators.active_motors()
    );
    // Every mode flown with the sticks needs fresh RC frames.
    for m in [
        FlightMode::Manual,
        FlightMode::AltHold,
        FlightMode::PositionHold,
    ] {
        let o = command(&mut a, 501, Command::SetMode(m));
        assert_eq!(rejected(&o), Some(RejectReason::RcMissing), "{m:?}");
    }
    // Idling on the ground disarms after DISARM_IDLE_T (2 s), as with RC.
    let _ = run(&mut a, 502, 2100, true);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn takeoff_is_refused_with_the_reason_that_applies() {
    let mut a = ap(false);
    // Before the estimate: not ready, whatever else.
    let o = command(&mut a, 0, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::EstimatorNotReady));
    let _ = run(&mut a, 1, 500, true);
    let o = command(&mut a, 501, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::NotArmed));
    let _ = arm(&mut a, 502);
    for alt_m in [0.0, -1.0, f32::INFINITY] {
        let o = command(&mut a, 503, Command::Takeoff { alt_m });
        assert_eq!(rejected(&o), Some(RejectReason::OutOfRange), "{alt_m}");
        assert_eq!(a.mode(), FlightMode::Stabilize);
    }
    // In the air already (set directly: the flight is the SITL's).
    a.landed = false;
    let o = command(&mut a, 504, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::AlreadyInState));
    a.landed = true;
    // Not from a landing, the failsafe or Manual.
    let o = command(&mut a, 505, Command::Land);
    assert_eq!(a.mode(), FlightMode::Land, "{:?}", rejected(&o));
    let o = command(&mut a, 506, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), Some(RejectReason::ModeUnsupportedForVehicle));
}

#[test]
fn takeoff_is_refused_without_a_height_estimate() {
    // IMU only: attitude, no height.
    let mut a = ap(false);
    let mut o = Outputs::default();
    for k in 0..1500 {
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
        let c = [gcs(Command::Arm)];
        o = a.step(
            ts,
            &Inputs {
                imu: &imu,
                commands: if k == 1400 { &c } else { &[] },
                gcs_heartbeat: true,
                ..Inputs::empty()
            },
        );
    }
    assert!(o.state.flags.supports_attitude_control());
    assert!(!o.state.flags.vertical_valid);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let c = [gcs(Command::Takeoff { alt_m: 0.3 })];
    let o = a.step(
        t(1_500_000),
        &Inputs {
            commands: &c,
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    assert_eq!(rejected(&o), Some(RejectReason::MissingSensorForMode));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn takeoff_climbs_in_althold_to_the_ground_reference_plus_the_height_clamped() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let home = a.nav.home_alt_m;
    let o = command(&mut a, 501, Command::Takeoff { alt_m: 0.3 });
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!((a.alt_sp - (home + 0.3)).abs() < 1e-4, "{}", a.alt_sp);
    // Off the ground at once; PX4's take-off ramp starts from no thrust,
    // so the motors are still at idle.
    assert!(!a.landed);
    assert!(a.takeoff_ramp.is_some());
    assert!(o.actuators.active_motors().iter().all(|m| *m < 0.1));
    // A given height is the target, however high (DL70: TKO_ALT_MAX is no
    // ceiling); no height (NaN) climbs to TKO_ALT_MAX (2.5 m).
    for (alt_m, want) in [(25.0, 25.0), (f32::NAN, 2.5)] {
        let mut a = ap(false);
        let _ = run(&mut a, 0, 500, true);
        let _ = arm(&mut a, 500);
        let home = a.nav.home_alt_m;
        let o = command(&mut a, 501, Command::Takeoff { alt_m });
        assert_eq!(rejected(&o), None);
        assert!((a.alt_sp - (home + want)).abs() < 1e-4, "{}", a.alt_sp);
    }
    // A low target still leaves the ground (AltHold's own take-off
    // request needs 0.3 m/s; the command asks for the take-off itself).
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let _ = command(&mut a, 501, Command::Takeoff { alt_m: 0.1 });
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!(!a.landed);
}

#[test]
fn ground_station_loss_on_the_ground_disarms_and_in_the_air_lands() {
    // On the ground, armed and idle: the failsafe, then the disarm 1 s
    // after (as an RC loss on the ground).
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    // The ground-station timeout (3 s) comes after PX4's idle disarm (2 s).
    super::tests::idle_disarm_after_5_s(&mut a);
    let mut lost_at = None;
    for k in 501..5000 {
        let o = still(&mut a, k, Inputs::empty());
        if events(&o).any(|e| e == Event::GroundStationLost) {
            lost_at.get_or_insert(k);
            assert_eq!(a.mode(), FlightMode::SafetyOverride);
        }
    }
    // The last heartbeat came with the arm at 500 ms.
    assert_eq!(lost_at, Some(3501));
    assert_eq!(a.mode(), FlightMode::Disarmed);

    // In the air after a take-off, FS_HOLD_T 5 s (the default): the hold
    // first, as for an RC loss; the action after it (Land, or Return
    // with a position) is flown in the SITL tests.
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let _ = command(&mut a, 501, Command::Takeoff { alt_m: 1.0 });
    assert!(!a.landed);
    let mut o = Outputs::default();
    for k in 502..3600 {
        o = still(&mut a, k, Inputs::empty());
    }
    assert!(events(&o).any(|e| e == Event::GroundStationLost) || a.gcs_lost);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    assert!(a.fs_hold, "the hold phase comes first");
    // The heartbeat returns during the hold: back to AltHold.
    let o = still(
        &mut a,
        3600,
        Inputs {
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e == Event::GroundStationRestored));
    assert_eq!(a.mode(), FlightMode::AltHold);
}

#[test]
fn a_returning_link_does_not_end_the_hold_while_the_other_is_lost() {
    // RC_NEED 0 with a transmitter in use: both links supervise.
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let c = [gcs(Command::Arm)];
    let _ = still(
        &mut a,
        500,
        Inputs {
            commands: &c,
            rc: Some(rc(1000)),
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    assert!(a.mode().allows_armed());
    // Hovering in AltHold with the sticks centred (set directly).
    a.mode = FlightMode::AltHold;
    a.landed = false;
    a.alt_sp = a.estimator.state(t(500_000)).altitude_m();
    a.rc = Some(rc(1500));
    // RC stops at 500 ms: lost at 1001 ms; the ground station keeps on.
    let _ = run(&mut a, 501, 600, true);
    assert!(a.rc_lost);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // The ground station goes silent too, then comes back: RC is still
    // lost, so the hold goes on.
    let _ = run(&mut a, 1101, 3000, false);
    assert!(a.gcs_lost);
    let o = still(
        &mut a,
        4101,
        Inputs {
            gcs_heartbeat: true,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e == Event::GroundStationRestored));
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
}

#[test]
fn with_rc_need_0_a_lost_height_in_althold_is_the_failsafe_not_stabilize() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let _ = command(&mut a, 501, Command::Takeoff { alt_m: 1.0 });
    assert_eq!(a.mode(), FlightMode::AltHold);
    let mut ev = EventQueue::new();
    // Without fresh RC frames Stabilize would idle the motors in the air.
    a.height_lost(t(502_000), a.rc_ok(t(502_000)), &mut ev);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    assert!(!a.fs_hold);
}

#[test]
fn a_disarm_works_without_rc_and_the_forced_one_works_in_the_air() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let o = command(&mut a, 501, Command::Disarm);
    assert_eq!(rejected(&o), None);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    let _ = arm(&mut a, 502);
    let _ = command(&mut a, 503, Command::Takeoff { alt_m: 1.0 });
    assert!(!a.landed);
    // In the air a plain disarm is refused (it would drop the vehicle)...
    let o = command(&mut a, 504, Command::Disarm);
    assert_eq!(rejected(&o), Some(RejectReason::NotLanded));
    // ...the forced one (MAVLink param2 21196) always stops the motors,
    // even with the ground station gone silent.
    let _ = run(&mut a, 505, 4000, false);
    let c = [gcs(Command::EmergencyStop { confirm: true })];
    let o = still(
        &mut a,
        4505,
        Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.actuators.active_motors().iter().all(|m| *m == 0.0));
}

#[test]
fn a_take_off_cut_short_by_another_mode_leaves_no_tilt_cap_behind() {
    let mut a = ap(false);
    let _ = run(&mut a, 0, 500, true);
    let _ = arm(&mut a, 500);
    let o = command(&mut a, 501, Command::Takeoff { alt_m: 2.0 });
    assert_eq!(a.mode(), FlightMode::AltHold, "{:?}", rejected(&o));
    assert!(a.takeoff_ramp.is_some());
    // Land within the ramp's 3 s, then the pilot takes AltHold again.
    let o = command(&mut a, 502, Command::Land);
    assert_eq!(a.mode(), FlightMode::Land, "{:?}", rejected(&o));
    assert!(a.takeoff_ramp.is_none());
    a.landed = false;
    // (Set directly: AltHold from a ground station needs RC.)
    a.set_mode(t(503_000), FlightMode::AltHold, &mut EventQueue::default());
    assert!(a.tilt_cap_rad().is_infinite());
    assert!(a.takeoff_ramp.is_none());
}
