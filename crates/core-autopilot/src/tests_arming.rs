// SPDX-License-Identifier: BSD-3-Clause
//! Arming and disarming at the `step()` contract: the pre-arm query and
//! the order of the checks, the arming refusals (attitude, tilt, motor
//! outputs, platform faults, resets, RC channels, a silent IMU) and the
//! disarm sources in the air.

extern crate std;

use super::tests::{
    ap, cmd, events, flying_in, flying_step, gcs_arm, imu, rc, rc_step, rc8, refused, run_still, t,
    tilted,
};
use super::*;
use core_types::{ParamId, ParamValue, RcInput, Vec3};

#[test]
fn the_pre_arm_query_says_what_an_arm_request_would_get() {
    // B7a: the query is the arm check itself, so between two steps it
    // names exactly the reason the next arm request is refused with.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let arm = [cmd(CommandSource::GroundStation, Command::Arm)];
    let mut k = 500_000;
    for (r, expected) in [
        (None, Some(RejectReason::RcMissing)),
        (Some(rc(1600)), Some(RejectReason::ThrottleNotLow)),
        (Some(rc(1000)), None),
    ] {
        let o = a.step(
            t(k),
            &Inputs {
                rc: r,
                ..Inputs::empty()
            },
        );
        let asked = a.arm_refusal(t(k));
        assert_eq!(asked, expected);
        // Asking changes nothing and queues nothing.
        assert_eq!(a.arm_refusal(t(k)), asked);
        assert!(!events(&o).any(|e| matches!(e, Event::ArmRejected { .. })));
        assert_eq!(a.mode(), FlightMode::Disarmed);
        k += 1000;
        let o = a.step(
            t(k),
            &Inputs {
                commands: &arm,
                rc: r,
                ..Inputs::empty()
            },
        );
        let refused = events(&o).find_map(|e| match e {
            Event::ArmRejected { reason } => Some(reason),
            _ => None,
        });
        assert_eq!(refused, expected);
        k += 1000;
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert_eq!(a.arm_refusal(t(k)), Some(RejectReason::AlreadyInState));
}

#[test]
fn arm_conditions_are_checked_in_order_when_the_estimate_is_ready() {
    // Firmware default: no compliance module, Remote ID is awaited → rejection.
    let mut a = ap();
    let (divergences, o) = run_still(&mut a, 0, 500, 0.0);
    assert_eq!(divergences, 0);
    assert!(o.state.flags.supports_attitude_control());
    let arm = [cmd(CommandSource::GroundStation, Command::Arm)];
    let input = |r: Option<RcInput>| Inputs {
        commands: &arm,
        rc: r,
        ..Inputs::empty()
    };
    let o = a.step(t(500_000), &input(Some(rc(1000))));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ComplianceDenied
        }));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.actuators.active_motors().iter().all(|m| *m == 0.0));
    assert_eq!(
        o.actuators.motor_count, 4,
        "the disarm output writes the channels explicitly"
    );

    // SITL configuration: the next conditions.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let o = a.step(t(500_000), &input(None));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::RcMissing
        }));
    let o = a.step(t(501_000), &input(Some(rc(1600))));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ThrottleNotLow
        }));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    let o = a.step(t(502_000), &input(Some(rc(1000))));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::Disarmed,
            to: FlightMode::Stabilize
        }));
    // Throttle at the bottom: motors idle, no moment.
    assert!(
        o.actuators
            .active_motors()
            .iter()
            .all(|m| (*m - a.params.allocation.mot_idle).abs() < 1e-3)
    );
}

#[test]
fn arming_is_refused_when_a_motor_position_has_no_output() {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(
            &core_types::ParamId::from_name("OUT3_FUNC"),
            core_types::ParamValue::I32(0),
            false,
        )
        .unwrap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let o = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::MotorOutputs
        }));
}

#[test]
fn arming_is_refused_upside_down_or_tilted_and_allowed_level() {
    for (roll, ok) in [
        (0.0f32, true),
        (0.2, true),
        (0.8, false),
        (core::f32::consts::PI, false),
    ] {
        let mut a = tilted(roll);
        let ts = t(800_000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(
            0.0,
            9.806_65 * libm::sinf(roll),
            -9.806_65 * libm::cosf(roll),
        );
        let arm = [cmd(CommandSource::GroundStation, Command::Arm)];
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc(1000)),
                commands: &arm,
                ..Inputs::empty()
            },
        );
        let refused = events(&o).any(|e| {
            e == Event::ArmRejected {
                reason: RejectReason::NotLevel,
            }
        });
        assert_eq!(!refused, ok, "roll {roll}");
    }
}

#[test]
fn the_arming_tilt_limit_does_not_follow_the_stick_tilt_parameter() {
    // A stick tilt tuned down to 5 degrees: an 11 degree slope still arms,
    // and 45 degrees is refused though the stick tilt allows 60.
    for (tilt_deg, roll, ok) in [(5.0f32, 0.2f32, true), (60.0, 0.8, false)] {
        let mut a = tilted(roll);
        a.params
            .set(
                &core_types::ParamId::from_name("STAB_TILT_MAX"),
                core_types::ParamValue::F32(tilt_deg),
                false,
            )
            .unwrap();
        let arm = [cmd(CommandSource::GroundStation, Command::Arm)];
        let ts = t(800_000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(
            0.0,
            9.806_65 * libm::sinf(roll),
            -9.806_65 * libm::cosf(roll),
        );
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc(1000)),
                commands: &arm,
                ..Inputs::empty()
            },
        );
        let refused = events(&o).any(|e| {
            e == Event::ArmRejected {
                reason: RejectReason::NotLevel,
            }
        });
        assert_eq!(!refused, ok, "STAB_TILT_MAX {tilt_deg}, roll {roll}");
    }
}

#[test]
fn a_ground_station_disarm_in_the_air_is_refused() {
    for source in [CommandSource::GroundStation, CommandSource::Onboard] {
        for command in [Command::Disarm, Command::SetMode(FlightMode::Disarmed)] {
            let mut a = flying_in(FlightMode::Stabilize);
            let o = flying_step(&mut a, 503, &[cmd(source, command)]);
            assert_eq!(a.mode(), FlightMode::Stabilize, "{source:?} {command:?}");
            assert!(events(&o).any(|e| e
                == Event::CommandRejected {
                    reason: RejectReason::NotLanded
                }));
        }
    }
}

#[test]
fn a_ground_station_disarm_on_the_ground_is_accepted() {
    let mut a = flying_in(FlightMode::Stabilize);
    a.landed = true;
    let _ = flying_step(
        &mut a,
        503,
        &[cmd(CommandSource::GroundStation, Command::Disarm)],
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_forced_ground_station_disarm_works_in_the_air() {
    let mut a = flying_in(FlightMode::AltHold);
    let o = flying_step(
        &mut a,
        503,
        &[cmd(
            CommandSource::GroundStation,
            Command::EmergencyStop { confirm: true },
        )],
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.actuators.active_motors().iter().all(|m| *m == 0.0));
}

#[test]
fn the_rc_arm_switch_still_disarms_in_the_air() {
    // In the air with a manual throttle at the bottom: the pilot's own
    // cut, not subject to the ground station's landed rule.
    let mut a = flying_in(FlightMode::Stabilize);
    let _ = rc_step(&mut a, 503, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // A failsafe or compliance disarm is not refused either.
    let mut a = flying_in(FlightMode::Stabilize);
    let _ = flying_step(
        &mut a,
        503,
        &[cmd(CommandSource::Failsafe, Command::Disarm)],
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_platform_fault_blocks_every_arm() {
    let mut a = Autopilot::new(Config {
        platform_fault: true,
        ..Config::sitl()
    });
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let o = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::PlatformFault
        }));
    // The ground station's arm is refused the same way.
    let o = flying_step(
        &mut a,
        502,
        &[cmd(CommandSource::GroundStation, Command::Arm)],
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::PlatformFault
        }));
    // Without the fault the same sequence arms.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn arming_an_armed_vehicle_is_refused_as_already_armed() {
    let (mut a, o) = gcs_arm(Config::sitl(), |_| {});
    assert_eq!(a.mode(), FlightMode::Stabilize, "{:?}", o.events);
    let ts = t(502_000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let o = a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(rc(1000)),
            commands: &[cmd(CommandSource::GroundStation, Command::Arm)],
            ..Inputs::empty()
        },
    );
    assert!(refused(&o, RejectReason::AlreadyInState));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn a_watchdog_or_brown_out_reset_refuses_arming_and_a_deliberate_one_does_not() {
    for (cause, blocks) in [
        (core_types::ResetCause::Watchdog, true),
        (core_types::ResetCause::Brownout, true),
        (core_types::ResetCause::Software, false),
        (core_types::ResetCause::PowerOn, false),
        (core_types::ResetCause::Pin, false),
    ] {
        let (a, o) = gcs_arm(
            Config {
                reset_cause: cause,
                ..Config::sitl()
            },
            |_| {},
        );
        assert_eq!(
            refused(&o, RejectReason::UnexpectedReset),
            blocks,
            "{cause:?}"
        );
        assert_eq!(a.mode() == FlightMode::Disarmed, blocks, "{cause:?}");
    }
}

#[test]
fn two_rc_functions_on_one_channel_refuse_arming() {
    let (a, o) = gcs_arm(Config::sitl(), |a| {
        // The mode switch on the arm switch's channel.
        assert!(
            a.params
                .set(&ParamId::from_name("RC_MODE_CH"), ParamValue::I32(5), false)
                .is_ok()
        );
    });
    assert!(refused(&o, RejectReason::RcChannels), "{:?}", o.events);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn arming_is_refused_while_the_imu_is_silent() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    // The IMU stops delivering samples (a driver fault): nothing
    // predicts the estimate any more.
    for k in 500..2500 {
        let _ = a.step(
            t(k * 1000),
            &Inputs {
                rc: Some(rc(1000)),
                ..Inputs::empty()
            },
        );
    }
    assert_eq!(
        a.arm_refusal(t(2_500_000)),
        Some(RejectReason::EstimatorNotReady)
    );
    let arm = [cmd(CommandSource::Rc, Command::Arm)];
    let _ = a.step(
        t(2_500_000),
        &Inputs {
            commands: &arm,
            rc: Some(rc(1000)),
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
}
