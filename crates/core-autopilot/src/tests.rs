// SPDX-License-Identifier: BSD-3-Clause
//! `Autopilot::step()` contract tests.

extern crate std;

use super::*;
use core_types::{
    Duration, ImuSample, ParamId, ParamUpdate, ParamValue, RcInput, SensorId, Severity, Vec3,
};

fn ap() -> Autopilot {
    Autopilot::new(Config::multirotor_default())
}

/// Sets parameter `name` to `v` as a test's vehicle setting (accepted
/// while armed).
pub(crate) fn set_param(a: &mut Autopilot, name: &str, v: ParamValue) {
    assert!(
        a.params.set(&ParamId::from_name(name), v, false).is_ok(),
        "{name}"
    );
}

/// A test that sits armed at idle on the ground for longer than the idle
/// disarm (`DISARM_IDLE_T`, PX4's 2 s) to watch something else: the old
/// 5 s, so the idle disarm does not end it first.
pub(crate) fn idle_disarm_after_5_s(a: &mut Autopilot) {
    set_param(a, "DISARM_IDLE_T", ParamValue::F32(5.0));
}

fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

fn cmd(source: CommandSource, command: Command) -> StampedCommand {
    StampedCommand {
        t: Timestamp::ZERO,
        source,
        command,
    }
}

fn imu(gyro: Vec3) -> ImuSample {
    ImuSample {
        t: Timestamp::ZERO,
        id: SensorId(0),
        gyro_rps: gyro,
        accel_mps2: Vec3::new(0.0, 0.0, -9.81),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }
}

fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
    o.events.iter().map(|(_, e)| e)
}

#[test]
fn first_step_produces_a_safe_output() {
    let mut a = ap();
    let o = a.step(t(1_000), &Inputs::empty());
    assert_eq!(o.mode, FlightMode::Disarmed);
    assert!(!o.is_armed());
    assert!(o.actuators.motors.iter().all(|m| *m == 0.0));
    assert!(o.events.is_empty());
    assert_eq!(a.step_count(), 1);
}

#[test]
fn arming_is_refused_before_the_estimate_is_ready() {
    let mut a = ap();
    let c = [cmd(CommandSource::GroundStation, Command::Arm)];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::EstimatorNotReady
        }));
}

#[test]
fn flight_commands_are_refused_before_the_estimate_is_ready() {
    let mut a = ap();
    let c = [
        cmd(CommandSource::Rc, Command::SetMode(FlightMode::Stabilize)),
        cmd(
            CommandSource::GroundStation,
            Command::Takeoff { alt_m: 10.0 },
        ),
        cmd(
            CommandSource::GroundStation,
            Command::MissionStart { from_item: 0 },
        ),
    ];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    let rejections = events(&o)
        .filter(|e| {
            *e == Event::CommandRejected {
                reason: RejectReason::EstimatorNotReady,
            }
        })
        .count();
    assert_eq!(rejections, 3);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn state_does_not_advance_when_time_goes_backwards() {
    let mut a = ap();
    let _ = a.step(t(5_000), &Inputs::empty());
    let o = a.step(t(4_000), &Inputs::empty());
    assert_eq!(a.step_count(), 1, "a backwards step must not be counted");
    assert!(events(&o).any(|e| e == Event::TimeRegression { by_us: 1_000 }));
    assert!(o.events.has_at_least(Severity::Critical));
    // The next forward step continues normally; the reference stayed at 5000.
    let _ = a.step(t(6_000), &Inputs::empty());
    assert_eq!(a.step_count(), 2);
}

#[test]
fn disarm_is_accepted_even_when_time_goes_backwards() {
    for stop in [
        Command::Disarm,
        Command::SetMode(FlightMode::Disarmed),
        Command::EmergencyStop { confirm: true },
    ] {
        let mut a = ap();
        let _ = a.step(t(5_000), &Inputs::empty());
        a.mode = FlightMode::Stabilize; // imitate an armed vehicle
        let c = [cmd(CommandSource::Rc, stop)];
        let o = a.step(
            t(4_000),
            &Inputs {
                commands: &c,
                ..Inputs::empty()
            },
        );
        assert_eq!(a.mode(), FlightMode::Disarmed, "command: {stop:?}");
        assert_eq!(o.mode, FlightMode::Disarmed);
        assert!(events(&o).any(|e| e == Event::TimeRegression { by_us: 1_000 }));
        // The state still does not advance.
        assert_eq!(a.step_count(), 1);
    }
}

#[test]
fn emergency_stop_checks_do_not_loosen_when_time_goes_backwards() {
    let mut a = ap();
    let _ = a.step(t(5_000), &Inputs::empty());
    a.mode = FlightMode::Stabilize;
    let c = [
        cmd(CommandSource::Rc, Command::EmergencyStop { confirm: false }),
        cmd(
            CommandSource::Onboard,
            Command::EmergencyStop { confirm: true },
        ),
    ];
    let o = a.step(
        t(4_000),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ConfirmationRequired
        }));
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::UnauthorizedSource
        }));
}

#[test]
fn other_commands_and_parameters_are_not_dropped_silently_when_time_goes_backwards() {
    let mut a = ap();
    let _ = a.step(t(5_000), &Inputs::empty());
    let c = [
        cmd(CommandSource::GroundStation, Command::Arm),
        cmd(CommandSource::Rc, Command::SetMode(FlightMode::Stabilize)),
    ];
    let id = ParamId::from_name("ATC_RAT_RLL_P");
    let p = [ParamUpdate {
        t: Timestamp::ZERO,
        id,
        value: ParamValue::F32(0.1),
    }];
    let o = a.step(
        t(4_000),
        &Inputs {
            commands: &c,
            params: &p,
            ..Inputs::empty()
        },
    );
    let clock_rejections = events(&o)
        .filter(|e| {
            *e == Event::CommandRejected {
                reason: RejectReason::ClockFault,
            }
        })
        .count();
    assert_eq!(clock_rejections, 2);
    assert!(events(&o).any(|e| e == Event::ParamRejected { id }));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn same_timestamp_is_accepted() {
    let mut a = ap();
    let _ = a.step(t(100), &Inputs::empty());
    let o = a.step(t(100), &Inputs::empty());
    assert!(o.events.is_empty());
    assert_eq!(a.step_count(), 2);
}

#[test]
fn implausible_imu_does_not_pass_silently() {
    let mut a = ap();
    let samples = [imu(Vec3::ZERO), imu(Vec3::new(f32::NAN, 0.0, 0.0))];
    let o = a.step(t(1), &Inputs::with_imu(&samples));
    let rejections: usize = events(&o)
        .filter(|e| {
            matches!(
                e,
                Event::SensorRejected {
                    kind: SensorKind::Imu,
                    ..
                }
            )
        })
        .count();
    assert_eq!(rejections, 1);
}

#[test]
fn parameter_change_is_refused_without_a_parameter_table() {
    let mut a = ap();
    let id = ParamId::from_name("ATC_RAT_RLL_P");
    let p = [ParamUpdate {
        t: Timestamp::ZERO,
        id,
        value: ParamValue::F32(0.1),
    }];
    let o = a.step(
        t(1),
        &Inputs {
            params: &p,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e == Event::ParamRejected { id }));
}

#[test]
fn commands_over_capacity_are_not_dropped_silently() {
    let mut a = ap();
    let c = [cmd(CommandSource::Rc, Command::Land); MAX_COMMANDS_PER_STEP + 2];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::OutOfRange
        }));
}

#[test]
fn unconfirmed_emergency_stop_is_refused() {
    let mut a = flying_in(FlightMode::Stabilize);
    let c = [cmd(
        CommandSource::Rc,
        Command::EmergencyStop { confirm: false },
    )];
    let o = a.step(
        t(502_000),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ConfirmationRequired
        }));
}

#[test]
fn emergency_stop_only_from_rc_and_ground_station() {
    let mut a = flying_in(FlightMode::Stabilize);
    let c = [cmd(
        CommandSource::Onboard,
        Command::EmergencyStop { confirm: true },
    )];
    let o = a.step(
        t(502_000),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::UnauthorizedSource
        }));

    let c = [cmd(
        CommandSource::Rc,
        Command::EmergencyStop { confirm: true },
    )];
    let o = a.step(
        t(503_000),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::Stabilize,
            to: FlightMode::Disarmed
        }));
}

#[test]
fn disarm_is_accepted_from_every_source() {
    for source in [
        CommandSource::Rc,
        CommandSource::GroundStation,
        CommandSource::Onboard,
        CommandSource::Compliance,
        CommandSource::Failsafe,
    ] {
        let mut a = ap();
        a.mode = FlightMode::PositionHold;
        let c = [cmd(source, Command::Disarm)];
        let _ = a.step(
            t(1),
            &Inputs {
                commands: &c,
                ..Inputs::empty()
            },
        );
        assert_eq!(a.mode(), FlightMode::Disarmed, "source: {source:?}");
    }
}

#[test]
fn disarm_while_already_disarmed_is_reported() {
    let mut a = ap();
    let c = [cmd(CommandSource::Rc, Command::Disarm)];
    let o = a.step(
        t(1),
        &Inputs {
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::AlreadyInState
        }));
}

#[test]
fn same_input_gives_same_output_and_instances_do_not_affect_each_other() {
    // ADR-0003 rule 3 + ADR-0006: no global state, the output is deterministic.
    let mut a = ap();
    let mut b = ap();
    let dt = Duration::from_hz(1000.0);
    let c = [cmd(CommandSource::Rc, Command::Arm)];
    let corrupt = [imu(Vec3::new(100.0, 0.0, 0.0))];

    let mut ta = Timestamp::ZERO;
    for i in 0..200u32 {
        let input = match i % 3 {
            0 => Inputs {
                commands: &c,
                ..Inputs::empty()
            },
            1 => Inputs::with_imu(&corrupt),
            _ => Inputs::empty(),
        };
        let oa = a.step(ta, &input);
        // `b` is given the same sequence without extra steps mixed in;
        // if the state of `a` leaks into `b`, the outputs diverge.
        let ob = b.step(ta, &input);
        assert_eq!(oa, ob, "step {i}");
        ta = ta + dt;
    }
    assert_eq!(a.step_count(), b.step_count());
}

/// Still vehicle: 1 kHz IMU + magnetometer + 10 Hz GNSS (shifted `gnss_n_m`
/// to the north). Runs `n` steps from step `k0`; returns the number of divergence events and the last
/// output.
fn run_still(a: &mut Autopilot, k0: u64, n: u64, gnss_n_m: f32) -> (u32, Outputs) {
    let mut divergences = 0;
    let mut last = Outputs::default();
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let imu_a = [s];
        let mag = [core_types::MagSample {
            t: ts,
            id: SensorId(0),
            field_gauss: Vec3::new(0.26, 0.0, 0.37),
        }];
        #[allow(clippy::cast_possible_truncation, reason = "test")]
        let gnss = [core_types::GnssFix {
            t: ts,
            id: SensorId(0),
            fix_type: core_types::GnssFixType::Fix3d,
            lat_1e7: 399_334_000 + (gnss_n_m * 89.83) as i32,
            lon_1e7: 328_597_000,
            alt_mm: 938_000,
            vel_ned_mps: Vec3::ZERO,
            h_acc_m: 0.5,
            v_acc_m: 0.8,
            s_acc_mps: 0.1,
            satellites: 14,
            utc_us: 0,
        }];
        let o = a.step(
            ts,
            &Inputs {
                imu: &imu_a,
                mag: &mag,
                gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
                ..Inputs::empty()
            },
        );
        divergences += u32::from(events(&o).any(|e| {
            matches!(
                e,
                Event::EstimatorDiverged { .. } | Event::PositionReset { .. }
            )
        }));
        last = o;
    }
    (divergences, last)
}

/// RC frame: sticks centred, throttle `throttle_us` (1000 = lowest).
fn rc(throttle_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[1500, 1500, throttle_us, 1500]);
    r.channel_count = 4;
    r
}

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
fn rc_loss_while_armed_switches_to_controlled_landing() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let arm = [cmd(CommandSource::Rc, Command::Arm)];
    let _ = a.step(
        t(500_000),
        &Inputs {
            commands: &arm,
            rc: Some(rc(1000)),
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // No RC within 0.5 s (the sensors go on): not yet a loss.
    let _ = run_still(&mut a, 501, 499, 0.0);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let o = a.step(t(1_000_000), &Inputs::empty());
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(!events(&o).any(|e| e == Event::RcLost));
    let o = a.step(t(1_000_001), &Inputs::empty());
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    assert!(events(&o).any(|e| e == Event::RcLost));
    // RC returns during Hold: as in PX4, control is handed back to the previous mode.
    let o = a.step(
        t(1_001_000),
        &Inputs {
            rc: Some(rc(1000)),
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e == Event::RcRestored));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // RC returning after Hold is meaningful in the air: it is tested in
    // the SITL test (on the ground failsafe disarms at 1 s).
}

#[test]
fn arm_output_is_kept_while_the_clock_goes_backwards() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let arm = [cmd(CommandSource::Rc, Command::Arm)];
    let o1 = a.step(
        t(500_000),
        &Inputs {
            commands: &arm,
            rc: Some(rc(1000)),
            ..Inputs::empty()
        },
    );
    let o2 = a.step(t(400_000), &Inputs::empty());
    assert_eq!(o2.actuators.motors, o1.actuators.motors);
    assert!(o2.actuators.active_motors().iter().all(|m| *m > 0.0));
}

#[test]
fn a_gnss_position_reset_produces_one_event_and_no_restart() {
    let mut a = ap();
    let (divergences, o) = run_still(&mut a, 0, 3000, 0.0);
    assert_eq!(divergences, 0);
    assert!(o.state.flags.supports_position_control());
    // GNSS drifts 1 km and stays there: the gate rejects, after 7 s (PX4's
    // reset time, ADR-0037) the filter is reset to GNSS and this is
    // reported as a single `PositionReset` (no restart).
    let (divergences, o) = run_still(&mut a, 3000, 8000, 1000.0);
    assert_eq!(divergences, 1);
    assert_eq!(a.estimator.restarts(), 0);
    assert!((o.state.pos_ned_m.x - 1000.0).abs() < 5.0);
    assert!(o.state.is_finite());
}

#[test]
fn failsafe_without_a_height_estimate_levels_and_does_not_cut_the_motors_at_once() {
    // IMU only: the attitude becomes valid on the ground, the height never.
    let mut a = Autopilot::new(Config::sitl());
    let step = |a: &mut Autopilot, k: u64| {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        // Still on the floor first; in the air below hover from 1.5 s (the
        // accelerometer reads thrust over mass, not 1 g: ADR-0036's blind
        // descent reads 1 g as the ground).
        let g = if k < 1500 { 9.806_65 } else { 9.3 };
        s.accel_mps2 = Vec3::new(0.0, 0.0, -g);
        a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        )
    };
    let mut o = Outputs::default();
    for k in 0..1500 {
        o = step(&mut a, k);
    }
    assert!(o.state.flags.supports_attitude_control());
    assert!(!o.state.flags.vertical_valid);
    // In the air in Stabilize, then the RC link is gone.
    a.mode = FlightMode::Stabilize;
    a.landed = false;
    // Throttle above hover, so Stabilize itself does not see a landing.
    a.rc = Some(rc(1600));
    a.rc_t = Some(t(1_500_000));
    for k in 1500..3500 {
        o = step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // Levelled by the attitude loop, not only rate damping; and a climb
    // rate that means nothing is not read as "landed": no motor cut. (The
    // blind descent and the disarm that end it since ADR-0036 are in
    // `tests_touchdown`.)
    assert_eq!(o.control_mode, ControlMode::AttitudeControl);
    assert!(o.actuators.active_motors().iter().all(|m| *m > 0.3));
}

/// An RC frame with eight channels: sticks centred, throttle, arm switch
/// (channel 5) and mode switch (channel 6).
pub(super) fn rc8(throttle_us: u16, arm_us: u16, mode_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..6].copy_from_slice(&[1500, 1500, throttle_us, 1500, arm_us, mode_us]);
    r.channel_count = 8;
    r
}

/// A SITL autopilot with a converged estimate, stepped with `r` from `k`.
fn rc_step(a: &mut Autopilot, k: u64, r: RcInput) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

#[test]
fn the_arm_switch_arms_on_a_rising_edge_and_must_be_cycled_when_high_at_start() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    // Switch already high at the first frame: no arming, and it says why
    // (once).
    let o = rc_step(&mut a, 500, rc8(1000, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ArmSwitchHigh
        }));
    let o = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert!(events(&o).next().is_none());
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Cycled: low, then high arms.
    let _ = rc_step(&mut a, 502, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Low again on the ground disarms.
    let _ = rc_step(&mut a, 504, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Out of the band (1500 is low) while disarmed: nothing changes.
    let _ = rc_step(&mut a, 505, rc8(1000, 1500, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_arm_switch_refuses_with_throttle_up_and_does_not_retry_until_cycled() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1600, 1000, 1000));
    let o = rc_step(&mut a, 501, rc8(1600, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::ThrottleNotLow
        }));
    // Throttle down with the switch still high: still disarmed.
    let _ = rc_step(&mut a, 502, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_bumped_arm_switch_does_not_cut_the_motors_in_flight() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    // Switch low with the throttle up in the air: keeps flying.
    let _ = rc_step(&mut a, 502, rc8(1600, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Throttle to the bottom: now it disarms.
    let _ = rc_step(&mut a, 503, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

/// A still SITL autopilot with the arm switch's band set and the switch
/// read low once (at 1000 us, or at `low_us`), so the next frame in the
/// band is a rising edge.
fn arm_banded(lo: i32, hi: i32, low_us: u16) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    for (name, v) in [("RC_ARM_LO", lo), ("RC_ARM_HI", hi)] {
        a.params
            .set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }
    let _ = rc_step(&mut a, 500, rc8(1000, low_us, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    a
}

/// The arm switch's reading with channel 5 at `us` and a fresh frame.
fn arm_band_at(a: &mut Autopilot, us: u16) -> Option<bool> {
    a.rc = Some(rc8(1000, us, 1000));
    a.rc_fresh = true;
    let rc = a.params.rc;
    a.band_switch(rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us)
}

#[test]
fn the_default_arm_band_starts_at_1700_us_without_hysteresis() {
    assert_eq!(Params::DEFAULT.rc.arm_lo_us, 1700);
    assert_eq!(Params::DEFAULT.rc.arm_hi_us, 2100);
    let mut a = arm_banded(1700, 2100, 1000);
    for (us, on) in [(1000, false), (1500, false), (1699, false), (1700, true)] {
        assert_eq!(arm_band_at(&mut a, us), Some(on), "{us} us");
    }
    // 1699 is low: no arming; 1700 is the band's first pulse: arms.
    let mut a = arm_banded(1700, 2100, 1000);
    let _ = rc_step(&mut a, 501, rc8(1000, 1699, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    let _ = rc_step(&mut a, 502, rc8(1000, 1700, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // The old 1300..1700 dead zone is gone: 1500 on the ground disarms.
    let _ = rc_step(&mut a, 503, rc8(1000, 1500, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn a_middle_arm_band_arms_in_the_centre_and_disarms_above_it() {
    let mut a = arm_banded(1300, 1700, 1000);
    for (us, on) in [
        (1299, false),
        (1300, true),
        (1699, true),
        (1700, false),
        (2000, false),
    ] {
        assert_eq!(arm_band_at(&mut a, us), Some(on), "{us} us");
    }
    let mut a = arm_banded(1300, 1700, 1000);
    let _ = rc_step(&mut a, 501, rc8(1000, 1500, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Past the band (HI is exclusive) is out of it: disarms on the ground.
    let _ = rc_step(&mut a, 502, rc8(1000, 1700, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_top_arm_band_takes_every_pulse_at_and_above_2100_us() {
    let mut a = arm_banded(1700, 2100, 1000);
    for us in [2099, 2100, 2150, 2500] {
        assert_eq!(arm_band_at(&mut a, us), Some(true), "{us} us");
    }
    let mut a = arm_banded(1700, 2100, 1000);
    let _ = rc_step(&mut a, 501, rc8(1000, 2150, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A band ending below the top is exclusive there.
    let mut a = arm_banded(1700, 2075, 1000);
    assert_eq!(arm_band_at(&mut a, 2074), Some(true));
    assert_eq!(arm_band_at(&mut a, 2075), Some(false));
    assert_eq!(arm_band_at(&mut a, 2200), Some(false));
}

#[test]
fn an_inverted_arm_band_arms_with_the_switch_low() {
    // Band 900..1300: the switch's low end is "armed"; 2000 reads low.
    let mut a = arm_banded(900, 1300, 2000);
    let _ = rc_step(&mut a, 501, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let _ = rc_step(&mut a, 502, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn an_empty_arm_band_refuses_arming_from_the_switch_and_the_ground_station() {
    let (a, o) = gcs_arm(Config::sitl(), |a| {
        for (name, v) in [("RC_ARM_LO", 2000), ("RC_ARM_HI", 1500)] {
            a.params
                .set(&ParamId::from_name(name), ParamValue::I32(v), false)
                .unwrap();
        }
    });
    assert!(refused(&o, RejectReason::RcChannels), "{:?}", o.events);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // The switch itself is never on: no pulse arms.
    let mut a = arm_banded(1800, 1800, 1000);
    for (k, us) in [(501, 1800), (502, 1000), (503, 2100)] {
        assert_eq!(arm_band_at(&mut a, us), Some(false), "{us} us");
        let _ = rc_step(&mut a, k, rc8(1000, us, 1000));
        assert_eq!(a.mode(), FlightMode::Disarmed, "{us} us");
    }
}

#[test]
fn without_fresh_rc_the_arm_switch_neither_arms_nor_reads() {
    let mut a = arm_banded(1700, 2100, 1000);
    assert_eq!(arm_band_at(&mut a, 2000), Some(true));
    // A stale frame (older than RC_TIMEOUT_T) is no switch position.
    a.rc_fresh = false;
    let rc = a.params.rc;
    assert_eq!(a.band_switch(rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us), None);
    // The receiver's failsafe flag with the switch in the band: no arming.
    let mut a = arm_banded(1700, 2100, 1000);
    let mut r = rc8(1000, 2000, 1000);
    r.link.failsafe = true;
    let o = rc_step(&mut a, 501, r);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(!events(&o).any(|e| matches!(e, Event::ArmRejected { .. })));
}

#[test]
fn the_mode_switch_selects_the_mode_of_its_position_after_arming() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    // Middle position (AltHold by default) while disarmed: nothing yet.
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1500));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Arming applies the switch position.
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1500));
    let _ = rc_step(&mut a, 502, rc8(1000, 2000, 1500));
    assert_eq!(a.mode(), FlightMode::AltHold);
    // Low position: Stabilize.
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A ground station mode stays until the switch moves.
    a.mode = FlightMode::AltHold;
    let _ = rc_step(&mut a, 504, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::AltHold);
    // A mode that cannot start (Mission without a mission) is refused
    // and the old mode stays.
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE6"),
            core_types::ParamValue::I32(5),
            false,
        )
        .unwrap();
    let o = rc_step(&mut a, 505, rc8(1000, 2000, 2000));
    assert_eq!(a.mode(), FlightMode::AltHold);
    assert!(events(&o).any(|e| matches!(e, Event::CommandRejected { .. })));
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
fn the_sticks_follow_the_channel_map() {
    let mut a = Autopilot::new(Config::sitl());
    for (name, ch) in [("RC_MAP_THR", 1), ("RC_MAP_ROLL", 3)] {
        a.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(ch),
                false,
            )
            .unwrap();
    }
    a.rc = Some(rc8(1000, 1000, 1000));
    a.rc_fresh = true;
    // TAER-like: throttle on channel 1 (1500), roll on channel 3 (1000).
    assert_eq!(a.stick(RC_THROTTLE), Some(0.0));
    assert_eq!(a.stick(RC_ROLL), Some(-1.0));
    // A frame that is not fresh (older than RC_TIMEOUT_T at the step) is
    // no stick at all.
    a.rc_fresh = false;
    assert_eq!(a.stick(RC_ROLL), None);
}

#[test]
fn in_a_height_mode_the_arm_switch_disarms_only_on_the_ground() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // In the air in AltHold, throttle stick at the bottom (a descent),
    // and the arm switch is bumped: the motors must keep running.
    a.mode = FlightMode::AltHold;
    a.landed = false;
    let _ = rc_step(&mut a, 502, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::AltHold);
    // On the ground the same switch disarms.
    a.landed = true;
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    let _ = rc_step(&mut a, 504, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

/// `rc8` with a Return switch on channel 7 and a kill switch on channel 8.
fn rc_sw(throttle: u16, arm: u16, mode: u16, rtl: u16, kill: u16) -> RcInput {
    let mut r = rc8(throttle, arm, mode);
    r.channels[6] = rtl;
    r.channels[7] = kill;
    r
}

fn with_switches() -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for (name, ch) in [("RC_RTL_CH", 7), ("RC_KILL_CH", 8)] {
        a.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(ch),
                false,
            )
            .unwrap();
    }
    let _ = run_still(&mut a, 0, 500, 0.0);
    a
}

#[test]
fn the_kill_switch_stops_the_motors_in_the_air_and_blocks_arming() {
    let mut a = with_switches();
    let _ = rc_step(&mut a, 500, rc_sw(1000, 1000, 1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc_sw(1000, 2000, 1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    let o = rc_step(&mut a, 502, rc_sw(1600, 2000, 1000, 1000, 2000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.actuators.active_motors().iter().all(|m| *m == 0.0));
    // Arm switch cycled with the kill switch still on: refused, with the
    // reason.
    let _ = rc_step(&mut a, 503, rc_sw(1000, 1000, 1000, 1000, 2000));
    let o = rc_step(&mut a, 504, rc_sw(1000, 2000, 1000, 1000, 2000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::KillSwitch
        }));
}

/// `rc_step` with a magnetometer and 10 Hz GNSS, so position stays valid.
fn rc_gnss_step(a: &mut Autopilot, k: u64, r: RcInput, commands: &[StampedCommand]) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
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
            imu: &[s],
            mag: &mag,
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            rc: Some(r),
            commands,
            ..Inputs::empty()
        },
    )
}

/// `with_switches` with a converged position estimate (3 s), so Return
/// can start; continue from step 3000.
fn with_switches_and_position() -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for (name, ch) in [("RC_RTL_CH", 7), ("RC_KILL_CH", 8)] {
        a.params
            .set(
                &core_types::ParamId::from_name(name),
                core_types::ParamValue::I32(ch),
                false,
            )
            .unwrap();
    }
    let (_, o) = run_still(&mut a, 0, 3000, 0.0);
    assert!(o.state.flags.supports_position_control());
    a
}

#[test]
fn the_return_switch_asks_for_return_and_gives_the_mode_switch_back() {
    let mut a = with_switches_and_position();
    let _ = rc_gnss_step(&mut a, 3000, rc_sw(1000, 1000, 1500, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3002, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
    // High: Return starts (home was recorded at arming).
    let o = rc_gnss_step(&mut a, 3003, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::AltHold,
            to: FlightMode::ReturnToLaunch
        }));
    // While Return flies the mode switch waits; back to low it applies.
    let _ = rc_gnss_step(&mut a, 3004, rc_sw(1000, 2000, 1000, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
    let _ = rc_gnss_step(&mut a, 3005, rc_sw(1000, 2000, 1000, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3006, rc_sw(1000, 2000, 1000, 1000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn arming_with_the_return_switch_high_does_not_start_return() {
    let mut a = with_switches_and_position();
    let _ = rc_gnss_step(&mut a, 3000, rc_sw(1000, 1000, 1500, 2000, 1000), &[]);
    let mut started = false;
    for k in 3001..3010 {
        let o = rc_gnss_step(&mut a, k, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
        started |= events(&o).any(|e| {
            matches!(
                e,
                Event::ModeChanged {
                    to: FlightMode::ReturnToLaunch,
                    ..
                }
            )
        });
    }
    assert!(!started, "Return fired on arming");
    assert_eq!(a.mode(), FlightMode::AltHold);
    // Cycled: now it is an edge.
    let _ = rc_gnss_step(&mut a, 3010, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3011, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
}

#[test]
fn a_refused_return_does_not_take_the_mode_switch_away() {
    let mut a = with_switches();
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE6"),
            core_types::ParamValue::I32(1),
            false,
        )
        .unwrap();
    // The last GNSS fix ages out: no position, so Return is refused.
    for k in 500..1600 {
        let _ = rc_step(&mut a, k, rc_sw(1000, 1000, 1000, 1000, 1000));
    }
    let _ = rc_step(&mut a, 1600, rc_sw(1000, 2000, 1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let o = rc_step(&mut a, 1601, rc_sw(1000, 2000, 1000, 2000, 1000));
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::MissingSensorForMode
        }));
    // The switch stays high; the mode switch still works.
    let _ = rc_step(&mut a, 1602, rc_sw(1000, 2000, 2000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Manual);
}

#[test]
fn the_kill_switch_refuses_a_ground_station_arm_too() {
    let mut a = with_switches();
    let arm = [cmd(CommandSource::GroundStation, Command::Arm)];
    let ts = t(500_000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let o = a.step(
        ts,
        &Inputs {
            imu: &[s],
            // Arm switch already high at the first frame: no edge, and no
            // disarm from it either; only the ground station asks.
            rc: Some(rc_sw(1000, 2000, 1000, 1000, 2000)),
            commands: &arm,
            ..Inputs::empty()
        },
    );
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::KillSwitch
        }));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // Kill switch off: the same command arms.
    s.t = t(501_000);
    let o = a.step(
        t(501_000),
        &Inputs {
            imu: &[s],
            rc: Some(rc_sw(1000, 2000, 1000, 1000, 1000)),
            commands: &arm,
            ..Inputs::empty()
        },
    );
    assert!(!events(&o).any(|e| matches!(e, Event::ArmRejected { .. })));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// An autopilot with the return switch on channel 7 and the kill switch
/// on channel 8, their bands set, and no step run.
fn banded(kill: (i32, i32), rtl: (i32, i32)) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for (name, v) in [
        ("RC_RTL_CH", 7),
        ("RC_KILL_CH", 8),
        ("RC_KILL_LO", kill.0),
        ("RC_KILL_HI", kill.1),
        ("RC_RTL_LO", rtl.0),
        ("RC_RTL_HI", rtl.1),
    ] {
        a.params
            .set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }
    a
}

/// The kill and return switches' readings with both channels at `us`.
fn bands_at(a: &mut Autopilot, us: u16) -> (bool, Option<bool>) {
    a.rc = Some(rc_sw(1000, 1000, 1000, us, us));
    a.rc_fresh = true;
    let rc = a.params.rc;
    (
        a.kill_switch_on(),
        a.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us),
    )
}

#[test]
fn the_default_switch_bands_keep_the_old_1700_us_threshold() {
    let mut a = banded((1700, 2100), (1700, 2100));
    assert_eq!(Params::DEFAULT.rc.kill_lo_us, 1700);
    assert_eq!(Params::DEFAULT.rc.kill_hi_us, 2100);
    assert_eq!(Params::DEFAULT.rc.rtl_lo_us, 1700);
    assert_eq!(Params::DEFAULT.rc.rtl_hi_us, 2100);
    for (us, on) in [
        (1000, false),
        (1500, false),
        (1699, false),
        (1700, true),
        (2000, true),
    ] {
        assert_eq!(bands_at(&mut a, us), (on, Some(on)), "{us} us");
    }
}

#[test]
fn a_middle_band_reads_the_centre_of_a_three_position_switch() {
    let mut a = banded((1300, 1700), (1300, 1700));
    for (us, on) in [
        (1000, false),
        (1299, false),
        (1300, true),
        (1500, true),
        (1699, true),
    ] {
        assert_eq!(bands_at(&mut a, us), (on, Some(on)), "{us} us");
    }
    assert_eq!(
        bands_at(&mut a, 1700),
        (false, Some(false)),
        "HI is exclusive"
    );
    assert_eq!(bands_at(&mut a, 2000), (false, Some(false)));
}

#[test]
fn the_top_band_takes_every_pulse_at_and_above_2100_us() {
    let mut a = banded((1700, 2100), (1700, 2100));
    for us in [2099, 2100, 2150, 2500] {
        assert_eq!(bands_at(&mut a, us), (true, Some(true)), "{us} us");
    }
    // A band ending below the top is exclusive there.
    let mut a = banded((1700, 2075), (1700, 2075));
    assert_eq!(bands_at(&mut a, 2074), (true, Some(true)));
    assert_eq!(bands_at(&mut a, 2075), (false, Some(false)));
    assert_eq!(bands_at(&mut a, 2200), (false, Some(false)));
}

#[test]
fn an_inverted_return_band_starts_return_with_the_switch_low() {
    let mut a = with_switches_and_position();
    for (name, v) in [("RC_RTL_LO", 900), ("RC_RTL_HI", 1300)] {
        a.params
            .set(&ParamId::from_name(name), ParamValue::I32(v), false)
            .unwrap();
    }
    // Return switch high (2000) is off with this band; arm in AltHold.
    let _ = rc_gnss_step(&mut a, 3000, rc_sw(1000, 1000, 1500, 2000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3002, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
    // Switch low: in the band, Return starts.
    let _ = rc_gnss_step(&mut a, 3003, rc_sw(1000, 2000, 1500, 1000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
    // Back high: the mode switch has the vehicle again.
    let _ = rc_gnss_step(&mut a, 3004, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3005, rc_sw(1000, 2000, 1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
}

#[test]
fn an_empty_switch_band_refuses_arming() {
    for (lo, hi) in [("RC_KILL_LO", "RC_KILL_HI"), ("RC_RTL_LO", "RC_RTL_HI")] {
        let (a, o) = gcs_arm(Config::sitl(), |a| {
            for (name, v) in [("RC_RTL_CH", 7), ("RC_KILL_CH", 8), (lo, 2000), (hi, 1500)] {
                a.params
                    .set(&ParamId::from_name(name), ParamValue::I32(v), false)
                    .unwrap();
            }
        });
        assert!(
            refused(&o, RejectReason::RcChannels),
            "{lo}: {:?}",
            o.events
        );
        assert_eq!(a.mode(), FlightMode::Disarmed);
    }
}

#[test]
fn without_fresh_rc_neither_band_switch_is_on() {
    let mut a = banded((1700, 2100), (1700, 2100));
    assert_eq!(bands_at(&mut a, 2000), (true, Some(true)));
    // A stale frame (older than RC_TIMEOUT_T) is no switch position.
    a.rc_fresh = false;
    assert!(!a.kill_switch_on());
    let rc = a.params.rc;
    assert_eq!(a.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us), None);
    // The receiver's own failsafe flag likewise.
    let mut r = rc_sw(1000, 1000, 1000, 2000, 2000);
    r.link.failsafe = true;
    a.rc = Some(r);
    a.rc_fresh = true;
    assert!(!a.kill_switch_on());
    assert_eq!(a.band_switch(rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us), None);
}

#[test]
fn manual_cannot_override_a_forced_fence_action() {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE6"),
            core_types::ParamValue::I32(1),
            false,
        )
        .unwrap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Outside the fence in the air, the action in force.
    a.landed = false;
    a.fence_forced = true;
    let denied = |q: &EventQueue| {
        q.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::ComplianceDenied,
            }
        })
    };
    // The mode switch to Manual.
    let o = rc_step(&mut a, 502, rc8(1600, 2000, 2000));
    assert!(denied(&o.events));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A ground station SetMode(Manual).
    let mut q = EventQueue::default();
    a.handle_command(
        t(503_000),
        &cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::Manual),
        ),
        &mut q,
    );
    assert!(denied(&q));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // In the SafetyOverride landing the fence forced: no operator mode.
    a.mode = FlightMode::SafetyOverride;
    for m in [
        FlightMode::Manual,
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::PositionHold,
    ] {
        let mut q = EventQueue::default();
        a.handle_command(
            t(504_000),
            &cmd(CommandSource::GroundStation, Command::SetMode(m)),
            &mut q,
        );
        assert!(denied(&q), "{m:?}");
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "{m:?}");
    }
}

#[test]
fn flight_without_remote_id_is_the_regulated_profile_less_that_one_requirement() {
    let open = core_types::ComplianceConfig::without_remote_id();
    let strict = core_types::ComplianceConfig::regulated();
    assert!(strict.remote_id_required && !open.remote_id_required);
    assert!(!open.bench_profile, "no motor cap, no time limit");
    assert_eq!(
        core_types::ComplianceConfig {
            remote_id_required: true,
            ..open
        },
        strict
    );
    // The requirement is on unless somebody turned it off.
    assert_eq!(
        Params::DEFS[Params::DEFAULT
            .index_of(&ParamId::from_name("RID_REQUIRED"))
            .unwrap()]
        .param
        .default,
        ParamValue::Bool(true)
    );
    assert!(
        Params::DEFS[Params::DEFAULT
            .index_of(&ParamId::from_name("RID_REQUIRED"))
            .unwrap()]
        .param
        .disarmed_only
    );
}

#[test]
fn the_bench_profile_texts_name_the_cap_in_force() {
    // The cap is defined once (`BENCH_MOTOR_MAX`); the parameter's own
    // description is a literal and must follow it.
    assert_eq!(BENCH_MOTOR_MAX_PCT, 50);
    let doc = Params::DEFS[Params::DEFAULT
        .index_of(&ParamId::from_name("BENCH_PROFILE"))
        .unwrap()]
    .param
    .doc;
    assert!(doc.contains("50 %"), "{doc}");
    assert_eq!(BENCH_ARM_LIMIT.as_micros(), 60_000_000);
    assert!(doc.contains("60 s"), "{doc}");
}

#[test]
fn the_bench_limit_scales_so_motor_differences_stay_visible() {
    assert_eq!(bench_scale(0.0), 0.0);
    assert_eq!(bench_scale(IDLE_CMD), IDLE_CMD);
    assert!((bench_scale(1.0) - BENCH_MOTOR_MAX).abs() < 1e-6);
    // Two motors the controller wants apart stay apart (cutting at the cap
    // made both the cap).
    let (a, b) = (bench_scale(0.7), bench_scale(0.8));
    assert!(a < b && b <= BENCH_MOTOR_MAX, "{a} {b}");
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(bench_scale(bad), 0.0, "{bad}");
    }
}

/// A SITL autopilot whose IMU says it lies at `roll` (rad) on the ground.
fn tilted(roll: f32) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    for k in 0..800u64 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(
            0.0,
            9.806_65 * libm::sinf(roll),
            -9.806_65 * libm::cosf(roll),
        );
        let _ = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
    }
    a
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
fn manual_mode_commands_rates_from_the_sticks() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    a.handle_command(
        t(502_000),
        &cmd(CommandSource::Rc, Command::SetMode(FlightMode::Manual)),
        &mut EventQueue::default(),
    );
    assert_eq!(a.mode(), FlightMode::Manual);
    a.landed = false;
    // Roll right at mid throttle: the right motors (front right 0, rear
    // right 3) slow down, the left ones speed up.
    let mut r = rc8(1550, 2000, 1000);
    r.channels[0] = 1800;
    let mut o = Outputs::default();
    for k in 503..520 {
        o = rc_step(&mut a, k, r);
    }
    let m = o.actuators.motors;
    assert_eq!(o.control_mode, ControlMode::RateControl);
    assert!(m[1] > m[0] && m[2] > m[3], "{m:?}");
}

#[test]
fn expo_keeps_the_ends_and_softens_the_centre() {
    assert_eq!(expo(1.0, 0.7), 1.0);
    assert_eq!(expo(-1.0, 0.7), -1.0);
    assert_eq!(expo(0.0, 0.7), 0.0);
    assert!((expo(0.5, 0.0) - 0.5).abs() < 1e-6, "0 is linear");
    assert!(expo(0.5, 1.0) < 0.2, "1 is cubic: 0.125");
    assert!(expo(0.3, 0.5) < 0.3);
}

#[test]
fn manual_pitch_forward_raises_the_rear_motors() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    a.handle_command(
        t(502_000),
        &cmd(CommandSource::Rc, Command::SetMode(FlightMode::Manual)),
        &mut EventQueue::default(),
    );
    assert_eq!(a.mode(), FlightMode::Manual);
    a.landed = false;
    // Pitch stick forward: nose down, so the rear motors (rear left 1,
    // rear right 3) speed up and the front ones (front right 0, front
    // left 2) slow down.
    let mut r = rc8(1550, 2000, 1000);
    r.channels[1] = 1800;
    let mut o = Outputs::default();
    for k in 503..520 {
        o = rc_step(&mut a, k, r);
    }
    let m = o.actuators.motors;
    assert_eq!(o.control_mode, ControlMode::RateControl);
    assert!(m[1] > m[2] && m[3] > m[0], "{m:?}");
}

/// One step of a vehicle whose IMU says it lies at `roll` (rad).
fn tilted_step(a: &mut Autopilot, k: u64, roll: f32, r: RcInput) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(
        0.0,
        9.806_65 * libm::sinf(roll),
        -9.806_65 * libm::cosf(roll),
    );
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

#[test]
fn manual_collective_is_the_stick_whatever_the_attitude() {
    let roll = 0.4;
    let mut a = tilted(roll);
    let _ = tilted_step(&mut a, 800, roll, rc8(1000, 1000, 1000));
    let _ = tilted_step(&mut a, 801, roll, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    // Stabilize tilts the thrust up to keep its vertical part; the
    // collective is the normalised motor command (ADR-0030).
    let o = tilted_step(&mut a, 802, roll, rc8(1500, 2000, 1000));
    let stab = -o.demanded_wrench.force_n.z;
    assert!(stab > 0.5 * 1.05, "{stab}");
    // Manual (rate mode, as PX4 Acro) passes the stick straight through.
    a.handle_command(
        t(803_000),
        &cmd(CommandSource::Rc, Command::SetMode(FlightMode::Manual)),
        &mut EventQueue::default(),
    );
    for k in 803..810 {
        let o = tilted_step(&mut a, k, roll, rc8(1500, 2000, 1000));
        assert_eq!(o.mode, FlightMode::Manual);
        let c = -o.demanded_wrench.force_n.z;
        let want = 0.5;
        assert!((c - want).abs() < 1e-3 * want, "step {k}: {c} != {want}");
    }
}

/// Armed in the air in `mode` at step 500 with a converged estimate.
fn flying_in(mode: FlightMode) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    if mode != FlightMode::Stabilize {
        a.handle_command(
            t(502_000),
            &cmd(CommandSource::Rc, Command::SetMode(mode)),
            &mut EventQueue::default(),
        );
    }
    assert_eq!(a.mode(), mode);
    a.landed = false;
    a
}

/// Steps with gyro readings beyond any gyro's range: implausible, they
/// leave the attitude estimate invalid.
fn saturate_gyro(a: &mut Autopilot, from: u64, n: u64) {
    for k in from..from + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(100.0, 0.0, 0.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let _ = a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        );
    }
}

#[test]
fn manual_keeps_flying_without_an_attitude_estimate_but_not_without_the_gyro() {
    // Stabilize needs the attitude: its loss is a failsafe.
    let mut a = flying_in(FlightMode::Stabilize);
    saturate_gyro(&mut a, 502, 20);
    assert!(
        !a.estimator
            .state(t(521_000))
            .flags
            .supports_attitude_control()
    );
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // Manual (rate mode) flies on the gyro: it carries on.
    let mut a = flying_in(FlightMode::Manual);
    saturate_gyro(&mut a, 503, 20);
    assert!(
        !a.estimator
            .state(t(522_000))
            .flags
            .supports_attitude_control()
    );
    let o = rc_step(&mut a, 523, rc8(1600, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Manual);
    assert_eq!(o.control_mode, ControlMode::RateControl);
    // No plausible gyro reading (the last was at 523 ms): past 50 ms the
    // gyro is silent, Manual gets no torque from its stale reading, and a
    // second after the last plausible one the vehicle is disarmed (PX4:
    // stale rates after 1 s; DL267).
    saturate_gyro(&mut a, 524, 50);
    assert_eq!(a.mode(), FlightMode::Manual);
    saturate_gyro(&mut a, 574, 1);
    assert!(a.imu_lost());
    assert_eq!(a.mode(), FlightMode::Manual);
    saturate_gyro(&mut a, 575, 948);
    assert_eq!(a.mode(), FlightMode::Manual);
    saturate_gyro(&mut a, 1523, 2);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // No IMU at all is the same.
    let mut a = flying_in(FlightMode::Manual);
    let o = a.step(
        t(700_000),
        &Inputs {
            rc: Some(rc8(1600, 2000, 1000)),
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), FlightMode::Manual);
    assert_eq!(o.demanded_wrench.torque_nm, Vec3::ZERO);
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

/// `rc_step` with commands: RC at mid throttle with the arm switch high.
fn flying_step(a: &mut Autopilot, k: u64, commands: &[StampedCommand]) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(rc8(1500, 2000, 1000)),
            commands,
            ..Inputs::empty()
        },
    )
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

/// An RC step with the platform holding the motor outputs (or not).
fn held_step(a: &mut Autopilot, k: u64, r: RcInput, held: bool, c: &[StampedCommand]) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(r),
            commands: c,
            motor_outputs_held: held,
            ..Inputs::empty()
        },
    )
}

#[test]
fn held_motor_outputs_refuse_every_arm_and_release_lets_it_through() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = held_step(&mut a, 500, rc8(1000, 1000, 1000), true, &[]);
    // The arm switch's rising edge while an ESC link session runs.
    let o = held_step(&mut a, 501, rc8(1000, 2000, 1000), true, &[]);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::OutputsHeld
        }));
    // The ground station is refused the same way.
    let o = held_step(
        &mut a,
        502,
        rc8(1000, 1000, 1000),
        true,
        &[cmd(CommandSource::GroundStation, Command::Arm)],
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::OutputsHeld
        }));
    // Released: the next rising edge arms.
    let _ = held_step(&mut a, 503, rc8(1000, 1000, 1000), false, &[]);
    let _ = held_step(&mut a, 504, rc8(1000, 2000, 1000), false, &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// An RC step carrying ESC replies (`periods`: one per output, 0 = no
/// reply), or none.
fn rpm_step(a: &mut Autopilot, k: u64, r: RcInput, periods: Option<&[u16]>) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let sample = periods.map(|p| {
        let mut period_us = [0u16; core_types::MAX_ESC_OUTPUTS];
        period_us[..p.len()].copy_from_slice(p);
        core_types::EscRpmSample {
            t: ts,
            n: u8::try_from(p.len()).unwrap(),
            period_us,
        }
    });
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(r),
            esc_rpm: sample.as_slice(),
            ..Inputs::empty()
        },
    )
}

fn refused_for_esc_rpm(o: &Outputs) -> bool {
    events(o).any(|e| {
        e == Event::ArmRejected {
            reason: RejectReason::NoEscRpm,
        }
    })
}

#[test]
fn bidirectional_dshot_without_every_esc_answering_refuses_arming() {
    let mut c = Config::sitl();
    let _ = c.params.set(
        &core_types::ParamId::from_name("MOT_BIDIR"),
        core_types::ParamValue::I32(1),
        false,
    );
    let mut a = Autopilot::new(c);
    let _ = run_still(&mut a, 0, 500, 0.0);
    let stopped = core_types::ESC_PERIOD_STOPPED_US;
    // No reply at all (an ESC without bidirectional DShot): refused.
    let _ = rpm_step(&mut a, 500, rc8(1000, 1000, 1000), None);
    let o = rpm_step(&mut a, 501, rc8(1000, 2000, 1000), None);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(refused_for_esc_rpm(&o));
    // Three of four answer: still refused.
    let partial = [stopped, stopped, 0, stopped];
    let _ = rpm_step(&mut a, 502, rc8(1000, 1000, 1000), Some(&partial));
    let o = rpm_step(&mut a, 503, rc8(1000, 2000, 1000), Some(&partial));
    assert!(refused_for_esc_rpm(&o));
    // All four answered, but more than 500 ms ago: refused.
    let all = [stopped; 4];
    let _ = rpm_step(&mut a, 504, rc8(1000, 1000, 1000), Some(&all));
    for k in 505..=1100 {
        let _ = rpm_step(&mut a, k, rc8(1000, 1000, 1000), None);
    }
    let o = rpm_step(&mut a, 1101, rc8(1000, 2000, 1000), None);
    assert!(refused_for_esc_rpm(&o));
    // Every ESC answered just now: the arm goes through.
    let _ = rpm_step(&mut a, 1102, rc8(1000, 1000, 1000), Some(&all));
    let _ = rpm_step(&mut a, 1103, rc8(1000, 2000, 1000), None);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn unidirectional_dshot_needs_no_esc_reply_to_arm() {
    // MOT_BIDIR 0 (default): replies, or none, change nothing.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rpm_step(&mut a, 500, rc8(1000, 1000, 1000), None);
    let _ = rpm_step(&mut a, 501, rc8(1000, 2000, 1000), None);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn the_gyro_rpm_notch_follows_the_escs_only_when_enabled() {
    // 1000 us per electrical revolution, 14 poles: 143 Hz rotor, three
    // harmonics on 4 motors (the third, 429 Hz, under 0.45 · 1 kHz).
    let spinning = [1000_u16; 4];
    // GYRO_RPM_EN 0 (default): replies leave the gyro alone.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 10, 0.0);
    let _ = rpm_step(&mut a, 10, rc8(1000, 1000, 1000), Some(&spinning));
    assert_eq!(a.att_ctrl.rpm_notch().active(), 0);
    // Enabled: every notch runs, and goes out once the replies stop.
    let mut c = Config::sitl();
    let _ = c.params.set(
        &core_types::ParamId::from_name("GYRO_RPM_EN"),
        core_types::ParamValue::I32(1),
        false,
    );
    let mut a = Autopilot::new(c);
    let _ = run_still(&mut a, 0, 10, 0.0);
    let _ = rpm_step(&mut a, 10, rc8(1000, 1000, 1000), Some(&spinning));
    assert_eq!(a.att_ctrl.rpm_notch().active(), 12);
    for k in 11..=200 {
        let _ = rpm_step(&mut a, k, rc8(1000, 1000, 1000), None);
    }
    assert_eq!(a.att_ctrl.rpm_notch().active(), 0);
}

/// An RC step with the platform's control loop overloaded (or not).
fn load_step(
    a: &mut Autopilot,
    k: u64,
    r: RcInput,
    overloaded: bool,
    c: &[StampedCommand],
) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(r),
            commands: c,
            system_overloaded: overloaded,
            ..Inputs::empty()
        },
    )
}

fn refused_as_overloaded(o: &Outputs) -> bool {
    events(o).any(|e| {
        e == Event::ArmRejected {
            reason: RejectReason::SystemOverloaded,
        }
    })
}

#[test]
fn an_overloaded_loop_refuses_the_arm_switch() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = load_step(&mut a, 500, rc8(1000, 1000, 1000), true, &[]);
    let o = load_step(&mut a, 501, rc8(1000, 2000, 1000), true, &[]);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(refused_as_overloaded(&o));
}

#[test]
fn an_overloaded_loop_refuses_the_ground_station_arm() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let o = load_step(
        &mut a,
        500,
        rc8(1000, 1000, 1000),
        true,
        &[cmd(CommandSource::GroundStation, Command::Arm)],
    );
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(refused_as_overloaded(&o));
}

#[test]
fn arming_works_again_once_the_overload_clears() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = load_step(&mut a, 500, rc8(1000, 1000, 1000), true, &[]);
    let _ = load_step(&mut a, 501, rc8(1000, 2000, 1000), true, &[]);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    // The flag clears; the switch is cycled and the next rising edge arms.
    let _ = load_step(&mut a, 502, rc8(1000, 1000, 1000), false, &[]);
    let o = load_step(&mut a, 503, rc8(1000, 2000, 1000), false, &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(!refused_as_overloaded(&o));
}

#[test]
fn an_overload_while_armed_does_not_disarm() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = load_step(&mut a, 500, rc8(1000, 1000, 1000), false, &[]);
    let _ = load_step(&mut a, 501, rc8(1000, 2000, 1000), false, &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    for k in 502..1502 {
        let o = load_step(&mut a, k, rc8(1000, 2000, 1000), true, &[]);
        assert!(!refused_as_overloaded(&o));
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// `n` disarmed steps from step `k0` with this gyro reading: whether a
/// calibration ended, and how.
fn gyro_steps(
    a: &mut Autopilot,
    k0: u64,
    n: u64,
    gyro: impl Fn(u64) -> Vec3,
) -> (Option<bool>, Outputs) {
    let mut result = None;
    let mut last = Outputs::default();
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(gyro(k));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            if let Event::GyroCalibration { ok } = e {
                assert!(result.is_none(), "one result per calibration");
                result = Some(ok);
            }
        }
        last = o;
    }
    (result, last)
}

fn start_gyro_cal(a: &mut Autopilot, k: u64) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            commands: &[cmd(CommandSource::GroundStation, Command::CalibrateGyro)],
            ..Inputs::empty()
        },
    )
}

#[test]
fn a_gyro_calibration_on_a_still_vehicle_takes_the_new_bias() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    // The sensor has drifted since the start-up measured it.
    let drift = Vec3::new(0.02, -0.01, 0.015);
    let _ = start_gyro_cal(&mut a, 500);
    let (result, o) = gyro_steps(&mut a, 501, 2100, |_| drift);
    assert_eq!(result, Some(true));
    let st = o.state;
    assert!(
        (st.gyro_bias_rps - drift).max_abs() < 3e-3,
        "{:?}",
        st.gyro_bias_rps
    );
    assert!(st.gyro_rps.max_abs() < 3e-3, "the rate reads zero again");
}

#[test]
fn a_gyro_calibration_fails_when_the_vehicle_is_moved() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = start_gyro_cal(&mut a, 500);
    // Someone turns the frame half way through.
    let (moved, _) = gyro_steps(&mut a, 501, 2100, |k| {
        if (1200..1400).contains(&k) {
            Vec3::new(0.5, 0.0, 0.0)
        } else {
            Vec3::ZERO
        }
    });
    assert_eq!(moved, Some(false));
}

#[test]
fn a_gyro_calibration_is_refused_while_armed() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let o = flying_step(
        &mut a,
        502,
        &[cmd(CommandSource::GroundStation, Command::CalibrateGyro)],
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::NotDisarmed
        }));
}

/// `n` disarmed steps from step `k0` at rest with this raw accelerometer
/// reading; every event.
fn accel_steps(a: &mut Autopilot, k0: u64, n: u64, accel: Vec3) -> (u8, Option<bool>) {
    let (mut sides, mut end) = (0, None);
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = accel;
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            match e {
                Event::AccelCalSide { done, .. } => sides = done,
                Event::AccelCalibration { ok } => end = Some(ok),
                _ => {}
            }
        }
    }
    (sides, end)
}

fn start_accel_cal(a: &mut Autopilot, k: u64) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            commands: &[cmd(CommandSource::GroundStation, Command::CalibrateAccel)],
            ..Inputs::empty()
        },
    )
}

/// What a sensor with this offset and scale reads for a true specific
/// force (the calibration model is `true = (raw - offset) * scale`).
fn raw_accel(truth: Vec3, offset: Vec3, scale: Vec3) -> Vec3 {
    Vec3::new(
        truth.x / scale.x + offset.x,
        truth.y / scale.y + offset.y,
        truth.z / scale.z + offset.z,
    )
}

#[test]
fn the_six_side_calibration_finds_offset_and_scale() {
    const G: f32 = 9.806_65;
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let offset = Vec3::new(0.25, -0.4, 0.6);
    let scale = Vec3::new(1.02, 0.97, 1.05);
    let _ = start_accel_cal(&mut a, 500);
    // Level, nose up, nose down, left, right, upside down: any order.
    let sides = [
        Vec3::new(0.0, 0.0, -G),
        Vec3::new(G, 0.0, 0.0),
        Vec3::new(-G, 0.0, 0.0),
        Vec3::new(0.0, G, 0.0),
        Vec3::new(0.0, -G, 0.0),
        Vec3::new(0.0, 0.0, G),
    ];
    let mut k = 501;
    let mut end = None;
    for (i, side) in sides.iter().enumerate() {
        let (done, e) = accel_steps(&mut a, k, 1200, raw_accel(*side, offset, scale));
        k += 1200;
        if i < 5 {
            assert_eq!(
                done.count_ones() as usize,
                i + 1,
                "side {i} is measured once"
            );
            assert_eq!(e, None);
        }
        end = e;
    }
    assert_eq!(end, Some(true));
    let got_o = a.params().accel_cal.offset();
    let got_s = a.params().accel_cal.scale();
    assert!((got_o - offset).max_abs() < 1e-3, "{got_o:?}");
    assert!((got_s - scale).max_abs() < 1e-3, "{got_s:?}");
}

#[test]
fn a_side_is_not_measured_while_the_vehicle_is_turned_or_tilted() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = start_accel_cal(&mut a, 500);
    // 45 degrees between two sides: no side.
    let (done, end) = accel_steps(&mut a, 501, 1500, Vec3::new(6.9, 0.0, -6.9));
    assert_eq!((done, end), (0, None));
    // Turning: the gyro says so.
    let mut done = 0;
    for k in 2001..3500 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(0.5, 0.0, 0.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            if let Event::AccelCalSide { done: d, .. } = e {
                done = d;
            }
        }
    }
    assert_eq!(done, 0);
}

#[test]
fn an_accel_calibration_with_no_progress_times_out_and_changes_nothing() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = start_accel_cal(&mut a, 500);
    let (done, _) = accel_steps(&mut a, 501, 1200, Vec3::new(0.0, 0.0, -9.9));
    assert_eq!(done, 1, "level is measured");
    let (_, end) = accel_steps(&mut a, 1701, 61_000, Vec3::new(0.0, 0.0, -9.9));
    assert_eq!(end, Some(false));
    assert_eq!(a.params().accel_cal.offset(), Vec3::ZERO);
}

// ------------------------------------------------- compass calibration

/// Earth field (Gauss) in NED, northern mid-latitudes.
const EARTH_G: Vec3 = Vec3::new(0.21, 0.02, 0.43);

/// Runs the compass calibration from step `k0` for at most `n` steps (1
/// kHz, a compass sample every 20th step) while the vehicle is tumbled;
/// `raw` turns the true body field at step `k` into the chip's reading.
/// The IMU stays still (the calibration does not use it). Returns the
/// octants reported and the end.
fn mag_cal_steps(
    a: &mut Autopilot,
    k0: u64,
    n: u64,
    raw: impl Fn(u64, Vec3) -> Vec3,
) -> (u8, Option<(MagCalOutcome, u16)>) {
    use core_math::QuatExt as _;
    let (mut done, mut end) = (0, None);
    for k in k0..k0 + n {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        #[allow(clippy::cast_precision_loss, reason = "test time")]
        let sec = (k - k0) as f32 * 0.001;
        let q = core_types::Quat::from_euler(sec * 1.3, 1.4 * libm::sinf(sec * 0.37), sec * 0.9);
        let mag = [core_types::MagSample {
            t: ts,
            id: SensorId(0),
            field_gauss: raw(k, q.rotate_inv(EARTH_G)),
        }];
        let commands = [cmd(CommandSource::GroundStation, Command::CalibrateMag)];
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                mag: if (k - k0).is_multiple_of(20) {
                    &mag
                } else {
                    &[]
                },
                commands: if k == k0 { &commands } else { &[] },
                ..Inputs::empty()
            },
        );
        for e in events(&o) {
            match e {
                Event::MagCalProgress { done: d } => done = d,
                Event::MagCalibration { outcome, field_mg } => end = Some((outcome, field_mg)),
                _ => {}
            }
        }
        if end.is_some() {
            break;
        }
    }
    (done, end)
}

#[test]
fn the_compass_calibration_finds_the_hard_iron_and_writes_it() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let offset = Vec3::new(0.15, -0.07, 0.22);
    let gain = Vec3::new(1.04, 0.97, 1.0);
    let (done, end) = mag_cal_steps(&mut a, 500, 120_000, |_, b| {
        Vec3::new(b.x * gain.x, b.y * gain.y, b.z * gain.z) + offset
    });
    assert_eq!(
        done, 0xFF,
        "every octant reported, the last with the result"
    );
    let Some((MagCalOutcome::Done, mg)) = end else {
        panic!("{end:?}");
    };
    assert!((400..560).contains(&mg), "{mg} mG");
    let got = a.params().mag_cal.offset();
    assert!((got - offset).max_abs() < 0.01, "{got:?}");
    let sc = a.params().mag_cal.scale();
    // The product of scale and gain is the same on every axis.
    let k = sc.x * gain.x;
    assert!((sc.y * gain.y - k).abs() < 0.01 && (sc.z * gain.z - k).abs() < 0.01);
}

#[test]
fn a_compass_calibration_with_a_moving_magnet_is_refused_and_changes_nothing() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let (_, end) = mag_cal_steps(&mut a, 500, 120_000, |k, b| {
        #[allow(clippy::cast_precision_loss, reason = "test time")]
        let s = k as f32 * 0.001;
        b + Vec3::new(0.2 * libm::sinf(s * 0.5), 0.0, 0.15 * libm::cosf(s * 0.3))
    });
    assert_eq!(end, Some((MagCalOutcome::BadFit, 0)));
    assert_eq!(a.params().mag_cal.offset(), Vec3::ZERO);
    assert_eq!(a.params().mag_cal.scale(), Vec3::new(1.0, 1.0, 1.0));
}

#[test]
fn a_compass_calibration_that_is_not_turned_times_out() {
    let mut a = ap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    // Sitting on the desk: one reading, again and again.
    let (done, end) = mag_cal_steps(&mut a, 500, 130_000, |_, _| EARTH_G);
    assert_eq!(end, Some((MagCalOutcome::TimedOut, 0)));
    assert_ne!(done, 0xFF);
}

#[test]
fn a_compass_calibration_is_refused_while_armed_and_twice() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let start = [cmd(CommandSource::GroundStation, Command::CalibrateMag)];
    let o = flying_step(&mut a, 500, &start);
    assert!(!events(&o).any(|e| matches!(e, Event::CommandRejected { .. })));
    let o = flying_step(&mut a, 501, &start);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::AlreadyInState
        }));
    // Arming ends it (the step after the arm: sensors come first).
    let _ = rc_step(&mut a, 502, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 503, rc8(1000, 2000, 1000));
    assert!(a.mode().allows_armed());
    let o = flying_step(&mut a, 504, &[]);
    assert!(events(&o).any(|e| e
        == Event::MagCalibration {
            outcome: MagCalOutcome::Cancelled,
            field_mg: 0
        }));
    let o = flying_step(&mut a, 505, &start);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::NotDisarmed
        }));
}

#[test]
fn the_stored_compass_calibration_reaches_the_estimator() {
    // Hard iron of 0.3 G on y turns a level, north-facing vehicle's
    // heading by about 55 degrees; with MAG_OFF_Y set it is north again.
    use core_math::QuatExt as _;
    let heading_after = |off: f32| {
        let mut a = ap();
        let set = ParamUpdate {
            t: Timestamp::ZERO,
            id: ParamId::from_name("MAG_OFF_Y"),
            value: ParamValue::F32(off),
        };
        let mut o = Outputs::default();
        for k in 0..3000u64 {
            let ts = t(k * 1000);
            let mut s = imu(Vec3::ZERO);
            s.t = ts;
            let mag = [core_types::MagSample {
                t: ts,
                id: SensorId(0),
                field_gauss: Vec3::new(0.21, 0.3, 0.43),
            }];
            o = a.step(
                ts,
                &Inputs {
                    imu: &[s],
                    mag: if k.is_multiple_of(20) { &mag } else { &[] },
                    params: if k == 0 {
                        core::slice::from_ref(&set)
                    } else {
                        &[]
                    },
                    ..Inputs::empty()
                },
            );
        }
        o.state.att.to_euler().z
    };
    let raw = heading_after(0.0).abs();
    let fixed = heading_after(0.3).abs();
    assert!(raw > 0.3, "uncalibrated heading {raw}");
    assert!(fixed < 0.05, "calibrated heading {fixed}");
}

// ------------------------------------------------- Land ("land here, now")

/// A SITL autopilot with position, armed by the switch with the mode
/// switch at `mode_us`, in the air from step 3003.
fn flying_with_position(mode_us: u16) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    let (_, o) = run_still(&mut a, 0, 3000, 0.0);
    assert!(o.state.flags.supports_position_control());
    let _ = rc_gnss_step(&mut a, 3000, rc8(1000, 1000, mode_us), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc8(1000, 2000, mode_us), &[]);
    let _ = rc_gnss_step(&mut a, 3002, rc8(1500, 2000, mode_us), &[]);
    assert!(a.mode().allows_armed());
    a.landed = false;
    a
}

fn land_cmd(source: CommandSource) -> [StampedCommand; 2] {
    [
        cmd(source, Command::Land),
        cmd(source, Command::SetMode(FlightMode::Land)),
    ]
}

#[test]
fn land_is_refused_while_disarmed_as_not_armed() {
    // Before and after the estimate is ready: the reason is the same.
    let mut fresh = ap();
    let mut ready = Autopilot::new(Config::sitl());
    let _ = run_still(&mut ready, 0, 3000, 0.0);
    for (a, k) in [(&mut fresh, 1u64), (&mut ready, 3000)] {
        for source in [CommandSource::GroundStation, CommandSource::Rc] {
            for c in land_cmd(source) {
                let o = a.step(
                    t(k * 1000),
                    &Inputs {
                        commands: &[c],
                        ..Inputs::empty()
                    },
                );
                assert!(
                    events(&o).any(|e| e
                        == Event::CommandRejected {
                            reason: RejectReason::NotArmed
                        }),
                    "{c:?}"
                );
                assert_eq!(a.mode(), FlightMode::Disarmed);
            }
        }
    }
}

#[test]
fn land_from_every_flying_mode_is_accepted() {
    for (mode_us, from) in [(1000, FlightMode::Stabilize), (1500, FlightMode::AltHold)] {
        for c in land_cmd(CommandSource::GroundStation) {
            let mut a = flying_with_position(mode_us);
            assert_eq!(a.mode(), from);
            let o = rc_gnss_step(&mut a, 3003, rc8(1500, 2000, mode_us), &[c]);
            assert!(
                events(&o).any(|e| e
                    == Event::ModeChanged {
                        from,
                        to: FlightMode::Land
                    }),
                "{from:?} {c:?}"
            );
        }
    }
    // From PositionHold, Return and a failsafe hold too.
    for from in [
        FlightMode::PositionHold,
        FlightMode::ReturnToLaunch,
        FlightMode::SafetyOverride,
    ] {
        let mut a = flying_with_position(1000);
        if from == FlightMode::SafetyOverride {
            a.enter_failsafe(t(3_002_500), true, &mut EventQueue::default());
        } else {
            a.handle_command(
                t(3_002_500),
                &cmd(CommandSource::GroundStation, Command::SetMode(from)),
                &mut EventQueue::default(),
            );
        }
        assert_eq!(a.mode(), from);
        let _ = rc_gnss_step(
            &mut a,
            3003,
            rc8(1500, 2000, 1000),
            &[cmd(CommandSource::GroundStation, Command::Land)],
        );
        assert_eq!(a.mode(), FlightMode::Land, "{from:?}");
    }
}

#[test]
fn land_descends_detects_the_touchdown_and_disarms() {
    let mut a = flying_with_position(1500);
    let o = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1500),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    assert_eq!(a.mode(), FlightMode::Land);
    assert!(o.is_armed());
    // Asking again is "already so".
    let o = rc_gnss_step(
        &mut a,
        3004,
        rc8(1500, 2000, 1500),
        &[cmd(CommandSource::Rc, Command::SetMode(FlightMode::Land))],
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::AlreadyInState
        }));
    // The still IMU is a vehicle on the ground: the touchdown suspicion,
    // the thrust ramp, landed, and the disarm 1 s later, as in the
    // failsafe landing. The mode switch at the same position and the RC
    // link do not take it out of Land.
    let mut disarmed_at = None;
    for k in 3005..7000 {
        let o = rc_gnss_step(&mut a, k, rc8(1500, 2000, 1500), &[]);
        if !o.is_armed() {
            disarmed_at = Some(k);
            break;
        }
        assert_eq!(a.mode(), FlightMode::Land, "step {k}");
    }
    let k = disarmed_at.expect("did not disarm");
    // 300 ms confirm + 700 ms ramp + 1 s on the ground.
    assert!((5000..5200).contains(&k), "disarmed at step {k}");
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn the_pilot_leaves_land_with_the_mode_switch_or_a_command() {
    // A ground station Land; the mode switch's next change takes over.
    let mut a = flying_with_position(1000);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1000),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    let _ = rc_gnss_step(&mut a, 3004, rc8(1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::Land);
    let _ = rc_gnss_step(&mut a, 3005, rc8(1500, 2000, 1500), &[]);
    assert_eq!(a.mode(), FlightMode::AltHold);
    // A command.
    let mut a = flying_with_position(1000);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1000),
        &[cmd(CommandSource::GroundStation, Command::Land)],
    );
    let _ = rc_gnss_step(
        &mut a,
        3004,
        rc8(1500, 2000, 1000),
        &[cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::PositionHold),
        )],
    );
    assert_eq!(a.mode(), FlightMode::PositionHold);
}

#[test]
fn land_is_a_mode_switch_slot() {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE4"),
            core_types::ParamValue::I32(7),
            false,
        )
        .unwrap();
    assert_eq!(params::mode_from_code(7), Some(FlightMode::Land));
    let _ = run_still(&mut a, 0, 3000, 0.0);
    let _ = rc_gnss_step(&mut a, 3000, rc8(1000, 1000, 1000), &[]);
    let _ = rc_gnss_step(&mut a, 3001, rc8(1000, 2000, 1000), &[]);
    a.landed = false;
    let _ = rc_gnss_step(&mut a, 3002, rc8(1500, 2000, 1500), &[]);
    assert_eq!(a.mode(), FlightMode::Land);
    let _ = rc_gnss_step(&mut a, 3003, rc8(1500, 2000, 1000), &[]);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // 8 is still no mode.
    assert!(
        a.params
            .set(
                &core_types::ParamId::from_name("RC_MODE4"),
                core_types::ParamValue::I32(8),
                false,
            )
            .is_err()
    );
}

#[test]
fn a_fence_forced_landing_cannot_be_left_not_even_for_land() {
    let mut a = flying_with_position(1000);
    // Outside the fence in the air: the forced SafetyOverride landing.
    a.fence_forced = true;
    a.enter_failsafe(t(3_002_500), false, &mut EventQueue::default());
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    for c in [
        cmd(CommandSource::GroundStation, Command::Land),
        cmd(CommandSource::Rc, Command::SetMode(FlightMode::Land)),
        cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::Stabilize),
        ),
        // Nor for a Return: the configured action stands (ADR-0035).
        cmd(CommandSource::GroundStation, Command::ReturnToLaunch),
        cmd(
            CommandSource::Rc,
            Command::SetMode(FlightMode::ReturnToLaunch),
        ),
    ] {
        let mut q = EventQueue::default();
        a.handle_command(t(3_003_000), &c, &mut q);
        assert!(
            q.iter().any(|(_, e)| e
                == Event::CommandRejected {
                    reason: RejectReason::ComplianceDenied
                }),
            "{c:?}"
        );
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "{c:?}");
    }
    // The mode switch cannot either.
    let _ = rc_gnss_step(&mut a, 3004, rc8(1500, 2000, 1500), &[]);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
}

#[test]
fn a_fence_forced_landing_takes_its_point_where_the_vehicle_stops() {
    // ADR-0035, PX4's behaviour: while the vehicle still moves the landing
    // point rides with it; once it is slow, that point is kept.
    let mut a = flying_with_position(1000);
    a.fence_forced = true;
    a.enter_failsafe(t(3_002_500), false, &mut EventQueue::default());
    a.brake_to_stop = true;
    let mut st = core_types::State {
        pos_ned_m: Vec3::new(40.0, 5.0, -8.0),
        vel_ned_mps: Vec3::new(3.0, 0.5, 0.0),
        ..Default::default()
    };
    let _ = a.position_attitude_setpoint(&st, 0.001, false);
    assert_eq!(a.pos_sp_ne, [40.0, 5.0], "the point follows while braking");
    assert!(a.brake_to_stop);
    st.pos_ned_m = Vec3::new(41.0, 5.2, -8.0);
    st.vel_ned_mps = Vec3::new(0.2, 0.1, 0.0);
    let _ = a.position_attitude_setpoint(&st, 0.001, false);
    assert!(!a.brake_to_stop, "slow: braking is over");
    // From here the point holds while the vehicle moves (the wind).
    st.pos_ned_m = Vec3::new(41.5, 5.0, -8.0);
    let _ = a.position_attitude_setpoint(&st, 0.001, false);
    assert_ne!(a.pos_sp_ne, [41.5, 5.0]);
    // A Return or any other landing does not brake this way.
    a.enter_land(t(3_003_000), &mut EventQueue::default());
    assert!(!a.brake_to_stop);
}

#[test]
fn land_without_a_height_estimate_is_refused() {
    // IMU only: attitude, no height (see the failsafe test above).
    let mut a = Autopilot::new(Config::sitl());
    for k in 0..1500 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let _ = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
    }
    let _ = rc_step(&mut a, 1500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 1501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    let mut q = EventQueue::default();
    a.handle_command(
        t(1_502_000),
        &cmd(CommandSource::GroundStation, Command::Land),
        &mut q,
    );
    assert!(q.iter().any(|(_, e)| e
        == Event::CommandRejected {
            reason: RejectReason::MissingSensorForMode
        }));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn the_mixer_comes_from_the_frame_alone_not_the_model_numbers() {
    // Zero arm length in the vehicle model: the control path takes only the
    // frame and the spin (ADR-0030), so the mixer is the frame's.
    let mut cfg = Config::sitl();
    let mut p = MultirotorParams::quad_x_2kg();
    p.arm_m = 0.0;
    cfg.vehicle = Vehicle::Multirotor(p);
    let a = Autopilot::new(cfg);
    assert!(a.mixer.is_ok());
    assert!((a.authority.x - 2.0).abs() < 1e-4, "{:?}", a.authority);
    assert!((a.authority.z - 4.0).abs() < 1e-4, "{:?}", a.authority);
}

/// Motor spread (highest minus lowest command) after a full roll stick at
/// a low throttle in Manual, with `AIRMODE` = `mode`.
fn roll_spread_with_airmode(mode: i32) -> f32 {
    let mut a = flying_in(FlightMode::Manual);
    assert!(
        a.params
            .set(&ParamId::from_name("AIRMODE"), ParamValue::I32(mode), false)
            .is_ok()
    );
    let mut r = rc8(1030, 2000, 1000);
    r.channels[0] = 2000;
    let mut o = Outputs::default();
    for k in 503..520 {
        o = rc_step(&mut a, k, r);
    }
    let m = o.actuators.active_motors();
    let hi = m.iter().fold(0.0f32, |h, v| h.max(*v));
    let lo = m.iter().fold(1.0f32, |l, v| l.min(*v));
    hi - lo
}

#[test]
fn the_airmode_parameter_decides_whether_thrust_rises_for_roll() {
    // Near idle the default (1) raises the thrust to give the roll; 0
    // keeps the thrust and gives less roll.
    let on = roll_spread_with_airmode(1);
    let off = roll_spread_with_airmode(0);
    assert!(on > 0.1, "{on}");
    assert!(off < 0.5 * on, "{off} vs {on}");
}

/// One step on the desk: still IMU, a barometer (a height estimate, as on
/// the GEPRC board) every 20 ms, and RC frame `r`.
fn desk_step(a: &mut Autopilot, k: u64, r: RcInput) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 90_000.0,
        temp_c: 25.0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            baro: if k.is_multiple_of(20) { &b } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

/// Armed in Stabilize on the desk at step 1502, with or without the bench
/// profile.
pub(super) fn on_the_desk(bench: bool) -> Autopilot {
    let mut cfg = Config::sitl();
    if bench {
        cfg.compliance = core_types::ComplianceConfig::bench();
    }
    let mut a = Autopilot::new(cfg);
    for k in 0..1501 {
        let _ = desk_step(&mut a, k, rc8(1000, 1000, 1000));
    }
    let _ = desk_step(&mut a, 1501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a
}

/// Full right roll at `throttle_us` for `ms` steps: the command difference
/// between the left (rear left 1, front left 2) and right (front right 0,
/// rear right 3) motors after the first step and after the last.
fn desk_roll(a: &mut Autopilot, throttle_us: u16, ms: u64) -> (f32, f32) {
    let mut r = rc8(throttle_us, 2000, 1000);
    r.channels[0] = 2000;
    let side = |o: &Outputs| {
        let m = o.actuators.motors;
        0.5 * (m[1] + m[2]) - 0.5 * (m[0] + m[3])
    };
    let first = side(&desk_step(a, 1502, r));
    let mut last = first;
    for k in 1503..1502 + ms {
        last = side(&desk_step(a, k, r));
    }
    (first, last)
}

#[test]
fn on_the_bench_a_roll_stick_moves_the_motors_at_low_throttle() {
    for thr in [1050, 1300] {
        let mut a = on_the_desk(true);
        // At the bottom of the throttle only airmode leaves room for a
        // roll difference (PX4 MC_AIRMODE 0 lowers the thrust only).
        set_param(&mut a, "AIRMODE", ParamValue::I32(1));
        let (first, last) = desk_roll(&mut a, thr, 1000);
        assert!(a.landed, "{thr}: still on the ground");
        assert!(first > 0.05 && last > 0.05, "{thr}: {first} {last}");
        assert!(
            a.last_actuators
                .active_motors()
                .iter()
                .all(|m| *m <= BENCH_MOTOR_MAX),
            "{thr}: the bench cap stays"
        );
    }
}

#[test]
fn on_the_bench_the_roll_difference_does_not_shrink_and_the_gain_stays() {
    let mut a = on_the_desk(true);
    let (first, last) = desk_roll(&mut a, 1400, 3000);
    assert!(first > 0.05, "{first}");
    assert!(last >= 0.9 * first, "{first} -> {last}");
    assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT);
}

#[test]
fn off_the_bench_the_hover_thrust_is_not_learned_on_the_ground() {
    // Above take-off thrust the vehicle counts as flying, but the hover
    // estimate waits until it is 1 m above where it stood (PX4's rule):
    // on the desk the accelerometer reads 1 g for any thrust.
    let mut a = on_the_desk(false);
    let _ = desk_roll(&mut a, 1500, 2000);
    assert!(!a.landed);
    assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT);
}

/// Every active motor at the idle command.
fn all_at_idle(a: &Autopilot) -> bool {
    let idle = motor_idle(&a.params);
    a.last_actuators
        .active_motors()
        .iter()
        .all(|m| (*m - idle).abs() < 1e-4)
}

#[test]
fn with_launch_control_0_airmode_raises_no_motor_while_landed_with_a_held_stick_error() {
    let mut a = on_the_desk(false);
    set_param(&mut a, "LAUNCH_CTL", ParamValue::Bool(false));
    let (first, last) = desk_roll(&mut a, 1000, 1000);
    assert!(a.landed);
    assert!(first.abs() < 1e-4 && last.abs() < 1e-4, "{first} {last}");
    assert!(all_at_idle(&a), "{:?}", a.last_actuators.active_motors());
}

#[test]
fn with_launch_control_1_a_held_stick_leans_through_p_and_d_and_centring_returns_to_idle() {
    let mut a = on_the_desk(false);
    let (first, last) = desk_roll(&mut a, 1000, 1000);
    assert!(a.landed, "still on the ground");
    // One side rises at zero throttle, and it does not grow with time:
    // nothing integrates against the feet.
    assert!(first > 0.05, "{first}");
    assert!((last - first).abs() < 0.1 * first, "{first} -> {last}");
    assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO);
    let mut back_at_idle = None;
    for k in 2502..2602 {
        let _ = desk_step(&mut a, k, rc8(1000, 2000, 1000));
        if back_at_idle.is_none() && all_at_idle(&a) {
            back_at_idle = Some(k - 2502);
        }
    }
    assert!(back_at_idle.is_some_and(|n| n < 50), "{back_at_idle:?}");
    assert!(all_at_idle(&a), "{:?}", a.last_actuators.active_motors());
}

#[test]
fn with_launch_control_1_the_integrator_is_zero_while_landed_also_above_the_bottom() {
    // The bench GP6 case: a stick held on the ground with the throttle
    // above the bottom wound the integrator up against the feet.
    let mut a = on_the_desk(false);
    let mut r = rc8(1300, 2000, 1000);
    r.channels[0] = 2000;
    for k in 1502..3502 {
        let _ = desk_step(&mut a, k, r);
        assert!(a.landed, "{k}");
        assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO, "{k}");
    }
}

#[test]
fn a_zero_throttle_dive_in_the_air_keeps_airmode_whatever_the_ground_setting() {
    for ground in [true, false] {
        let mut a = flying_in(FlightMode::Manual);
        set_param(&mut a, "LAUNCH_CTL", ParamValue::Bool(ground));
        let mut r = rc8(1000, 2000, 1000);
        r.channels[0] = 2000;
        let mut o = Outputs::default();
        for k in 503..520 {
            o = rc_step(&mut a, k, r);
        }
        assert!(!a.landed, "{ground}");
        let m = o.actuators.active_motors();
        let hi = m.iter().fold(0.0f32, |h, v| h.max(*v));
        let lo = m.iter().fold(1.0f32, |l, v| l.min(*v));
        assert!(hi - lo > 0.1, "{ground}: {}", hi - lo);
    }
}

#[test]
fn without_a_vertical_estimate_8_s_at_the_bottom_of_the_stick_latches_landed_and_clears_the_integrator()
 {
    // No barometer: nothing tells the ground from the air.
    let mut a = flying_in(FlightMode::Stabilize);
    let mut r = rc8(1600, 2000, 1000);
    r.channels[0] = 2000;
    for k in 503..1503 {
        let _ = rc_step(&mut a, k, r);
    }
    assert!(!a.landed);
    assert!(
        a.att_ctrl.integrator().x.abs() > 0.003,
        "{:?}",
        a.att_ctrl.integrator()
    );
    // The stick at the bottom: the integrator is frozen, not reset, in
    // the air (DL343), until 8 s say "on the ground".
    let low = rc8(1000, 2000, 1000);
    for k in 1503..9450 {
        let _ = rc_step(&mut a, k, low);
    }
    assert!(!a.landed, "not before 8 s");
    assert!(a.att_ctrl.integrator().x.abs() > 0.003);
    for k in 9450..9600 {
        let _ = rc_step(&mut a, k, low);
    }
    assert!(a.landed, "landed after 8 s");
    assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// One desk step (as [`desk_step`]) with the body turning at `yaw_rps`
/// about z: the airframe turned by hand.
fn desk_turn_step(a: &mut Autopilot, k: u64, r: RcInput, yaw_rps: f32) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::new(0.0, 0.0, yaw_rps));
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 90_000.0,
        temp_c: 25.0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            baro: if k.is_multiple_of(20) { &b } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

/// On the bench desk (Stabilize, throttle raised): 300 ms of full right
/// yaw stick on an airframe that cannot turn, then 1.5 s centred (the
/// rotor-acceleration term spreads the last increments over up to
/// 0.25 s). The yaw torque demand during the pulse and at the end.
fn desk_yaw_pulse() -> (f32, f32) {
    let mut a = on_the_desk(true);
    let mut r = rc8(1300, 2000, 1000);
    r.channels[3] = 2000;
    let mut during = 0.0;
    for k in 1502..1802 {
        during = desk_step(&mut a, k, r).demanded_wrench.torque_nm.z;
    }
    r.channels[3] = 1500;
    let mut end = 0.0;
    for k in 1802..3302 {
        end = desk_step(&mut a, k, r).demanded_wrench.torque_nm.z;
    }
    (during, end)
}

#[test]
fn a_yaw_stick_pulse_leaves_no_yaw_torque_when_the_vehicle_did_not_turn() {
    // Stabilize holds no heading (DL70): the stick is a yaw rate only.
    let (during, end) = desk_yaw_pulse();
    assert!(during > 1e-3, "the stick asks for a yaw rate: {during}");
    assert!(end.abs() < 0.01 * during, "{during} -> {end}");
}

/// Bench desk, Stabilize: the airframe is turned by hand at 1 rad/s for
/// 0.5 s, then held still for 1 s. The yaw torque demand at the end, and
/// the heading change.
fn desk_hand_turn() -> (f32, f32) {
    let mut a = on_the_desk(true);
    let r = rc8(1300, 2000, 1000);
    let yaw0 = a.estimator.state(t(1_501_000)).att.to_euler().z;
    for k in 1502..2002 {
        let _ = desk_turn_step(&mut a, k, r, 1.0);
    }
    let mut end = 0.0;
    for k in 2002..3002 {
        end = desk_step(&mut a, k, r).demanded_wrench.torque_nm.z;
    }
    let turned = wrap_pi(a.estimator.state(t(3_001_000)).att.to_euler().z - yaw0);
    (end, turned)
}

#[test]
fn a_hand_turned_airframe_gets_no_sustained_yaw_torque() {
    let (end, turned) = desk_hand_turn();
    assert!(turned > 0.3, "the estimate saw the turn: {turned}");
    // Nothing pulls back towards the old heading. What is left is the rate
    // integrator of the turn (it ran: the throttle is above idle), small
    // against what full yaw stick asks for.
    let (full_stick, _) = desk_yaw_pulse();
    assert!(end.abs() < 0.05 * full_stick, "{end} vs {full_stick}");
}

#[test]
fn position_hold_keeps_its_heading_and_stabilize_does_not() {
    // A yaw stick pulse moves the heading target ahead of the (still)
    // airframe; PositionHold keeps that target, Stabilize does not.
    for (mode, held) in [
        (FlightMode::PositionHold, true),
        (FlightMode::Stabilize, false),
    ] {
        let mut a = flying_with_position(1000);
        let _ = rc_gnss_step(
            &mut a,
            3003,
            rc8(1500, 2000, 1000),
            &[cmd(CommandSource::GroundStation, Command::SetMode(mode))],
        );
        assert_eq!(a.mode(), mode);
        let mut r = rc8(1500, 2000, 1000);
        r.channels[3] = 2000;
        for k in 3004..3304 {
            let _ = rc_gnss_step(&mut a, k, r, &[]);
        }
        r.channels[3] = 1500;
        for k in 3304..3404 {
            let _ = rc_gnss_step(&mut a, k, r, &[]);
        }
        let ahead = wrap_pi(a.yaw_sp - a.estimator.state(t(3_403_000)).att.to_euler().z);
        if held {
            assert!(ahead > 0.3, "{mode:?}: {ahead}");
        } else {
            assert!(ahead.abs() < 0.01, "{mode:?}: {ahead}");
        }
    }
}

#[test]
fn a_heading_mode_entered_from_rate_only_stabilize_starts_at_the_current_heading() {
    let mut a = flying_with_position(1000);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1000),
        &[cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::Stabilize),
        )],
    );
    let mut r = rc8(1500, 2000, 1000);
    r.channels[3] = 2000;
    for k in 3004..3304 {
        let _ = rc_gnss_step(&mut a, k, r, &[]);
    }
    let _ = rc_gnss_step(
        &mut a,
        3304,
        rc8(1500, 2000, 1000),
        &[cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::PositionHold),
        )],
    );
    assert_eq!(a.mode(), FlightMode::PositionHold);
    let ahead = wrap_pi(a.yaw_sp - a.estimator.state(t(3_304_000)).att.to_euler().z);
    assert!(ahead.abs() < 0.01, "{ahead}");
}

// ------------------------------------------------ stored hover thrust (B5)

/// Off the bench, armed on the desk, throttle 1600 for `ms` steps counted
/// as in the air (the 1 m rule set aside: the desk cannot rise), then the
/// arm switch low: on a still accelerometer the estimate settles on the
/// collective that holds the desk's 1 g. Returns the disarm step's output.
fn learn_and_disarm(ms: u64) -> (Autopilot, Outputs) {
    let mut a = on_the_desk(false);
    for k in 1502..1502 + ms {
        a.in_air = true;
        let _ = desk_step(&mut a, k, rc8(1600, 2000, 1000));
    }
    assert!(!a.landed);
    let o = desk_step(&mut a, 1502 + ms, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    (a, o)
}

fn learned_hover(o: &Outputs) -> Option<f32> {
    events(o).find_map(|e| match e {
        Event::HoverThrustLearned { hover } => Some(hover),
        _ => None,
    })
}

#[test]
fn a_flight_that_learned_the_hover_thrust_writes_it_at_disarm() {
    let (a, o) = learn_and_disarm(6000);
    let h = a.hover_thrust();
    assert!(
        (h - params::THR_HOVER_DEFAULT).abs() > 0.01,
        "the desk taught nothing: {h}"
    );
    assert_eq!(learned_hover(&o), Some(h));
    assert_eq!(a.params().hover.thr_hover, h);
}

#[test]
fn a_short_hop_does_not_write_a_half_learned_hover_thrust() {
    let (a, o) = learn_and_disarm(500);
    assert_eq!(learned_hover(&o), None);
    assert_eq!(a.params().hover.thr_hover, params::THR_HOVER_DEFAULT);
}

#[test]
fn an_arm_that_never_left_the_ground_does_not_write_the_hover_thrust() {
    let mut a = on_the_desk(false);
    for k in 1502..6000 {
        let _ = desk_step(&mut a, k, rc8(1000, 2000, 1000));
    }
    assert!(a.landed);
    let o = desk_step(&mut a, 6000, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(learned_hover(&o), None);
    assert_eq!(a.params().hover.thr_hover, params::THR_HOVER_DEFAULT);
}

#[test]
fn the_bench_profile_never_writes_the_hover_thrust() {
    let mut a = on_the_desk(true);
    for k in 1502..6000 {
        a.in_air = true;
        let _ = desk_step(&mut a, k, rc8(1500, 2000, 1000));
    }
    let o = desk_step(&mut a, 6000, rc8(1000, 1000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(learned_hover(&o), None);
    assert_eq!(a.params().hover.thr_hover, params::THR_HOVER_DEFAULT);
}

#[test]
fn a_new_autopilot_starts_from_the_stored_hover_thrust() {
    let (a, _) = learn_and_disarm(6000);
    let b = Autopilot::new(Config {
        params: *a.params(),
        ..Config::sitl()
    });
    assert_eq!(b.hover_thrust(), a.hover_thrust());
}

#[test]
fn every_arm_starts_from_thr_hover_so_a_reset_learns_again() {
    let (mut a, _) = learn_and_disarm(6000);
    assert!(a.hover_thrust() != params::THR_HOVER_DEFAULT);
    assert!(
        a.params
            .set(
                &ParamId::from_name("THR_HOVER"),
                ParamValue::F32(params::THR_HOVER_DEFAULT),
                false
            )
            .is_ok()
    );
    for k in 7503..7600 {
        let _ = desk_step(&mut a, k, rc8(1000, 1000, 1000));
    }
    let _ = desk_step(&mut a, 7600, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT);
}

#[test]
fn a_nonsense_stored_hover_thrust_falls_back_to_the_default() {
    // A stored image whose THR_HOVER entry is NaN, then 0.95 (beyond the
    // bound 0.8), with a valid checksum: the load skips the entry and the
    // autopilot starts from the default.
    for bad in [f32::NAN, 0.95, -1.0, f32::INFINITY] {
        let p = Params::DEFAULT;
        // Room for any build's table (the store's limit is the firmware's).
        let mut img = [0u8; 8192];
        let n = p.encode(&mut img);
        let at = oxi_params::STORAGE_OVERHEAD - 4
            + Params::DEFAULT
                .index_of(&ParamId::from_name("THR_HOVER"))
                .unwrap()
                * oxi_params::ENTRY_LEN;
        img[at + 17..at + 21].copy_from_slice(&bad.to_le_bytes());
        let crc = oxi_params::crc32(&img[..n - 4]);
        img[n - 4..n].copy_from_slice(&crc.to_le_bytes());
        let mut q = Params::DEFAULT;
        assert_eq!(
            q.load(&img[..n]).map(|(_, skipped)| skipped),
            Ok(1),
            "{bad}"
        );
        let a = Autopilot::new(Config {
            params: q,
            ..Config::sitl()
        });
        assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT, "{bad}");
    }
}

// ------------------------------------------------ battery (B2)

/// A desk step (still IMU, barometer) with a battery sample of `pack_v`
/// every 100th step (10 Hz); `None`: no battery sensor.
fn battery_step(a: &mut Autopilot, k: u64, r: RcInput, pack_v: Option<f32>) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 90_000.0,
        temp_c: 25.0,
    }];
    let bat = pack_v.map(|v| {
        [core_types::BatterySample {
            t: ts,
            id: SensorId(0),
            voltage_v: v,
            current_a: None,
        }]
    });
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            baro: if k.is_multiple_of(20) { &b } else { &[] },
            battery: match &bat {
                Some(x) if k.is_multiple_of(100) => x,
                _ => &[],
            },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

/// Steps 0..1501 on the desk with `pack_v`, then the arm switch high:
/// whether it armed and the arm step's output.
fn arm_on_battery(pack_v: Option<f32>) -> (Autopilot, Outputs) {
    let mut a = Autopilot::new(Config::sitl());
    for k in 0..1501 {
        let _ = battery_step(&mut a, k, rc8(1000, 1000, 1000), pack_v);
    }
    let o = battery_step(&mut a, 1501, rc8(1000, 2000, 1000), pack_v);
    (a, o)
}

#[test]
fn arming_is_refused_under_the_battery_warning_level() {
    // 4S at 3.45 V a cell: counted as 4S, under BAT_WARN_V 3.5.
    let (a, o) = arm_on_battery(Some(13.8));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::BatteryLow
        }));
    assert_eq!(a.battery().cells(), 4);
}

#[test]
fn a_charged_pack_arms() {
    let (a, _) = arm_on_battery(Some(16.4));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn no_battery_sample_or_usb_power_never_blocks_arming() {
    for v in [None, Some(0.0), Some(0.4), Some(f32::NAN)] {
        let (a, o) = arm_on_battery(v);
        assert_eq!(a.mode(), FlightMode::Stabilize, "{v:?}");
        assert!(
            !events(&o).any(|e| matches!(
                e,
                Event::BatteryDetected { .. }
                    | Event::BatteryWarning { .. }
                    | Event::BatteryCritical { .. }
            )),
            "{v:?}"
        );
    }
}

#[test]
fn a_critical_battery_on_the_ground_raises_the_event_but_does_not_land() {
    // Armed on a charged pack, still on the desk; the pack then reads
    // 3.1 V a cell (an instant drop, as a test, kept counted as 4S).
    let (mut a, _) = arm_on_battery(Some(16.4));
    idle_disarm_after_5_s(&mut a);
    let mut critical = 0;
    for k in 1502..6000 {
        let o = battery_step(&mut a, k, rc8(1000, 2000, 1000), Some(12.4));
        critical += events(&o)
            .filter(|e| matches!(e, Event::BatteryCritical { .. }))
            .count();
    }
    assert!(a.landed);
    assert_eq!(critical, 1);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn the_critical_battery_in_the_air_lands_by_default() {
    let (mut a, _) = arm_on_battery(Some(16.4));
    a.landed = false;
    let mut modes = 0;
    for k in 1502..6000 {
        let o = battery_step(&mut a, k, rc8(1500, 2000, 1000), Some(12.4));
        a.landed = false;
        modes += events(&o)
            .filter(|e| {
                *e == Event::ModeChanged {
                    from: FlightMode::Stabilize,
                    to: FlightMode::Land,
                }
            })
            .count();
    }
    assert_eq!(modes, 1);
}

// ------------------------------------------------ arming checks (B8)

/// A converged SITL autopilot with RC connected (four channels: no arm
/// switch), then a ground-station arm at step 501: its output.
fn gcs_arm(cfg: Config, set: impl FnOnce(&mut Autopilot)) -> (Autopilot, Outputs) {
    let mut a = Autopilot::new(cfg);
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc(1000));
    set(&mut a);
    let ts = t(501_000);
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
    (a, o)
}

fn refused(o: &Outputs, reason: RejectReason) -> bool {
    events(o).any(|e| e == Event::ArmRejected { reason })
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

/// A desk step as `desk_step`, with the barometer reading `pressure_pa`.
fn desk_step_at(a: &mut Autopilot, k: u64, r: RcInput, pressure_pa: f32) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa,
        temp_c: 25.0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            baro: if k.is_multiple_of(20) { &b } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

#[test]
fn a_drifting_barometer_does_not_lift_a_disarmed_vehicle_off_the_ground() {
    // Bench 2026-11-18: the board on the desk read +1.5 m seven minutes
    // after power-up. Disarmed, the ground is the reference.
    let mut a = Autopilot::new(Config::sitl());
    let idle = rc8(1000, 1000, 1000);
    let mut o = Outputs::default();
    for k in 0..1500 {
        o = desk_step_at(&mut a, k, idle, 90_000.0);
    }
    assert!(o.height_m.abs() < 0.05, "{}", o.height_m);
    // 30 Pa lower over 15 s: about 3 m of apparent climb.
    for k in 1500..16_500 {
        let p = 90_000.0 - 30.0 * (k - 1500) as f32 / 15_000.0;
        o = desk_step_at(&mut a, k, idle, p);
    }
    assert!(o.state.altitude_m() > 2.0, "{}", o.state.altitude_m());
    assert!(o.height_m.abs() < 0.05, "{}", o.height_m);

    // Armed, the reference stays: a further change shows as height.
    let _ = desk_step_at(&mut a, 16_500, rc8(1000, 2000, 1000), 89_970.0);
    idle_disarm_after_5_s(&mut a);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    for k in 16_501..21_500 {
        let p = 89_970.0 - 10.0 * (k - 16_500) as f32 / 5000.0;
        o = desk_step_at(&mut a, k, rc8(1000, 2000, 1000), p);
    }
    assert!(o.height_m > 0.5, "{}", o.height_m);
}

#[test]
fn the_height_is_zero_and_flagged_invalid_before_the_estimate_has_one() {
    let mut a = ap();
    let o = a.step(t(0), &Inputs::empty());
    assert!(!o.state.flags.vertical_valid);
    assert_eq!(o.height_m, 0.0);
}

#[test]
fn a_failsafe_hold_does_not_hand_back_a_mode_that_needs_the_attitude_it_lost() {
    // Stabilize in the air, then no RC frames: the failsafe's hold.
    let mut a = flying_in(FlightMode::Stabilize);
    let _ = run_still(&mut a, 502, 510, 0.0);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    assert!(a.fs_hold);
    a.landed = false;
    // The attitude estimate goes during the hold (gyro beyond its range).
    for k in 1012..1032 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(100.0, 0.0, 0.0));
        s.t = ts;
        let _ = a.step(
            ts,
            &Inputs {
                imu: &[s],
                ..Inputs::empty()
            },
        );
    }
    assert!(!a.attitude_ok(t(1_031_000)));
    // RC comes back: Stabilize cannot fly without an attitude, so the
    // failsafe keeps the vehicle.
    let o = rc_step(&mut a, 1032, rc8(1600, 2000, 1000));
    assert!(events(&o).any(|e| e == Event::RcRestored));
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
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

// ------------------------------------------------- IMU loss (DL262 to DL268)

/// A step with RC (throttle up, armed), the magnetometer and the GNSS of
/// [`run_still`], and no IMU sample: only the IMU is silent.
fn silent_step(a: &mut Autopilot, k: u64) -> Outputs {
    sensor_step(a, k, rc8(1600, 2000, 1000), false)
}

/// A step with RC frame `r`, the magnetometer and the GNSS of
/// [`run_still`], and a still IMU sample when `imu`.
fn sensor_step(a: &mut Autopilot, k: u64, r: RcInput, imu_on: bool) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let imu_a = [s];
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
            imu: if imu_on { &imu_a } else { &[] },
            mag: &mag,
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

fn imu_timeouts(o: &Outputs) -> usize {
    events(o)
        .filter(|e| {
            *e == Event::SensorTimeout {
                id: SensorId(0),
                kind: SensorKind::Imu,
            }
        })
        .count()
}

fn motor_spread(o: &Outputs) -> f32 {
    let m = o.actuators.active_motors();
    let hi = m.iter().copied().fold(f32::MIN, f32::max);
    let lo = m.iter().copied().fold(f32::MAX, f32::min);
    hi - lo
}

#[test]
fn a_silent_imu_in_the_air_keeps_the_mode_without_torque_then_disarms_at_a_second() {
    for mode in [
        FlightMode::Manual,
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::Land,
    ] {
        let mut a = flying_in(mode);
        // The last sample came at 501 ms. Up to 50 ms later nothing shows.
        let mut reported = 0;
        for k in 502..=551 {
            let o = silent_step(&mut a, k);
            reported += imu_timeouts(&o);
            assert_eq!(a.mode(), mode, "{mode:?} at {k} ms");
        }
        assert_eq!(reported, 0);
        assert!(!a.imu_lost());
        // Past it: reported once. The mode flies on (PX4 acts on a stale
        // attitude after 1 s, DL267), with no torque on the last gyro
        // reading, thrust kept, every output a number, no second report.
        let o = silent_step(&mut a, 552);
        assert_eq!(imu_timeouts(&o), 1, "{mode:?}");
        assert!(a.imu_lost());
        for k in 552..=1501 {
            let o = silent_step(&mut a, k);
            assert_eq!(imu_timeouts(&o), 0);
            assert_eq!(a.mode(), mode, "{mode:?} at {k} ms");
            let m = o.actuators.active_motors();
            assert!(m.iter().all(|v| v.is_finite()));
            assert!(motor_spread(&o) < 1e-6, "{mode:?}: torque at {k} ms");
            assert!(m[0] > a.params.allocation.mot_idle + 0.05, "{mode:?}");
            assert_eq!(o.demanded_wrench.torque_nm, Vec3::ZERO);
        }
        // One second after the last sample nothing can fly it: disarmed.
        let o = silent_step(&mut a, 1502);
        assert_eq!(a.mode(), FlightMode::Disarmed, "{mode:?}");
        assert!(o.actuators.active_motors().iter().all(|v| *v == 0.0));
    }
}

#[test]
fn a_silence_ending_just_under_a_second_does_not_disarm() {
    let mut a = flying_in(FlightMode::Stabilize);
    for k in 502..=1500 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Back at 999 ms of silence: the vehicle is armed, the IMU healthy.
    let o = rc_step(&mut a, 1500, rc8(1600, 2000, 1000));
    assert!(a.mode().allows_armed(), "{:?}", a.mode());
    let _ = rc_step(&mut a, 1501, rc8(1600, 2000, 1000));
    assert!(!a.imu_lost());
    for k in 1502..3000 {
        let o2 = rc_step(&mut a, k, rc8(1600, 2000, 1000));
        assert!(a.mode().allows_armed(), "at {k} ms");
        assert_eq!(imu_timeouts(&o2), 0);
    }
    assert_eq!(imu_timeouts(&o), 0);
}

#[test]
fn a_silent_imu_on_the_ground_idles_the_motors_and_disarms() {
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(a.landed);
    let low = |a: &mut Autopilot, k: u64| {
        a.step(
            t(k * 1000),
            &Inputs {
                rc: Some(rc8(1000, 2000, 1000)),
                ..Inputs::empty()
            },
        )
    };
    let mut reported = 0;
    for k in 502..1600 {
        let o = low(&mut a, k);
        reported += imu_timeouts(&o);
        let expected = if k <= 1501 {
            FlightMode::Stabilize
        } else {
            FlightMode::Disarmed
        };
        assert_eq!(a.mode(), expected, "at {k} ms");
        let idle = a.params.allocation.mot_idle;
        assert!(
            o.actuators
                .active_motors()
                .iter()
                .all(|v| v.is_finite() && *v <= idle + 1e-3)
        );
    }
    assert_eq!(reported, 1);
    assert_eq!(a.mode(), FlightMode::Disarmed);
}

#[test]
fn an_imu_that_never_answers_is_reported_once_after_a_second() {
    let mut a = Autopilot::new(Config::sitl());
    assert!(a.imu_lost(), "no sample yet is not health");
    let mut reported = 0;
    for k in 0..=3000u64 {
        let o = a.step(t(k * 1000), &Inputs::empty());
        let n = imu_timeouts(&o);
        reported += n;
        if n > 0 {
            assert_eq!(k, 1001, "a second after the first step");
        }
    }
    assert_eq!(reported, 1);
    assert_eq!(
        a.arm_refusal(t(3_000_000)),
        Some(RejectReason::EstimatorNotReady)
    );
}

#[test]
fn disarmed_a_short_pause_is_no_fault_and_arming_is_accepted_at_once() {
    let not_ready = Some(RejectReason::EstimatorNotReady);
    // A pause of the step itself: 60 ms between two steps.
    let mut a = Autopilot::new(Config::sitl());
    let _ = run_still(&mut a, 0, 600, 0.0);
    let (_, o) = run_still(&mut a, 660, 1, 0.0);
    assert_eq!(imu_timeouts(&o), 0);
    assert!(o.state.flags.supports_attitude_control());
    assert_ne!(a.arm_refusal(t(660_000)), not_ready);
    // A pause of the samples: the steps go on, nothing arrives for 60 ms.
    let mut reported = 0;
    for k in 661..721 {
        reported += imu_timeouts(&a.step(t(k * 1000), &Inputs::empty()));
    }
    assert!(a.imu_lost());
    assert_eq!(a.arm_refusal(t(720_000)), not_ready, "silent: not yet");
    assert_eq!(reported, 0, "disarmed, 60 ms is not reported");
    // The first sample back: the arm is accepted on the next step (the
    // gap hid too little, at rest, to cost the attitude).
    let _ = rc_step(&mut a, 721, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 722, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn disarmed_a_silence_is_reported_after_a_second_and_arming_waits_for_the_attitude() {
    let mut a = Autopilot::new(Config::sitl());
    let o = a.step(t(0), &Inputs::empty());
    assert_eq!(imu_timeouts(&o), 0, "nothing was lost: it never answered");
    let _ = run_still(&mut a, 1, 600, 0.0);
    assert!(!a.imu_lost());
    let not_ready = Some(RejectReason::EstimatorNotReady);
    assert_ne!(a.arm_refusal(t(601_000)), not_ready);
    // Silence: no arming while it lasts, one report once it passes 1 s.
    let mut reported = 0;
    for k in 601..1800 {
        let o = a.step(t(k * 1000), &Inputs::empty());
        let n = imu_timeouts(&o);
        reported += n;
        if n > 0 {
            assert_eq!(k, 1601, "1 s after the last sample");
        }
        assert_eq!(a.imu_lost(), k > 650, "{k} ms");
        if k > 650 {
            assert_eq!(a.arm_refusal(t(k * 1000)), not_ready);
        }
    }
    assert_eq!(reported, 1);
    // Samples again: the sensor is healthy at once, the attitude is not
    // (what the vehicle turned by in 1.2 s is unknown), and arming waits
    // for it.
    let (_, o) = run_still(&mut a, 1800, 2, 0.0);
    assert!(!a.imu_lost());
    assert!(!o.state.flags.supports_attitude_control());
    assert_eq!(a.arm_refusal(t(1_802_000)), not_ready);
    let mut back = None;
    for k in 1802..20_000 {
        let (_, o) = run_still(&mut a, k, 1, 0.0);
        assert_eq!(imu_timeouts(&o), 0);
        if o.state.flags.supports_attitude_control() {
            back = Some(k);
            break;
        }
    }
    let back = back.expect("the attitude comes back on measurements");
    assert_ne!(a.arm_refusal(t(back * 1000)), not_ready);
    // A second loss is a second report.
    let mut again = 0;
    for k in back + 1..back + 1200 {
        again += imu_timeouts(&a.step(t(k * 1000), &Inputs::empty()));
    }
    assert_eq!(again, 1);
}

#[test]
fn samples_stamped_after_their_step_are_refused_and_said_so_once() {
    let mut a = flying_in(FlightMode::Stabilize);
    let rejected = |o: &Outputs| {
        events(o)
            .filter(|e| {
                *e == Event::SensorRejected {
                    id: SensorId(0),
                    kind: SensorKind::Imu,
                }
            })
            .count()
    };
    // A driver that stamps every sample 2 ms ahead of the step.
    let mut said = 0;
    let mut timeouts = 0;
    for k in 502..1600u64 {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::ZERO);
        s.t = t((k + 2) * 1000);
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        let o = a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        );
        said += rejected(&o);
        timeouts += imu_timeouts(&o);
    }
    // Said once, then the silence it makes is reported and acted on as
    // any other: the disarm at 1 s does not come unexplained.
    assert_eq!(said, 1);
    assert_eq!(timeouts, 1);
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert_eq!(a.estimator.imu_future_stamps(), 1098);
}

/// Armed with a position (3 s of still steps with GNSS), in the air in
/// `mode`, entered by its own command: PositionHold, Return or Mission.
fn flying_with_position_in(mode: FlightMode) -> (Autopilot, u64) {
    let mut a = Autopilot::new(Config::sitl());
    // Room for the mission below (the firmware lends a static, ADR-0057 NP1).
    a.lend_mission_storage(std::boxed::Box::leak(std::boxed::Box::new(
        [core_types::MissionItem::Land; 4],
    )));
    let (_, o) = run_still(&mut a, 0, 3000, 0.0);
    assert!(o.state.flags.supports_position_control());
    let _ = sensor_step(&mut a, 3000, rc8(1000, 1000, 1000), true);
    let _ = sensor_step(&mut a, 3001, rc8(1000, 2000, 1000), true);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    a.landed = false;
    let items = [core_types::MissionItem::Waypoint {
        lat_1e7: 399_334_000 + 900,
        lon_1e7: 328_597_000,
        alt_m: 5.0,
        hold_s: 0.0,
        accept_radius_m: 1.0,
    }];
    let command = match mode {
        FlightMode::ReturnToLaunch => Command::ReturnToLaunch,
        m => Command::SetMode(m),
    };
    let c = [cmd(CommandSource::GroundStation, command)];
    let ts = t(3_002_000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let o = a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(rc8(1600, 2000, 1000)),
            mission: Some(&items),
            commands: &c,
            ..Inputs::empty()
        },
    );
    assert_eq!(a.mode(), mode, "{:?}", events(&o).next());
    (a, 3002)
}

#[test]
fn a_silent_imu_in_position_hold_return_and_mission_keeps_the_mode_then_disarms() {
    for mode in [
        FlightMode::PositionHold,
        FlightMode::ReturnToLaunch,
        FlightMode::Mission,
    ] {
        let (mut a, last) = flying_with_position_in(mode);
        let mut reported = 0;
        for k in last + 1..=last + 1000 {
            let o = sensor_step(&mut a, k, rc8(1600, 2000, 1000), false);
            reported += imu_timeouts(&o);
            assert_eq!(a.mode(), mode, "{mode:?} at {k} ms");
            assert!(o.actuators.active_motors().iter().all(|v| v.is_finite()));
            if k > last + 50 {
                assert_eq!(o.demanded_wrench.torque_nm, Vec3::ZERO, "{mode:?}");
            }
        }
        assert_eq!(reported, 1, "{mode:?}");
        let _ = sensor_step(&mut a, last + 1001, rc8(1600, 2000, 1000), false);
        assert_eq!(a.mode(), FlightMode::Disarmed, "{mode:?}");
    }
}

#[test]
fn a_silence_just_over_50_ms_in_a_turn_keeps_the_flight() {
    // Stabilize, the vehicle yawing at 1 rad/s; 60 ms without a sample,
    // then the same turn.
    let mut a = flying_in(FlightMode::Stabilize);
    let turning = |a: &mut Autopilot, k: u64| {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(0.0, 0.0, 1.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        )
    };
    for k in 502..1500 {
        let _ = turning(&mut a, k);
    }
    let mut reported = 0;
    for k in 1500..1560 {
        reported += imu_timeouts(&silent_step(&mut a, k));
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    for k in 1560..2500 {
        let o = turning(&mut a, k);
        reported += imu_timeouts(&o);
        assert_eq!(a.mode(), FlightMode::Stabilize, "at {k} ms");
        assert!(o.state.flags.supports_attitude_control(), "at {k} ms");
    }
    assert_eq!(reported, 1);
}

#[test]
fn after_a_disarm_in_the_air_arming_needs_samples_and_the_attitude_back() {
    let mut a = flying_in(FlightMode::Stabilize);
    for k in 502..=1502 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Disarmed);
    let not_ready = Some(RejectReason::EstimatorNotReady);
    // Silent: refused. Samples back: refused while the attitude a second of
    // silence may have turned is not known again; accepted once it is (and
    // once the arm switch is cycled, as after any disarm).
    assert_eq!(a.arm_refusal(t(1_502_000)), not_ready);
    let (_, o) = run_still(&mut a, 1503, 2, 0.0);
    assert!(!a.imu_lost());
    assert!(!o.state.flags.supports_attitude_control());
    assert_eq!(a.arm_refusal(t(1_504_000)), not_ready);
    let mut back = None;
    for k in 1505..20_000 {
        let (_, o) = run_still(&mut a, k, 1, 0.0);
        if o.state.flags.supports_attitude_control() {
            back = Some(k);
            break;
        }
    }
    let back = back.expect("the attitude comes back on measurements");
    let _ = rc_step(&mut a, back + 1, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, back + 2, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn the_imu_loss_is_reported_even_when_the_step_overflows_its_event_queue() {
    let mut a = flying_in(FlightMode::Stabilize);
    for k in 502..=551 {
        let _ = silent_step(&mut a, k);
    }
    // The step that declares the loss also brings four commands that are
    // refused and eight implausible samples: more events than the queue
    // holds.
    let bad = [imu(Vec3::new(f32::NAN, 0.0, 0.0)); 8];
    let c = [cmd(
        CommandSource::Onboard,
        Command::EmergencyStop { confirm: true },
    ); 4];
    let o = a.step(
        t(552_000),
        &Inputs {
            imu: &bad,
            commands: &c,
            rc: Some(rc8(1600, 2000, 1000)),
            ..Inputs::empty()
        },
    );
    assert!(o.events.dropped() > 0, "the queue did overflow");
    assert_eq!(imu_timeouts(&o), 1);
}

#[test]
fn a_mode_that_needs_the_attitude_is_not_flown_without_it_however_it_was_entered() {
    // The attitude is lost in the failsafe's hold; then the mode is put
    // back by a path that does not ask (here: by hand).
    let mut a = flying_in(FlightMode::Stabilize);
    saturate_gyro(&mut a, 502, 20);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    for mode in [
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::PositionHold,
        FlightMode::Land,
        FlightMode::ReturnToLaunch,
        FlightMode::Mission,
    ] {
        a.mode = mode;
        let _ = rc_step(&mut a, 522, rc8(1600, 2000, 1000));
        assert!(!a.attitude_ok(t(522_000)));
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "{mode:?}");
    }
}

#[test]
fn samples_back_after_a_long_gap_in_the_air_are_a_failsafe_that_does_not_step_the_outputs() {
    let mut a = flying_in(FlightMode::Stabilize);
    // Half a second without a sample, at rest: more than the gap may hide
    // and keep the attitude valid (about 350 ms, DL267).
    for k in 502..=1001 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Stabilize);
    let _ = rc_step(&mut a, 1002, rc8(1600, 2000, 1000));
    let o = rc_step(&mut a, 1003, rc8(1600, 2000, 1000));
    assert!(!a.imu_lost());
    assert!(!o.state.flags.attitude_valid);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // The failsafe keeps it (no hand-back to Stabilize) and no motor moves
    // by more than the descent's own creep. The rate loop starts from the
    // new reading: no kick from the old one.
    let mut prev = o;
    let mut largest = 0.0f32;
    for k in 1004..3000 {
        let o = rc_step(&mut a, k, rc8(1600, 2000, 1000));
        assert_eq!(a.mode(), FlightMode::SafetyOverride);
        assert_eq!(imu_timeouts(&o), 0);
        let (m, p) = (o.actuators.active_motors(), prev.actuators.active_motors());
        for (x, y) in m.iter().zip(p) {
            assert!(x.is_finite());
            largest = largest.max((x - y).abs());
        }
        prev = o;
    }
    assert!(largest < 0.005, "largest motor step {largest}");
}

#[test]
fn a_moved_mode_switch_takes_the_vehicle_back_from_the_failsafe_once_the_mode_can_fly() {
    let mut a = flying_in(FlightMode::Stabilize);
    let low = rc8(1600, 2000, 1000);
    let mid = rc8(1600, 2000, 1500);
    // Half a second of silence: the sample back finds the attitude
    // invalid, and the failsafe takes the vehicle.
    for k in 502..=1001 {
        let _ = sensor_step(&mut a, k, low, false);
    }
    let _ = sensor_step(&mut a, 1002, low, true);
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    assert!(!a.attitude_ok(t(1_002_000)));
    // The switch moved while the attitude is not known: AltHold cannot
    // fly, refused by its own check; the failsafe keeps the vehicle.
    let o = sensor_step(&mut a, 1003, mid, true);
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::EstimatorNotReady
        }));
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // The attitude comes back; a switch that has not moved since does
    // nothing: no return to a mode by itself.
    let mut back = None;
    for k in 1004..20_000 {
        let _ = sensor_step(&mut a, k, mid, true);
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "at {k} ms");
        if a.attitude_ok(t(k * 1000)) {
            back = Some(k);
            break;
        }
    }
    let back = back.expect("the attitude comes back");
    for k in back + 1..back + 500 {
        let _ = sensor_step(&mut a, k, mid, true);
    }
    assert_eq!(a.mode(), FlightMode::SafetyOverride);
    // Moved now: the pilot has the selected mode, by the SetMode path.
    let k = back + 500;
    let o = sensor_step(&mut a, k, low, true);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    assert!(events(&o).any(|e| e
        == Event::ModeChanged {
            from: FlightMode::SafetyOverride,
            to: FlightMode::Stabilize
        }));
}

#[test]
fn a_late_step_that_brings_good_samples_is_flown_on_them_and_reports_the_gap_first() {
    // The step itself pauses 60 ms (no step between 501 and 562 ms), and
    // the one that comes brings a good sample and a roll stick.
    let mut a = flying_in(FlightMode::Manual);
    let mut r = rc8(1600, 2000, 1000);
    r.channels[0] = 1800;
    let o = rc_step(&mut a, 562, r);
    // The gap is reported, as the step's first event ...
    assert_eq!(imu_timeouts(&o), 1);
    assert_eq!(
        events(&o).next(),
        Some(Event::SensorTimeout {
            id: SensorId(0),
            kind: SensorKind::Imu
        })
    );
    // ... and the step is not flown as silent: the IMU is healthy, the
    // mode kept, and the stick gets its torque.
    assert!(!a.imu_lost());
    assert_eq!(a.mode(), FlightMode::Manual);
    assert!(
        o.demanded_wrench.torque_nm.x.abs() > 1e-4,
        "{:?}",
        o.demanded_wrench
    );
}

#[test]
fn the_rate_loop_takes_the_first_sample_back_as_its_start_not_as_a_jump() {
    // Lost while turning at 1 rad/s, back at rest: the derivative must not
    // see 1 rad/s vanish in one step.
    let mut a = flying_in(FlightMode::Manual);
    let turning = |a: &mut Autopilot, k: u64, w: f32| {
        let ts = t(k * 1000);
        let mut s = imu(Vec3::new(w, 0.0, 0.0));
        s.t = ts;
        s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
        a.step(
            ts,
            &Inputs {
                imu: &[s],
                rc: Some(rc8(1600, 2000, 1000)),
                ..Inputs::empty()
            },
        )
    };
    for k in 502..520 {
        let _ = turning(&mut a, k, 1.0);
    }
    for k in 520..700 {
        let _ = silent_step(&mut a, k);
    }
    assert_eq!(a.mode(), FlightMode::Manual);
    // The step it returns is flown on its sample, from it: no kick.
    let o = turning(&mut a, 700, 0.0);
    assert!(!a.imu_lost());
    let mut largest = o.demanded_wrench.torque_nm.max_abs();
    for k in 701..760 {
        let o = turning(&mut a, k, 0.0);
        largest = largest.max(o.demanded_wrench.torque_nm.max_abs());
    }
    assert!(largest < 1e-3, "torque after the return: {largest}");
}
