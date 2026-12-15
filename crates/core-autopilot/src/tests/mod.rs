// SPDX-License-Identifier: BSD-3-Clause
//! `Autopilot::step()` contract tests: the first step, time going
//! backwards, command intake, determinism. It also holds the helpers the
//! topic files (`tests/<topic>.rs`) share.

extern crate std;

mod arming;
mod battery;
mod calibration;
mod clock;
mod crash;
mod estimate;
mod failsafe;
mod fence;
mod gcs;
mod hop;
mod hover;
mod imu_loss;
mod land;
mod liftoff;
mod manual;
#[cfg(feature = "nn")]
mod nn;
#[cfg(feature = "nn")]
mod nn_strict;
mod platform;
mod profile;
mod rate_loop;
mod rc;
mod takeoff;
mod touchdown;

use super::*;
use core_types::{
    Duration, ImuSample, ParamId, ParamUpdate, ParamValue, RcInput, SensorId, Severity, Vec3,
};

pub(super) fn ap() -> Autopilot {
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

pub(super) fn t(us: u64) -> Timestamp {
    Timestamp::from_micros(us)
}

pub(super) fn cmd(source: CommandSource, command: Command) -> StampedCommand {
    StampedCommand {
        t: Timestamp::ZERO,
        source,
        command,
    }
}

pub(super) fn imu(gyro: Vec3) -> ImuSample {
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

pub(super) fn events(o: &Outputs) -> impl Iterator<Item = Event> + '_ {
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
pub(super) fn run_still(a: &mut Autopilot, k0: u64, n: u64, gnss_n_m: f32) -> (u32, Outputs) {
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
pub(super) fn rc(throttle_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..4].copy_from_slice(&[1500, 1500, throttle_us, 1500]);
    r.channel_count = 4;
    r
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

/// An RC frame with eight channels: sticks centred, throttle, arm switch
/// (channel 5) and mode switch (channel 6).
pub(super) fn rc8(throttle_us: u16, arm_us: u16, mode_us: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..6].copy_from_slice(&[1500, 1500, throttle_us, 1500, arm_us, mode_us]);
    r.channel_count = 8;
    r
}

/// A SITL autopilot with a converged estimate, stepped with `r` from `k`.
pub(super) fn rc_step(a: &mut Autopilot, k: u64, r: RcInput) -> Outputs {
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

/// `rc_step` with a magnetometer and 10 Hz GNSS, so position stays valid.
pub(super) fn rc_gnss_step(
    a: &mut Autopilot,
    k: u64,
    r: RcInput,
    commands: &[StampedCommand],
) -> Outputs {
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

/// A SITL autopilot whose IMU says it lies at `roll` (rad) on the ground.
pub(super) fn tilted(roll: f32) -> Autopilot {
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

/// Armed in the air in `mode` at step 500 with a converged estimate.
pub(super) fn flying_in(mode: FlightMode) -> Autopilot {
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
pub(super) fn saturate_gyro(a: &mut Autopilot, from: u64, n: u64) {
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

/// `rc_step` with commands: RC at mid throttle with the arm switch high.
pub(super) fn flying_step(a: &mut Autopilot, k: u64, commands: &[StampedCommand]) -> Outputs {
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

// ------------------------------------------------- Land ("land here, now")

/// A SITL autopilot with position, armed by the switch with the mode
/// switch at `mode_us`, in the air from step 3003.
pub(super) fn flying_with_position(mode_us: u16) -> Autopilot {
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

/// One step on the desk: still IMU, a barometer (a height estimate, as on
/// the GEPRC board) every 20 ms, and RC frame `r`.
pub(super) fn desk_step(a: &mut Autopilot, k: u64, r: RcInput) -> Outputs {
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

// ------------------------------------------------ arming checks (B8)

/// A converged SITL autopilot with RC connected (four channels: no arm
/// switch), then a ground-station arm at step 501: its output.
pub(super) fn gcs_arm(cfg: Config, set: impl FnOnce(&mut Autopilot)) -> (Autopilot, Outputs) {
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

pub(super) fn refused(o: &Outputs, reason: RejectReason) -> bool {
    events(o).any(|e| e == Event::ArmRejected { reason })
}
