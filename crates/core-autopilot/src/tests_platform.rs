// SPDX-License-Identifier: BSD-3-Clause
//! What the platform reports, at the `step()` contract: held motor
//! outputs, ESC telemetry (bidirectional DShot, the RPM notch) and an
//! overloaded loop.

extern crate std;

use super::tests::{cmd, events, imu, rc8, run_still, t};
use super::*;
use core_types::{RcInput, Vec3};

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
