// SPDX-License-Identifier: BSD-3-Clause
//! Manual and Stabilize flight at the `step()` contract: the stick
//! rates and expo, the mixer's direction, the collective, flight without
//! an attitude estimate.

extern crate std;

use super::tests::{cmd, flying_in, imu, rc_step, rc8, run_still, saturate_gyro, t, tilted};
use super::*;
use core_types::{RcInput, Vec3};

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
