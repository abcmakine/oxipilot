// SPDX-License-Identifier: BSD-3-Clause
//! Failsafes at the `step()` contract: RC loss, the failsafe without a
//! height estimate and its hold.

extern crate std;

use super::tests::{cmd, events, flying_in, imu, rc, rc_step, rc8, run_still, t};
use super::*;
use core_types::Vec3;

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
