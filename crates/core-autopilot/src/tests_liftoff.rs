// SPDX-License-Identifier: BSD-3-Clause
//! The manual take-off and landing at the `step()` contract, as the first
//! real flight (GEPRC F405 HD 5", 2026-12-01) met them: `THR_HOVER` 0.3
//! against a real hover of 0.20..0.22, a barometer that shows no climb,
//! and a ground run with an attitude error. The cue itself is tested on
//! the logged gyro in `multirotor/liftoff/tests.rs`.

use super::tests::{on_the_desk, rc8, set_param};
use super::*;
use core_types::{ImuSample, ParamValue, SensorId};

const G: f32 = 9.806_65;

/// A step at `k` ms on a desk (the barometer still), turning at `gyro`,
/// with the specific force `accel`.
fn step(a: &mut Autopilot, k: u64, r: RcInput, gyro: Vec3, accel: Vec3) -> Outputs {
    let ts = Timestamp::from_micros(k * 1000);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: gyro,
        accel_mps2: accel,
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 90_000.0,
        temp_c: 25.0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &imu,
            baro: if k.is_multiple_of(20) { &b } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

const LEVEL: Vec3 = Vec3::new(0.0, 0.0, -G);

/// The lift-off wobble: roll rate +-17 deg/s at 5 Hz, mean zero.
fn wobble(k: u64) -> Vec3 {
    let w = if (k / 100).is_multiple_of(2) {
        0.3
    } else {
        -0.3
    };
    Vec3::new(w, 0.0, 0.0)
}

/// Armed in Stabilize on the desk with `THR_HOVER` 0.3 (as flown).
fn as_flown() -> Autopilot {
    let mut a = on_the_desk(false);
    set_param(&mut a, "THR_HOVER", ParamValue::F32(0.3));
    set_param(&mut a, "DISARM_IDLE_T", ParamValue::F32(60.0));
    assert!(a.landed);
    a
}

#[test]
fn landed_with_stick_input_and_throttle_above_idle_the_integrator_stays_zero() {
    let mut a = as_flown();
    // Throttle 0.22 (under 0.9 x 0.3) with full forward pitch on the
    // ground for 3 s: the attitude error is held, the vehicle does not
    // move, nothing says it flies.
    let mut r = rc8(1220, 2000, 1000);
    r.channels[1] = 2000;
    for k in 1502..4502 {
        let _ = step(&mut a, k, r, Vec3::ZERO, LEVEL);
        assert!(a.landed, "step {k}");
        assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO, "step {k}");
    }
    // Stick back to the bottom: nothing wound up for airmode to deliver.
    let o = step(&mut a, 4502, rc8(1000, 2000, 1000), Vec3::ZERO, LEVEL);
    let m = o.actuators.motors;
    let spread =
        m[..4].iter().fold(0f32, |s, v| s.max(*v)) - m[..4].iter().fold(1f32, |s, v| s.min(*v));
    assert!(spread < 0.01, "{m:?}");
}

#[test]
fn the_lift_off_wobble_ends_landed_at_a_thrust_under_the_hover_guess() {
    let mut a = as_flown();
    let r = rc8(1220, 2000, 1000);
    // Spool-up on the ground: landed.
    for k in 1502..3502 {
        let _ = step(&mut a, k, r, Vec3::ZERO, LEVEL);
    }
    assert!(a.landed);
    // Off its feet: the roll wobble a free vehicle makes, the barometer
    // still showing no climb.
    let mut off = None;
    for k in 3502..4502 {
        let _ = step(&mut a, k, r, wobble(k), LEVEL);
        if !a.landed && off.is_none() {
            off = Some(k);
        }
    }
    let off = off.expect("take-off not detected");
    assert!(off < 3502 + 400, "{off}");
    // Flying: the integrator runs again.
    assert_ne!(a.att_ctrl.integrator(), Vec3::ZERO);
}

#[test]
fn flight_35_is_not_disarmed_by_the_no_take_off_guard() {
    // Flight 35: armed, spool-up for 4 s, airborne for 6 s at a thrust
    // under 0.9 x THR_HOVER with a barometer that shows no climb.
    let mut a = as_flown();
    a.params.crash.crash_gnd = 2;
    let r = rc8(1220, 2000, 1000);
    for k in 1502..13_502 {
        let gyro = if k < 5502 { Vec3::ZERO } else { wobble(k) };
        let o = step(&mut a, k, r, gyro, LEVEL);
        assert!(
            !o.events.iter().any(|(_, e)| e == Event::NoTakeoff),
            "step {k}"
        );
    }
    assert!(a.mode().allows_armed());
    assert!(!a.landed);
}

#[test]
fn a_tumbling_or_falling_vehicle_with_the_stick_down_is_not_landed() {
    for falling in [false, true] {
        let mut a = as_flown();
        let r = rc8(1220, 2000, 1000);
        for k in 1502..2502 {
            let _ = step(&mut a, k, r, wobble(k), LEVEL);
        }
        assert!(!a.landed);
        // Stick at the bottom, the barometer still (no measured fall), for
        // longer than the landing confirm and the minimum-thrust time.
        let down = rc8(1000, 2000, 1000);
        for k in 2502..12_502 {
            let (gyro, accel) = if falling {
                (Vec3::ZERO, Vec3::new(0.0, 0.0, -0.5))
            } else {
                // A 35 deg/s rocking (a limit cycle at the stick bottom).
                (wobble(k) * 2.0, LEVEL)
            };
            let _ = step(&mut a, k, down, gyro, accel);
            assert!(!a.landed, "falling {falling} step {k}");
        }
    }
}
