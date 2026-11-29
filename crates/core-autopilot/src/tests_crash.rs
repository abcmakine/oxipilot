// SPDX-License-Identifier: BSD-3-Clause
//! The crash guards at the `step()` contract (DL-new-crash): the runaway take-off
//! guard, `CRASH_AIR` on the tilt cut-off and `CRASH_GND`, with no plant.
//! The state machines are tested in `multirotor/guards/tests.rs`, the
//! flight in `scenarios/crash/`.

use super::tests::{on_the_desk, rc8, set_param};
use super::tests_hop::{armed, events, run, tip_to};
use super::*;
use core_types::{ImuSample, ParamValue, SensorId};

const G: f32 = 9.806_65;

/// A desk step at `k` ms: rolled by `roll`, turning at `gyro`, RC `r`.
fn desk(a: &mut Autopilot, k: u64, r: RcInput, roll: f32, gyro: Vec3) -> Outputs {
    let ts = Timestamp::from_micros(k * 1000);
    let imu = [ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: gyro,
        accel_mps2: Vec3::new(0.0, G * libm::sinf(roll), -G * libm::cosf(roll)),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &imu,
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

fn runaway(o: &Outputs) -> Option<u8> {
    events(o).find_map(|e| match e {
        Event::RunawayTakeoff { axis } => Some(axis),
        _ => None,
    })
}

#[test]
fn a_bench_without_propellers_holding_full_sticks_stays_armed() {
    // On the desk, with and without the bench profile: the board is
    // tilted slowly to the left by hand (11 deg/s), then held there with
    // the full right roll stick at mid throttle. The rate loop asks for
    // its full torque; the vehicle does not turn (the gyro's noise is far
    // under 15 deg/s).
    for bench in [true, false] {
        let mut a = on_the_desk(bench);
        set_param(&mut a, "DISARM_IDLE_T", ParamValue::F32(60.0));
        let centred = rc8(1500, 2000, 1000);
        let mut full = centred;
        full.channels[0] = 2000;
        let mut most = 0.0f32;
        for k in 1502..9502 {
            let noise = if k % 2 == 0 { 0.05 } else { -0.05 };
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let (r, roll, w) = if k < 4502 {
                (centred, -0.2 * (k - 1502) as f32 / 1000.0, -0.2)
            } else {
                (full, -0.6, 0.0)
            };
            let o = desk(&mut a, k, r, roll, Vec3::new(w + noise, -noise, noise));
            if k >= 4502 {
                most = most.max(o.demanded_wrench.torque_nm.x.abs());
            }
            assert_eq!(runaway(&o), None, "bench {bench}, {k}");
        }
        assert!(most >= 0.6, "the test needs a saturated axis: {most}");
        assert!(a.mode().allows_armed());
    }
}

#[test]
fn a_vehicle_that_turns_against_full_torque_after_arming_is_disarmed() {
    // A wrong motor order: the right roll stick turns it left, faster and
    // faster. Every mode, Manual too.
    for manual in [false, true] {
        let mut a = on_the_desk(false);
        if manual {
            a.mode = FlightMode::Manual;
        }
        let mut r = rc8(1500, 2000, 1000);
        r.channels[0] = 2000;
        let mut at = None;
        for k in 1502..2502 {
            if k == 1503 {
                // The mode switch did not take Manual back.
                let mode = if manual {
                    FlightMode::Manual
                } else {
                    FlightMode::Stabilize
                };
                assert_eq!(a.mode(), mode);
            }
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let w = -0.5 - 0.004 * (k - 1502) as f32;
            let o = desk(&mut a, k, r, 0.0, Vec3::new(w, 0.0, 0.0));
            if let Some(axis) = runaway(&o) {
                assert_eq!(axis, 0);
                assert_eq!(a.mode(), FlightMode::Disarmed);
                assert!(o.actuators.active_motors().iter().all(|m| *m <= 0.0));
                at = Some(k);
                break;
            }
        }
        let at = at.expect("runaway");
        assert!(
            (1502 + 75..1502 + 400).contains(&at),
            "manual {manual}: {at}"
        );
        // No arming block of its own: with the sticks down, the next arm is
        // the normal one.
        let _ = desk(&mut a, at + 1, rc8(1000, 1000, 1000), 0.0, Vec3::ZERO);
        assert_eq!(a.arm_refusal(Timestamp::from_micros((at + 1) * 1000)), None);
    }
}

#[test]
fn the_tilt_cut_off_is_off_by_default_and_each_level_names_its_modes() {
    let tipped = |crash_air: i32, manual: bool| {
        let mut a = armed(Config::sitl());
        a.params.crash.crash_air = crash_air;
        a.crash.deactivate_runaway();
        if manual {
            a.mode = FlightMode::Manual;
            a.rc_used = false;
        }
        let _ = run(&mut a, 501, 99);
        tip_to(&mut a, core::f32::consts::FRAC_PI_2, 2000)
            .0
            .is_some()
    };
    // Still on the ground, in the launch window: 1, 2 and 3 cut in
    // Stabilize; only 3 cuts in Manual.
    assert!(!tipped(0, false));
    assert!(tipped(1, false));
    assert!(tipped(2, false));
    assert!(tipped(3, false));
    assert!(!tipped(0, true));
    assert!(!tipped(1, true));
    assert!(!tipped(2, true));
    assert!(tipped(3, true));
}

#[test]
fn no_take_off_within_10_s_of_arming_disarms_at_crash_gnd_1() {
    for (gnd, disarms) in [(0, false), (1, true), (2, true), (3, true)] {
        let mut a = armed(Config::sitl());
        a.params.crash.crash_gnd = gnd;
        set_param(&mut a, "DISARM_IDLE_T", ParamValue::F32(60.0));
        let mut seen = None;
        for k in 501..12_000 {
            let o = run(&mut a, k, 1);
            if events(&o).any(|e| e == Event::NoTakeoff) {
                seen = Some(k);
            }
        }
        if disarms {
            // Armed at 500 ms.
            assert_eq!(seen, Some(10_500), "{gnd}");
            assert_eq!(a.mode(), FlightMode::Disarmed);
        } else {
            assert_eq!(seen, None);
            assert!(a.mode().allows_armed());
        }
    }
}

#[test]
fn lying_upside_down_with_the_throttle_down_disarms_at_crash_gnd_2() {
    for gnd in [0, 2] {
        let mut a = on_the_desk(false);
        a.params.crash.crash_gnd = gnd;
        // The forced turn over would be a runaway first.
        a.crash.deactivate_runaway();
        set_param(&mut a, "DISARM_IDLE_T", ParamValue::F32(60.0));
        let r = rc8(1000, 2000, 1000);
        let over = 170.0f32.to_radians();
        let mut at = None;
        for k in 1502..6000 {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let (roll, w) = if k < 1502 + 742 {
                (4.0 * (k - 1502) as f32 / 1000.0, 4.0)
            } else {
                (over, 0.0)
            };
            let o = desk(&mut a, k, r, roll, Vec3::new(w, 0.0, 0.0));
            if events(&o).any(|e| e == Event::UpsideDown) {
                at = Some(k);
                break;
            }
        }
        if gnd == 0 {
            assert_eq!(at, None);
            assert!(a.mode().allows_armed());
        } else {
            // Still from about 2244 ms; then 1 s (and the estimate's settling).
            let at = at.expect("upside down");
            assert!((3244..4500).contains(&at), "{at}");
            assert_eq!(a.mode(), FlightMode::Disarmed);
        }
    }
}
