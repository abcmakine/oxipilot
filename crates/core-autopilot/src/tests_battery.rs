// SPDX-License-Identifier: BSD-3-Clause
//! Battery monitoring (B2) at the `step()` contract.

extern crate std;

use super::tests::{events, idle_disarm_after_5_s, imu, rc8, t};
use super::*;
use core_types::{RcInput, SensorId, Vec3};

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
