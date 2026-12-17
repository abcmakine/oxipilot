// SPDX-License-Identifier: BSD-3-Clause
//! Battery monitoring (B2) at the `step()` contract.

extern crate std;

use super::{events, idle_disarm_after_5_s, imu, rc8, t};
use crate::*;
use core_types::{ParamValue, RcInput, SensorId, Vec3};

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

// ------------------------------------------- battery emergency level (D12)

/// One step in the air with position (GNSS, compass) and a battery sample
/// of `pack_v` every 100th step; the vehicle is kept in the air.
fn flying_battery_step(a: &mut Autopilot, k: u64, pack_v: f32) -> Outputs {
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
    let bat = [core_types::BatterySample {
        t: ts,
        id: SensorId(0),
        voltage_v: pack_v,
        current_a: None,
    }];
    let o = a.step(
        ts,
        &Inputs {
            imu: &[s],
            mag: &mag,
            gnss: if k.is_multiple_of(100) { &gnss } else { &[] },
            battery: if k.is_multiple_of(100) { &bat } else { &[] },
            rc: Some(rc8(1500, 2000, 1000)),
            ..Inputs::empty()
        },
    );
    a.landed = false;
    o
}

#[test]
fn the_emergency_battery_level_during_return_lands_where_it_is() {
    let mut a = super::flying_with_position(1000);
    // A 4S pack (a count given, as it is fixed once armed), the critical
    // action Return home.
    super::set_param(&mut a, "BAT_CELLS", ParamValue::I32(4));
    super::set_param(&mut a, "BAT_CRIT_ACT", ParamValue::I32(2));
    let mut k = 3003;
    // Charged, then 3.25 V a cell: under critical, above emergency.
    while k < 6000 {
        let _ = flying_battery_step(&mut a, k, 16.4);
        k += 1;
    }
    while a.mode() != FlightMode::ReturnToLaunch && k < 12_000 {
        let _ = flying_battery_step(&mut a, k, 13.0);
        k += 1;
    }
    assert_eq!(a.mode(), FlightMode::ReturnToLaunch);
    assert!(a.battery().is_critical() && !a.battery().is_emergency());
    // Then 3.0 V a cell: the emergency level replaces Return with Land.
    let mut to_land = 0;
    for k in k..k + 6000 {
        let o = flying_battery_step(&mut a, k, 12.0);
        to_land += events(&o)
            .filter(|e| {
                *e == Event::ModeChanged {
                    from: FlightMode::ReturnToLaunch,
                    to: FlightMode::Land,
                }
            })
            .count();
        if to_land > 0 {
            // (On the desk the still IMU then reads as a touchdown.)
            assert_eq!(a.mode(), FlightMode::Land);
            break;
        }
    }
    assert!(a.battery().is_emergency());
    assert_eq!(a.battery().level(), crate::battery::Level::Emergency);
    assert_eq!(to_land, 1);
}

#[test]
fn arming_is_refused_on_a_pack_that_reached_the_emergency_level() {
    let mut a = Autopilot::new(Config::sitl());
    super::set_param(&mut a, "BAT_CELLS", ParamValue::I32(4));
    let low = rc8(1000, 1000, 1000);
    let mut k = 0;
    // Charged, run down to 3.0 V a cell on the desk (the emergency level
    // latches), then recovered to 3.6 V a cell without a load: above the
    // warning level again.
    for (pack_v, until) in [(16.4, 2000), (12.0, 8000), (14.4, 14_000)] {
        while k < until {
            let _ = battery_step(&mut a, k, low, Some(pack_v));
            k += 1;
        }
    }
    assert!(a.battery().is_emergency());
    let o = battery_step(&mut a, k, rc8(1000, 2000, 1000), Some(14.4));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(super::refused(&o, RejectReason::BatteryLow));
    // The pack is replaced (unplugged, a charged one plugged in): it arms.
    let mut k = k + 1;
    for (pack_v, until) in [(0.0, k + 2000), (16.4, k + 5000)] {
        while k < until {
            let _ = battery_step(&mut a, k, low, Some(pack_v));
            k += 1;
        }
    }
    assert!(!a.battery().is_emergency());
    let _ = battery_step(&mut a, k, rc8(1000, 2000, 1000), Some(16.4));
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

#[test]
fn an_unknown_or_unreadable_battery_never_triggers_the_emergency_landing() {
    // In the air with no battery sample, NaN readings, USB-power zeros,
    // and a negative reading: unknown is not empty.
    for pack_v in [None, Some(f32::NAN), Some(0.0), Some(-5.0)] {
        let mut a = super::flying_in(FlightMode::Stabilize);
        for k in 503..15_000 {
            let o = battery_step(&mut a, k, rc8(1500, 2000, 1000), pack_v);
            a.landed = false;
            assert!(
                !events(&o).any(|e| matches!(
                    e,
                    Event::BatteryCritical { .. }
                        | Event::ModeChanged {
                            to: FlightMode::Land,
                            ..
                        }
                )),
                "{pack_v:?}"
            );
        }
        assert!(!a.battery().is_emergency(), "{pack_v:?}");
        assert_eq!(a.battery().level(), crate::battery::Level::Unknown);
        assert_eq!(a.mode(), FlightMode::Stabilize, "{pack_v:?}");
    }
}
