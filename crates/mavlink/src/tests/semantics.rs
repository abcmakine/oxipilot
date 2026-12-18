// SPDX-License-Identifier: BSD-3-Clause
//! What the fields mean: units, unknown values and conversions.

use super::*;

#[test]
fn sys_status_carries_the_battery_and_says_unknown_the_mavlink_way() {
    let s = SysStatus::battery(Some(15.234), Some(12.345));
    assert_eq!(s.voltage_battery, 15_234);
    assert_eq!(s.current_battery, 1235);
    assert_eq!(s.battery_remaining, -1);
    assert_eq!(s.onboard_control_sensors_present, SysStatus::SENSOR_BATTERY);
    round_trip(s);
    let none = SysStatus::battery(None, None);
    assert_eq!(none.voltage_battery, u16::MAX);
    assert_eq!(none.current_battery, -1);
    assert_eq!(none.onboard_control_sensors_present, 0);
    round_trip(none);
    // A voltage without a current sensor; junk is unknown, not zero.
    assert_eq!(SysStatus::battery(Some(16.0), None).current_battery, -1);
    let junk = SysStatus::battery(Some(f32::NAN), None);
    assert_eq!(junk.voltage_battery, u16::MAX);
    // And a sensor whose voltage is unknown is not reported as present.
    assert_eq!(junk.onboard_control_sensors_present, 0);
}

#[test]
fn sys_status_sensor_bits_are_the_mavlink_ones_and_absent_means_cleared() {
    // MAV_SYS_STATUS_SENSOR values from the common dialect.
    assert_eq!(SysStatus::SENSOR_GYRO, 0x01);
    assert_eq!(SysStatus::SENSOR_ACCEL, 0x02);
    assert_eq!(SysStatus::SENSOR_MAG, 0x04);
    assert_eq!(SysStatus::SENSOR_BARO, 0x08);
    assert_eq!(SysStatus::SENSOR_GPS, 0x20);
    assert_eq!(SysStatus::SENSOR_RC_RECEIVER, 0x1_0000);
    assert_eq!(SysStatus::SENSOR_AHRS, 0x20_0000);
    assert_eq!(SysStatus::SENSOR_LOGGING, 0x100_0000);
    assert_eq!(SysStatus::SENSOR_BATTERY, 0x200_0000);
    assert_eq!(SysStatus::SENSOR_PREARM_CHECK, 0x1000_0000);
    let s = SysStatus::battery(Some(16.0), None)
        .with_sensor(SysStatus::SENSOR_PREARM_CHECK, Some(false))
        .with_sensor(SysStatus::SENSOR_AHRS, Some(true))
        .with_sensor(SysStatus::SENSOR_GPS, None)
        // A battery below its warning: present, enabled, not healthy.
        .with_sensor(SysStatus::SENSOR_BATTERY, Some(false));
    let both = SysStatus::SENSOR_PREARM_CHECK | SysStatus::SENSOR_AHRS | SysStatus::SENSOR_BATTERY;
    assert_eq!(s.onboard_control_sensors_present, both);
    assert_eq!(s.onboard_control_sensors_enabled, both);
    assert_eq!(s.onboard_control_sensors_health, SysStatus::SENSOR_AHRS);
    // A sensor reported again replaces what was there.
    let s = s.with_sensor(SysStatus::SENSOR_AHRS, None);
    assert_eq!(
        s.onboard_control_sensors_present & SysStatus::SENSOR_AHRS,
        0
    );
    assert_eq!(s.onboard_control_sensors_health, 0);
    round_trip(s);
}

#[test]
fn sys_status_load_is_per_mille_and_never_past_full() {
    let s = SysStatus::default();
    assert_eq!(s.with_load_percent(Some(42)).load, 420);
    assert_eq!(s.with_load_percent(Some(250)).load, 1000);
    assert_eq!(s.with_load_percent(Some(u32::MAX)).load, 1000);
    assert_eq!(s.with_load_percent(None).load, 0);
}

#[test]
fn joystick_becomes_aetr_sticks_and_wild_axes_are_clamped() {
    let centre = ManualControl::default();
    assert_eq!(centre.sticks(), [1500, 1500, 1000, 1500]);
    let m = ManualControl {
        x: 1000,
        y: -1000,
        z: 500,
        r: 400,
        ..ManualControl::default()
    };
    assert_eq!(m.sticks(), [1000, 2000, 1500, 1700]);
    let wild = ManualControl {
        x: 20_000,
        y: i16::MIN,
        z: -300,
        r: i16::MIN,
        ..ManualControl::default()
    };
    assert_eq!(wild.sticks(), [1000, 2000, 1000, 1000]);
}

#[test]
fn an_invalid_joystick_axis_is_the_stick_let_go_not_full_deflection() {
    // MAVLink: INT16_MAX on an axis says the axis is invalid (a ground
    // station that does not use it).
    let m = ManualControl {
        x: i16::MAX,
        y: i16::MAX,
        z: i16::MAX,
        r: i16::MAX,
        ..ManualControl::default()
    };
    assert_eq!(m.sticks(), [1500, 1500, 1000, 1500]);
}

#[test]
fn set_mode_becomes_the_do_set_mode_command_it_means() {
    let c = CommandLong::from_set_mode(&SetMode {
        custom_mode: 3,
        target_system: 1,
        base_mode: mode_flag::CUSTOM_MODE_ENABLED,
    });
    assert_eq!(c.command, cmd::DO_SET_MODE);
    assert_eq!(c.target_system, 1);
    assert_eq!(c.param1, f32::from(mode_flag::CUSTOM_MODE_ENABLED));
    assert_eq!(c.param2, 3.0);
    assert_eq!(c.param3, 0.0);
}

#[test]
fn an_unknown_local_position_is_nan_on_the_wire_not_zero() {
    let m = LocalPositionNed {
        time_boot_ms: 1,
        x: f32::NAN,
        y: f32::NAN,
        z: -0.5,
        vx: f32::NAN,
        vy: f32::NAN,
        vz: 0.25,
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, 0, OURS, &mut b);
    // 12 bytes of framing and the 28-byte payload (nothing trailing is zero).
    assert_eq!(n, 40);
    let mut p = Parser::new();
    let f = b[..n].iter().find_map(|&x| p.push(x)).expect("frame");
    let back = f.parse::<LocalPositionNed>().expect("local position");
    assert!(back.x.is_nan() && back.y.is_nan() && back.vx.is_nan());
    assert_eq!(back.z, -0.5);
}
