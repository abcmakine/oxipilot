// SPDX-License-Identifier: BSD-3-Clause
//! The checksum and the `CRC_EXTRA` constants against their definitions.

use super::*;

#[test]
fn crc_known_check_value() {
    // The CRC-16/MCRF4XX check value.
    assert_eq!(crc(b"123456789"), 0x6F91);
}

#[test]
fn crc_extra_constants_are_computed_from_the_definitions() {
    // Fields in wire order (decreasing by size, extensions excluded),
    // with the C types and names from common.xml.
    let hb = [
        ("uint32_t", "custom_mode", 0),
        ("uint8_t", "type", 0),
        ("uint8_t", "autopilot", 0),
        ("uint8_t", "base_mode", 0),
        ("uint8_t", "system_status", 0),
        ("uint8_t", "mavlink_version", 0),
    ];
    assert_eq!(crc_extra("HEARTBEAT", &hb), Heartbeat::CRC_EXTRA);
    let sm = [
        ("uint32_t", "custom_mode", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "base_mode", 0),
    ];
    assert_eq!(crc_extra("SET_MODE", &sm), SetMode::CRC_EXTRA);
    let at = [
        ("uint32_t", "time_boot_ms", 0),
        ("float", "roll", 0),
        ("float", "pitch", 0),
        ("float", "yaw", 0),
        ("float", "rollspeed", 0),
        ("float", "pitchspeed", 0),
        ("float", "yawspeed", 0),
    ];
    assert_eq!(crc_extra("ATTITUDE", &at), Attitude::CRC_EXTRA);
    let gp = [
        ("uint32_t", "time_boot_ms", 0),
        ("int32_t", "lat", 0),
        ("int32_t", "lon", 0),
        ("int32_t", "alt", 0),
        ("int32_t", "relative_alt", 0),
        ("int16_t", "vx", 0),
        ("int16_t", "vy", 0),
        ("int16_t", "vz", 0),
        ("uint16_t", "hdg", 0),
    ];
    assert_eq!(
        crc_extra("GLOBAL_POSITION_INT", &gp),
        GlobalPositionInt::CRC_EXTRA
    );
    let lp = [
        ("uint32_t", "time_boot_ms", 0),
        ("float", "x", 0),
        ("float", "y", 0),
        ("float", "z", 0),
        ("float", "vx", 0),
        ("float", "vy", 0),
        ("float", "vz", 0),
    ];
    assert_eq!(
        crc_extra("LOCAL_POSITION_NED", &lp),
        LocalPositionNed::CRC_EXTRA
    );
    let mc = [
        ("int16_t", "x", 0),
        ("int16_t", "y", 0),
        ("int16_t", "z", 0),
        ("int16_t", "r", 0),
        ("uint16_t", "buttons", 0),
        ("uint8_t", "target", 0),
    ];
    assert_eq!(crc_extra("MANUAL_CONTROL", &mc), ManualControl::CRC_EXTRA);
    let cl = [
        ("float", "param1", 0),
        ("float", "param2", 0),
        ("float", "param3", 0),
        ("float", "param4", 0),
        ("float", "param5", 0),
        ("float", "param6", 0),
        ("float", "param7", 0),
        ("uint16_t", "command", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("uint8_t", "confirmation", 0),
    ];
    assert_eq!(crc_extra("COMMAND_LONG", &cl), CommandLong::CRC_EXTRA);
    let ci = [
        ("float", "param1", 0),
        ("float", "param2", 0),
        ("float", "param3", 0),
        ("float", "param4", 0),
        ("int32_t", "x", 0),
        ("int32_t", "y", 0),
        ("float", "z", 0),
        ("uint16_t", "command", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("uint8_t", "frame", 0),
        ("uint8_t", "current", 0),
        ("uint8_t", "autocontinue", 0),
    ];
    assert_eq!(crc_extra("COMMAND_INT", &ci), CommandInt::CRC_EXTRA);
    let ca = [("uint16_t", "command", 0), ("uint8_t", "result", 0)];
    assert_eq!(crc_extra("COMMAND_ACK", &ca), CommandAck::CRC_EXTRA);
    let prr = [
        ("int16_t", "param_index", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("char", "param_id", 16),
    ];
    assert_eq!(
        crc_extra("PARAM_REQUEST_READ", &prr),
        ParamRequestRead::CRC_EXTRA
    );
    let prl = [
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
    ];
    assert_eq!(
        crc_extra("PARAM_REQUEST_LIST", &prl),
        ParamRequestList::CRC_EXTRA
    );
    let pv = [
        ("float", "param_value", 0),
        ("uint16_t", "param_count", 0),
        ("uint16_t", "param_index", 0),
        ("char", "param_id", 16),
        ("uint8_t", "param_type", 0),
    ];
    assert_eq!(crc_extra("PARAM_VALUE", &pv), ParamValue::CRC_EXTRA);
    let ps = [
        ("float", "param_value", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("char", "param_id", 16),
        ("uint8_t", "param_type", 0),
    ];
    assert_eq!(crc_extra("PARAM_SET", &ps), ParamSet::CRC_EXTRA);
    // Extensions (mission_type, ...) are not part of CRC_EXTRA.
    let tgt = [
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
    ];
    assert_eq!(
        crc_extra("MISSION_CURRENT", &[("uint16_t", "seq", 0)]),
        MissionCurrent::CRC_EXTRA
    );
    assert_eq!(
        crc_extra("MISSION_REQUEST_LIST", &tgt),
        MissionRequestList::CRC_EXTRA
    );
    assert_eq!(
        crc_extra("MISSION_CLEAR_ALL", &tgt),
        MissionClearAll::CRC_EXTRA
    );
    let mc = [
        ("uint16_t", "count", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
    ];
    assert_eq!(crc_extra("MISSION_COUNT", &mc), MissionCount::CRC_EXTRA);
    let ma = [
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("uint8_t", "type", 0),
    ];
    assert_eq!(crc_extra("MISSION_ACK", &ma), MissionAck::CRC_EXTRA);
    let mr = [
        ("uint16_t", "seq", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
    ];
    assert_eq!(
        crc_extra("MISSION_REQUEST_INT", &mr),
        MissionRequestInt::CRC_EXTRA
    );
    let mi = [
        ("float", "param1", 0),
        ("float", "param2", 0),
        ("float", "param3", 0),
        ("float", "param4", 0),
        ("int32_t", "x", 0),
        ("int32_t", "y", 0),
        ("float", "z", 0),
        ("uint16_t", "seq", 0),
        ("uint16_t", "command", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("uint8_t", "frame", 0),
        ("uint8_t", "current", 0),
        ("uint8_t", "autocontinue", 0),
    ];
    assert_eq!(
        crc_extra("MISSION_ITEM_INT", &mi),
        MissionItemInt::CRC_EXTRA
    );
    let st = [("uint8_t", "severity", 0), ("char", "text", 50)];
    assert_eq!(crc_extra("STATUSTEXT", &st), StatusText::CRC_EXTRA);
    // SERVO_OUTPUT_RAW (#36): servo9..16_raw are extensions.
    let so = [
        ("uint32_t", "time_usec", 0),
        ("uint16_t", "servo1_raw", 0),
        ("uint16_t", "servo2_raw", 0),
        ("uint16_t", "servo3_raw", 0),
        ("uint16_t", "servo4_raw", 0),
        ("uint16_t", "servo5_raw", 0),
        ("uint16_t", "servo6_raw", 0),
        ("uint16_t", "servo7_raw", 0),
        ("uint16_t", "servo8_raw", 0),
        ("uint8_t", "port", 0),
    ];
    assert_eq!(crc_extra("SERVO_OUTPUT_RAW", &so), 222);
    // SYS_STATUS (#1): the sensors_*_extended fields are extensions.
    let ss = [
        ("uint32_t", "onboard_control_sensors_present", 0),
        ("uint32_t", "onboard_control_sensors_enabled", 0),
        ("uint32_t", "onboard_control_sensors_health", 0),
        ("uint16_t", "load", 0),
        ("uint16_t", "voltage_battery", 0),
        ("int16_t", "current_battery", 0),
        ("uint16_t", "drop_rate_comm", 0),
        ("uint16_t", "errors_comm", 0),
        ("uint16_t", "errors_count1", 0),
        ("uint16_t", "errors_count2", 0),
        ("uint16_t", "errors_count3", 0),
        ("uint16_t", "errors_count4", 0),
        ("int8_t", "battery_remaining", 0),
    ];
    assert_eq!(crc_extra("SYS_STATUS", &ss), 124);
    assert_eq!(SysStatus::CRC_EXTRA, 124);
    assert_eq!(SysStatus::ID, 1);
    assert_eq!(ServoOutputRaw::CRC_EXTRA, 222);
    assert_eq!(ServoOutputRaw::ID, 36);
    // ESC_STATUS (#291): the arrays count in the CRC with their length.
    let es = [
        ("uint64_t", "time_usec", 0),
        ("int32_t", "rpm", 4),
        ("float", "voltage", 4),
        ("float", "current", 4),
        ("uint8_t", "index", 0),
    ];
    assert_eq!(crc_extra("ESC_STATUS", &es), EscStatus::CRC_EXTRA);
    assert_eq!((EscStatus::ID, EscStatus::LEN), (291, 8 + 16 + 16 + 16 + 1));
    // RC_CHANNELS (#65).
    let names = [
        "chan1_raw",
        "chan2_raw",
        "chan3_raw",
        "chan4_raw",
        "chan5_raw",
        "chan6_raw",
        "chan7_raw",
        "chan8_raw",
        "chan9_raw",
        "chan10_raw",
        "chan11_raw",
        "chan12_raw",
        "chan13_raw",
        "chan14_raw",
        "chan15_raw",
        "chan16_raw",
        "chan17_raw",
        "chan18_raw",
    ];
    let mut rc = [("uint16_t", "", 0u8); 21];
    rc[0] = ("uint32_t", "time_boot_ms", 0);
    for (f, n) in rc[1..19].iter_mut().zip(names) {
        f.1 = n;
    }
    rc[19] = ("uint8_t", "chancount", 0);
    rc[20] = ("uint8_t", "rssi", 0);
    assert_eq!(crc_extra("RC_CHANNELS", &rc), 118);
    assert_eq!(RcChannels::CRC_EXTRA, 118);
    assert_eq!(RcChannels::ID, 65);
    // The parser validates both with these values.
    assert_eq!(known_crc_extra(36), Some(222));
    assert_eq!(known_crc_extra(65), Some(118));
}

#[test]
fn gps_raw_int_crc_extra_is_computed_from_the_definition() {
    // GPS_RAW_INT (#24); alt_ellipsoid..yaw are extensions and not part of
    // the CRC_EXTRA.
    let gr = [
        ("uint64_t", "time_usec", 0),
        ("int32_t", "lat", 0),
        ("int32_t", "lon", 0),
        ("int32_t", "alt", 0),
        ("uint16_t", "eph", 0),
        ("uint16_t", "epv", 0),
        ("uint16_t", "vel", 0),
        ("uint16_t", "cog", 0),
        ("uint8_t", "fix_type", 0),
        ("uint8_t", "satellites_visible", 0),
    ];
    assert_eq!(crc_extra("GPS_RAW_INT", &gr), GpsRawInt::CRC_EXTRA);
    assert_eq!((GpsRawInt::ID, GpsRawInt::LEN), (24, 52));
    assert_eq!(known_crc_extra(24), Some(GpsRawInt::CRC_EXTRA));
}
