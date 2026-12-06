// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink framing and message tests.

use super::*;

const OURS: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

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

#[test]
fn gps_raw_int_round_trips_with_its_extensions() {
    let m = GpsRawInt {
        time_usec: 1_794_313_815_250_000,
        lat: 410_082_000,
        lon: 289_784_000,
        alt: 82_300,
        eph: 135,
        epv: u16::MAX,
        vel: 150,
        cog: 0,
        fix_type: 3,
        satellites_visible: 14,
        alt_ellipsoid: 120_500,
        h_acc: 1200,
        v_acc: 2500,
        vel_acc: 300,
        hdg_acc: 0,
        yaw: 0,
    };
    round_trip(m);
    // The base fields sit where the specification puts them.
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(
        &m,
        0,
        Endpoint {
            sysid: 1,
            compid: 1,
        },
        &mut b,
    );
    let p = &b[HEADER_LEN..n - 2];
    assert_eq!(&p[8..12], &410_082_000i32.to_le_bytes());
    assert_eq!((p[28], p[29]), (3, 14));
    assert_eq!(&p[34..38], &1200u32.to_le_bytes());
}

#[test]
fn rc_channels_and_servo_output_round_trip() {
    round_trip(RcChannels {
        time_boot_ms: 123_456,
        chan1_raw: 1000,
        chan2_raw: 1100,
        chan3_raw: 1200,
        chan4_raw: 1300,
        chan5_raw: 1400,
        chan6_raw: 1500,
        chan7_raw: 1600,
        chan8_raw: 1700,
        chan9_raw: 1800,
        chan10_raw: 1900,
        chan11_raw: 2000,
        chan12_raw: 988,
        chan13_raw: 2012,
        chan14_raw: 1501,
        chan15_raw: 1499,
        chan16_raw: 1234,
        chan17_raw: u16::MAX,
        chan18_raw: u16::MAX,
        chancount: 16,
        rssi: 200,
    });
    round_trip(ServoOutputRaw {
        time_usec: 4_000_000_000,
        servo1_raw: 1000,
        servo2_raw: 1250,
        servo3_raw: 1500,
        servo4_raw: 2000,
        servo5_raw: 1001,
        servo6_raw: 1002,
        servo7_raw: 1003,
        servo8_raw: 1999,
        port: 1,
        servo9_raw: 1100,
        servo10_raw: 0,
        servo11_raw: 0,
        servo12_raw: 0,
        servo13_raw: 0,
        servo14_raw: 0,
        servo15_raw: 0,
        servo16_raw: 2000,
    });
    round_trip(EscStatus {
        time_usec: 123_456_789,
        rpm0: 8571,
        rpm1: 0,
        rpm2: 30_000,
        rpm3: -1,
        index: 4,
        ..EscStatus::default()
    });
}

#[test]
fn param_value_round_trips_with_its_name() {
    let m = ParamValue {
        param_value: 12.5,
        param_count: 13,
        param_index: 6,
        param_id: Name16::from_name("RTL_RETURN_ALT"),
        param_type: param_type::REAL32,
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(
        &m,
        3,
        Endpoint {
            sysid: 1,
            compid: 1,
        },
        &mut b,
    );
    let mut p = Parser::new();
    let f = b[..n].iter().find_map(|&x| p.push(x)).expect("frame");
    let back = f.parse::<ParamValue>().expect("PARAM_VALUE");
    assert_eq!(back, m);
    assert_eq!(back.param_id.as_str(), Some("RTL_RETURN_ALT"));
}

fn round_trip<M: Message + PartialEq + core::fmt::Debug + Copy>(m: M) {
    let mut out = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, 7, OURS, &mut out);
    let mut p = Parser::new();
    let mut got = None;
    for &b in &out[..n] {
        if let Some(f) = p.push(b) {
            got = Some(f);
        }
    }
    let f = got.expect("frame was not decoded");
    assert_eq!(f.seq, 7);
    assert_eq!(f.from, OURS);
    assert_eq!(f.parse::<M>(), Some(m));
    assert_eq!(p.dropped(), 0);
}

#[test]
fn all_messages_round_trip() {
    round_trip(Heartbeat {
        custom_mode: custom_mode::ALT_HOLD,
        mav_type: 2,
        autopilot: 0,
        base_mode: mode_flag::CUSTOM_MODE_ENABLED | mode_flag::SAFETY_ARMED,
        system_status: state::ACTIVE,
        mavlink_version: 3,
    });
    round_trip(SetMode {
        custom_mode: 4,
        target_system: 1,
        base_mode: 1,
    });
    round_trip(Attitude {
        time_boot_ms: 123_456,
        roll: 0.1,
        pitch: -0.2,
        yaw: 3.0,
        rollspeed: 0.01,
        pitchspeed: 0.02,
        yawspeed: -0.03,
    });
    round_trip(GlobalPositionInt {
        time_boot_ms: 9,
        lat: 410_000_000,
        lon: -290_000_000,
        alt: 120_000,
        relative_alt: 5_000,
        vx: -120,
        vy: 30,
        vz: -50,
        hdg: 27_000,
    });
    round_trip(LocalPositionNed {
        time_boot_ms: 77,
        x: 1.5,
        y: -2.0,
        z: -0.3,
        vx: 0.1,
        vy: 0.0,
        vz: -0.2,
    });
    round_trip(ManualControl {
        x: 1000,
        y: -500,
        z: 400,
        r: 0,
        buttons: 0,
        target: 1,
    });
    round_trip(CommandLong {
        param1: 1.0,
        command: cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    });
    round_trip(CommandAck {
        command: cmd::COMPONENT_ARM_DISARM,
        result: result::DENIED,
    });
}

#[test]
fn trailing_zeros_are_truncated_and_the_receiver_fills_them_in() {
    let m = CommandLong {
        param1: 1.0,
        ..CommandLong::default()
    };
    let mut out = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, 0, OURS, &mut out);
    // Everything except param1 is zero: the payload shrinks to 4 bytes.
    assert_eq!(out[1], 4);
    assert_eq!(n, HEADER_LEN + 4 + 2);
    let mut p = Parser::new();
    let f = out[..n].iter().find_map(|&b| p.push(b)).unwrap();
    assert_eq!(f.parse::<CommandLong>(), Some(m));
    // A message that is all zeros still carries at least one byte.
    let n = encode(&CommandAck::default(), 0, OURS, &mut out);
    assert_eq!(out[1], 1);
    assert_eq!(n, HEADER_LEN + 1 + 2);
}

#[test]
fn recovers_from_garbage_and_a_corrupt_frame() {
    let hb = Heartbeat {
        mav_type: 6,
        mavlink_version: 3,
        ..Heartbeat::default()
    };
    let mut a = [0u8; MAX_FRAME_LEN];
    let n = encode(&hb, 1, OURS, &mut a);
    let mut stream = [0u8; 3 * MAX_FRAME_LEN];
    let mut k = 0;
    for b in [0x11, 0xFD, 0x22, 0x33] {
        stream[k] = b; // garbage (a wrong STX included)
        k += 1;
    }
    let corrupt_start = k;
    stream[k..k + n].copy_from_slice(&a[..n]);
    k += n;
    stream[corrupt_start + 12] ^= 0xFF; // the payload of the first copy is corrupt
    stream[k..k + n].copy_from_slice(&a[..n]);
    k += n;
    let mut p = Parser::new();
    let mut received = stream[..k].iter().filter_map(|&b| p.push(b)).count();
    // The length of a wrong STX can hold back the end of the stream; in UDP
    // the datagram boundary cuts this wait.
    while p.end_of_datagram().is_some() {
        received += 1;
    }
    assert_eq!(received, 1, "only the intact copy");
    assert!(p.dropped() > 0);
}

#[test]
fn unknown_message_is_skipped_and_the_next_one_is_read() {
    // A frame with an unknown id (e.g. #147 BATTERY_STATUS) cannot be validated.
    let mut x = [STX_V2, 2, 0, 0, 0, 1, 1, 147, 0, 0, 0xAA, 0xBB, 0x12, 0x34];
    x[1] = 2;
    let mut a = [0u8; MAX_FRAME_LEN];
    let n = encode(
        &CommandAck {
            command: 400,
            result: 0,
        },
        2,
        OURS,
        &mut a,
    );
    let mut p = Parser::new();
    let mut received = 0;
    for &b in x.iter().chain(&a[..n]) {
        received += usize::from(p.push(b).is_some());
    }
    assert_eq!(received, 1);
}

#[test]
fn log_message_crc_extras_are_computed_from_the_definitions() {
    let tgt = [
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
    ];
    let rl = [
        ("uint16_t", "start", 0),
        ("uint16_t", "end", 0),
        tgt[0],
        tgt[1],
    ];
    assert_eq!(
        crc_extra("LOG_REQUEST_LIST", &rl),
        LogRequestList::CRC_EXTRA
    );
    let le = [
        ("uint32_t", "time_utc", 0),
        ("uint32_t", "size", 0),
        ("uint16_t", "id", 0),
        ("uint16_t", "num_logs", 0),
        ("uint16_t", "last_log_num", 0),
    ];
    assert_eq!(crc_extra("LOG_ENTRY", &le), LogEntry::CRC_EXTRA);
    let rd = [
        ("uint32_t", "ofs", 0),
        ("uint32_t", "count", 0),
        ("uint16_t", "id", 0),
        tgt[0],
        tgt[1],
    ];
    assert_eq!(
        crc_extra("LOG_REQUEST_DATA", &rd),
        LogRequestData::CRC_EXTRA
    );
    let ld = [
        ("uint32_t", "ofs", 0),
        ("uint16_t", "id", 0),
        ("uint8_t", "count", 0),
        ("uint8_t", "data", 90),
    ];
    assert_eq!(crc_extra("LOG_DATA", &ld), LogData::CRC_EXTRA);
    assert_eq!(crc_extra("LOG_REQUEST_END", &tgt), LogRequestEnd::CRC_EXTRA);
    for id in [117, 118, 119, 120, 122] {
        assert!(known_crc_extra(id).is_some(), "{id}");
    }
    // LOG_ERASE (#121) is not supported: the parser skips it.
    assert_eq!(known_crc_extra(121), None);
}

#[test]
fn logging_data_crc_extra_comes_from_its_definition_and_it_round_trips() {
    let f = [
        ("uint16_t", "sequence", 0),
        ("uint8_t", "target_system", 0),
        ("uint8_t", "target_component", 0),
        ("uint8_t", "length", 0),
        ("uint8_t", "first_message_offset", 0),
        ("uint8_t", "data", 249),
    ];
    assert_eq!(crc_extra("LOGGING_DATA", &f), LoggingData::CRC_EXTRA);
    assert_eq!(known_crc_extra(266), Some(LoggingData::CRC_EXTRA));
    let mut data = [0u8; 249];
    for (i, b) in data.iter_mut().enumerate() {
        *b = u8::try_from(i).unwrap().wrapping_mul(3) | 1;
    }
    // A full payload: 255 bytes, the largest a MAVLink 2 frame carries.
    round_trip(LoggingData {
        sequence: 65535,
        target_system: 0,
        target_component: 0,
        length: 249,
        first_message_offset: 17,
        data: Data249(data),
    });
}

#[test]
fn component_metadata_crc_extra_comes_from_its_definition_and_it_round_trips() {
    let f = [
        ("uint32_t", "time_boot_ms", 0),
        ("uint32_t", "file_crc", 0),
        ("char", "uri", 100),
    ];
    assert_eq!(
        crc_extra("COMPONENT_METADATA", &f),
        ComponentMetadata::CRC_EXTRA
    );
    assert_eq!(known_crc_extra(397), Some(ComponentMetadata::CRC_EXTRA));
    let m = ComponentMetadata {
        time_boot_ms: 12_345,
        file_crc: 0xDEAD_BEEF,
        uri: Text100::from_text("general.json"),
    };
    assert_eq!(m.uri.as_str(), Some("general.json"));
    round_trip(m);
}

#[test]
fn log_messages_round_trip() {
    round_trip(LogRequestList {
        start: 0,
        end: 0xFFFF,
        target_system: 1,
        target_component: 1,
    });
    round_trip(LogEntry {
        time_utc: 0,
        size: 1_234_567,
        id: 3,
        num_logs: 4,
        last_log_num: 3,
    });
    round_trip(LogRequestData {
        ofs: 90 * 1000,
        count: u32::MAX,
        id: 2,
        target_system: 1,
        target_component: 1,
    });
    let mut data = [0u8; LOG_DATA_LEN];
    for (i, b) in data.iter_mut().enumerate() {
        *b = u8::try_from(i).unwrap().wrapping_mul(7);
    }
    round_trip(LogData {
        ofs: 900,
        id: 2,
        count: 90,
        data: Data90(data),
    });
    round_trip(LogRequestEnd {
        target_system: 1,
        target_component: 1,
    });
}

#[test]
fn a_short_last_log_chunk_keeps_its_zero_padding() {
    // A last chunk of 10 bytes: the 80 zero bytes after it are cut off the
    // wire and come back as zeros.
    let mut data = [0u8; LOG_DATA_LEN];
    data[..10].copy_from_slice(&[0xA5; 10]);
    let m = LogData {
        ofs: 180,
        id: 0,
        count: 10,
        data: Data90(data),
    };
    let mut out = [0u8; MAX_FRAME_LEN];
    let n = encode(&m, 0, OURS, &mut out);
    assert_eq!(n, HEADER_LEN + 4 + 2 + 1 + 10 + 2);
    let mut p = Parser::new();
    let f = out[..n].iter().find_map(|&b| p.push(b)).expect("frame");
    assert_eq!(f.parse::<LogData>(), Some(m));
}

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

/// The bench's host writes of 2026-11-21: `len` bytes of whole GCS
/// heartbeats padded with zero bytes.
fn heartbeat_write(len: usize) -> ([u8; 300], usize) {
    let hb = Heartbeat {
        mav_type: 6,
        mavlink_version: 3,
        ..Heartbeat::default()
    };
    let mut f = [0u8; MAX_FRAME_LEN];
    let n = encode(&hb, 0, OURS, &mut f);
    assert_eq!(n, 21);
    let mut out = [0u8; 300];
    let mut k = 0;
    while k + n <= len {
        out[k..k + n].copy_from_slice(&f[..n]);
        k += n;
    }
    (out, len)
}

/// Feeds bytes as the firmware's link loop does (frames from `push`, then
/// the ones still buffered from `poll`); returns (heartbeats, list requests).
fn feed(p: &mut Parser, bytes: &[u8]) -> (usize, usize) {
    let mut counts = (0, 0);
    let take = |f: Frame, c: &mut (usize, usize)| {
        if f.parse::<Heartbeat>().is_some() {
            c.0 += 1;
        } else if f.parse::<ParamRequestList>().is_some() {
            c.1 += 1;
        }
    };
    for &b in bytes {
        if let Some(f) = p.push(b) {
            take(f, &mut counts);
            while let Some(f) = p.poll() {
                take(f, &mut counts);
            }
        }
    }
    counts
}

fn list_request() -> ([u8; MAX_FRAME_LEN], usize) {
    let mut f = [0u8; MAX_FRAME_LEN];
    let n = encode(
        &ParamRequestList {
            target_system: 1,
            target_component: 1,
        },
        0,
        OURS,
        &mut f,
    );
    (f, n)
}

#[test]
fn whole_writes_of_padded_heartbeats_leave_the_parser_clean() {
    // 64, 65, 84, 105, 200, 300 bytes, each received whole.
    let mut p = Parser::new();
    for len in [64, 65, 84, 105, 200, 300] {
        let (w, n) = heartbeat_write(len);
        let (hb, _) = feed(&mut p, &w[..n]);
        assert_eq!(hb, len / 21, "{len}");
    }
    let (r, n) = list_request();
    assert_eq!(feed(&mut p, &r[..n]), (0, 1));
    assert_eq!(p.pending(), 0);
}

#[test]
fn only_first_packets_of_the_bench_writes_do_not_hold_the_next_requests_back() {
    // What reached the vehicle on the bench: the first 64-byte packet of
    // each write longer than 64 (the host gave up on the rest), then three
    // list requests. A heartbeat cut after its STX makes the next packet's
    // STX a length byte (0xFD: 253) and that heartbeat's length (9) the
    // incompatibility flags: signed, so a 278-byte frame, which the parser
    // used to wait for with the requests sitting in it. The 9 also carries
    // a flag no MAVLink 2 frame has, so the candidate is refused at once.
    let mut p = Parser::new();
    for len in [64, 65, 84, 105, 200, 300] {
        let (w, _) = heartbeat_write(len);
        let _ = feed(&mut p, &w[..64]);
    }
    let (r, n) = list_request();
    let mut answered = 0;
    for _ in 0..3 {
        answered += feed(&mut p, &r[..n]).1;
    }
    assert_eq!(answered, 3);
    assert_eq!(p.pending(), 0);
    // The cut at a pause (what the firmware does after a quiet gap, for a
    // candidate whose flags do read as valid) finds nothing left.
    assert!(p.end_of_datagram().is_none());
}

#[test]
fn an_stx_inside_an_unknown_message_does_not_hold_back_the_next_frame() {
    // An unknown id (#147) whose payload holds an STX followed by bytes
    // that read as a header claiming 255 bytes and a signature: stepping
    // into it would wait for 280 bytes before the frame behind it is seen.
    let x = [
        STX_V2, 4, 0, 0, 0, 1, 1, 147, 0, 0, STX_V2, 0xFF, 0x01, 0x00, 0x12, 0x34,
    ];
    let mut a = [0u8; MAX_FRAME_LEN];
    let ack = CommandAck {
        command: 400,
        result: 0,
    };
    let n = encode(&ack, 2, OURS, &mut a);
    let mut p = Parser::new();
    let mut received = 0;
    for &b in x.iter().chain(&a[..n]) {
        received += usize::from(p.push(b).is_some());
    }
    assert_eq!(received, 1, "the known frame arrives with its last byte");
    assert_eq!(p.pending(), 0);
}

#[test]
fn a_frame_with_an_unknown_incompatibility_flag_is_not_read() {
    let mut a = [0u8; MAX_FRAME_LEN];
    let ack = CommandAck {
        command: 400,
        result: 0,
    };
    let n = encode(&ack, 2, OURS, &mut a);
    // A copy with a flag this parser does not know and a checksum that
    // matches it, then a clean copy.
    let mut flagged = a;
    flagged[2] = 0x02;
    let end = HEADER_LEN + usize::from(flagged[1]);
    let extra = known_crc_extra(77).expect("COMMAND_ACK");
    let c = crc_accumulate(extra, crc(&flagged[1..end]));
    flagged[end..end + 2].copy_from_slice(&c.to_le_bytes());
    let mut p = Parser::new();
    let mut received = 0;
    for &b in flagged[..n].iter().chain(&a[..n]) {
        received += usize::from(p.push(b).is_some());
    }
    assert_eq!(received, 1, "only the copy without the flag");
}

fn adsb_sample() -> AdsbVehicle {
    AdsbVehicle {
        icao_address: 0x00AB_CDEF,
        lat_1e7: 410_123_456,
        lon_1e7: 289_876_543,
        altitude_mm: 1_524_000,
        heading_cdeg: 27_000,
        hor_velocity_cmps: 12_000,
        ver_velocity_cmps: -250,
        flags: adsb_flags::VALID_COORDS | adsb_flags::VALID_ALTITUDE | adsb_flags::VALID_CALLSIGN,
        squawk: 0o7000,
        altitude_type: 0,
        callsign: Callsign::from_name("THY1AB"),
        emitter_type: 1,
        tslc_s: 1,
    }
}

#[test]
fn adsb_vehicle_crc_extra_is_computed_from_its_definition() {
    let f = [
        ("uint32_t", "ICAO_address", 0),
        ("int32_t", "lat", 0),
        ("int32_t", "lon", 0),
        ("int32_t", "altitude", 0),
        ("uint16_t", "heading", 0),
        ("uint16_t", "hor_velocity", 0),
        ("int16_t", "ver_velocity", 0),
        ("uint16_t", "flags", 0),
        ("uint16_t", "squawk", 0),
        ("uint8_t", "altitude_type", 0),
        ("char", "callsign", 9),
        ("uint8_t", "emitter_type", 0),
        ("uint8_t", "tslc", 0),
    ];
    assert_eq!(crc_extra("ADSB_VEHICLE", &f), AdsbVehicle::CRC_EXTRA);
}

#[test]
fn a_traffic_report_survives_framing_and_parsing() {
    let m = adsb_sample();
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(
        &m,
        7,
        Endpoint {
            sysid: 1,
            compid: 156,
        },
        &mut b,
    );
    let mut p = TrafficParser::traffic();
    let f = b[..n].iter().find_map(|&x| p.push(x)).expect("a frame");
    assert_eq!(f.from.compid, 156);
    let back: AdsbVehicle = f.parse().expect("ADSB_VEHICLE");
    assert_eq!(back, m);
    assert_eq!(back.callsign.as_str(), Some("THY1AB"));
    assert!(!back.simulated());
}

#[test]
fn the_ground_station_parser_does_not_read_traffic_reports() {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&adsb_sample(), 0, OURS, &mut b);
    let mut p = Parser::new();
    assert!(b[..n].iter().all(|&x| p.push(x).is_none()));
}

#[test]
fn a_call_sign_keeps_its_terminating_nul() {
    let c = Callsign::from_name("ABCDEFGHIJK");
    assert_eq!(c.as_str(), Some("ABCDEFGH"));
    assert_eq!(c.0[8], 0);
}

#[test]
fn a_simulated_target_says_so() {
    let mut m = adsb_sample();
    m.flags |= adsb_flags::SIMULATED;
    assert!(m.simulated());
}

/// A MAVLink 1 frame of `m` (full payload, one-byte id).
fn v1_frame<M: Message>(m: &M, seq: u8, from: Endpoint) -> ([u8; MAX_FRAME_LEN], usize) {
    let mut payload = [0u8; 255];
    m.write(&mut payload);
    let len = M::LEN;
    let mut out = [0u8; MAX_FRAME_LEN];
    out[0] = STX_V1;
    out[1] = u8::try_from(len).unwrap();
    out[2] = seq;
    out[3] = from.sysid;
    out[4] = from.compid;
    out[5] = u8::try_from(M::ID).unwrap();
    out[6..6 + len].copy_from_slice(&payload[..len]);
    let c = crc_accumulate(M::CRC_EXTRA, crc(&out[1..6 + len]));
    out[6 + len..8 + len].copy_from_slice(&c.to_le_bytes());
    (out, 8 + len)
}

#[test]
fn a_mavlink_1_traffic_report_is_read_only_by_a_parser_that_asks_for_it() {
    let m = adsb_sample();
    let (b, n) = v1_frame(
        &m,
        3,
        Endpoint {
            sysid: 1,
            compid: 156,
        },
    );
    let mut v2 = Parser::new();
    assert!(b[..n].iter().all(|&x| v2.push(x).is_none()));
    let mut v1 = TrafficParser::traffic();
    let f = b[..n].iter().find_map(|&x| v1.push(x)).expect("a frame");
    assert_eq!((f.seq, f.from.sysid, f.from.compid), (3, 1, 156));
    assert_eq!(f.parse::<AdsbVehicle>(), Some(m));
}

#[test]
fn mavlink_1_and_2_frames_mix_on_one_stream_with_garbage_between() {
    let m = adsb_sample();
    let hb = Heartbeat {
        mav_type: 27,
        ..Heartbeat::default()
    };
    let from = Endpoint {
        sysid: 1,
        compid: 156,
    };
    let (a, na) = v1_frame(&hb, 0, from);
    let mut b2 = [0u8; MAX_FRAME_LEN];
    let nb = encode(&m, 1, from, &mut b2);
    let (c, nc) = v1_frame(&m, 2, from);
    let mut stream = [0u8; 3 * MAX_FRAME_LEN + 8];
    let mut k = 0;
    for part in [
        &[0x55u8, 0xFE, 0x00][..],
        &a[..na],
        &[0x12, 0xFD][..],
        &b2[..nb],
        &c[..nc],
    ] {
        stream[k..k + part.len()].copy_from_slice(part);
        k += part.len();
    }
    let mut p = TrafficParser::traffic();
    let mut ids = [0u32; 4];
    let mut got = 0;
    for &x in &stream[..k] {
        if let Some(f) = p.push(x) {
            ids[got] = f.msgid;
            got += 1;
        }
    }
    assert_eq!(&ids[..got], &[0, 246, 246]);
}

fn frame_of<M: Message>(m: &M, from: Endpoint) -> Frame {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(m, 0, from, &mut b);
    let mut p = TrafficParser::traffic();
    b[..n].iter().find_map(|&x| p.push(x)).expect("a frame")
}

const RECEIVER: Endpoint = Endpoint {
    sysid: 1,
    compid: 156,
};

fn adsb_heartbeat() -> Heartbeat {
    Heartbeat {
        mav_type: MAV_TYPE_ADSB,
        ..Heartbeat::default()
    }
}

#[test]
fn a_board_without_a_receiver_says_nothing_about_one() {
    let mut r = Receiver::new();
    assert_eq!(r.poll(0), None);
    assert_eq!(r.poll(60_000), None);
}

#[test]
fn a_silent_receiver_is_lost_after_three_seconds_and_regained_when_heard() {
    let mut r = Receiver::new();
    assert_eq!(
        r.on_frame(&frame_of(&adsb_heartbeat(), RECEIVER), 1_000),
        Heard::Other
    );
    assert!(r.identified());
    assert_eq!(r.poll(1_000), None, "first heard: no line");
    assert_eq!(r.poll(4_000), None, "3 s is not yet past the limit");
    assert_eq!(r.poll(4_001), Some(Presence::Lost));
    assert_eq!(r.poll(9_000), None, "said once");
    let _ = r.on_frame(&frame_of(&adsb_heartbeat(), RECEIVER), 9_500);
    assert_eq!(r.poll(9_500), Some(Presence::Regained));
    assert_eq!(r.poll(9_600), None);
}

#[test]
fn reports_from_the_identified_receiver_keep_it_alive_without_heartbeats() {
    let mut r = Receiver::new();
    let _ = r.on_frame(&frame_of(&adsb_heartbeat(), RECEIVER), 0);
    for t in (1_000..20_000).step_by(1_000) {
        assert!(matches!(
            r.on_frame(&frame_of(&adsb_sample(), RECEIVER), t),
            Heard::Report(_)
        ));
        assert_eq!(r.poll(t), None, "{t}");
    }
    assert_eq!(r.reports(), 19);
}

#[test]
fn reports_from_another_component_do_not_count_as_the_receiver_alive() {
    let mut r = Receiver::new();
    let _ = r.on_frame(&frame_of(&adsb_heartbeat(), RECEIVER), 0);
    let other = Endpoint {
        sysid: 1,
        compid: 1,
    };
    assert!(matches!(
        r.on_frame(&frame_of(&adsb_sample(), other), 2_000),
        Heard::Report(_)
    ));
    assert_eq!(r.poll(3_500), Some(Presence::Lost));
}

#[test]
fn a_simulated_target_is_counted_and_not_passed_on() {
    let mut r = Receiver::new();
    let mut m = adsb_sample();
    m.flags |= adsb_flags::SIMULATED;
    assert_eq!(r.on_frame(&frame_of(&m, RECEIVER), 0), Heard::Simulated);
    assert_eq!((r.reports(), r.simulated()), (0, 1));
}

#[test]
fn a_heartbeat_of_another_type_does_not_identify_a_receiver() {
    let mut r = Receiver::new();
    let gcs = Heartbeat {
        mav_type: 6,
        ..Heartbeat::default()
    };
    let _ = r.on_frame(&frame_of(&gcs, RECEIVER), 0);
    assert!(!r.identified());
    assert_eq!(r.poll(10_000), None);
}

#[test]
fn the_presence_clock_survives_the_millisecond_wrap() {
    let mut r = Receiver::new();
    let _ = r.on_frame(&frame_of(&adsb_heartbeat(), RECEIVER), u32::MAX - 500);
    assert_eq!(r.poll(1_000), None);
    assert_eq!(r.poll(2_600), Some(Presence::Lost));
}

/// A v2 frame of an id this crate does not know (`UAVIONIX_ADSB_TRANSCEIVER_HEALTH_REPORT`, 10003, here
/// with a made-up one-byte payload and CRC: an unknown id cannot be checked anyway).
fn unknown_v2(id: u32) -> [u8; 13] {
    let i = id.to_le_bytes();
    [
        STX_V2, 1, 0, 0, 0, 1, 156, i[0], i[1], i[2], 0x01, 0xAA, 0xBB,
    ]
}

#[test]
fn a_traffic_port_counts_the_receivers_own_messages_and_names_the_last() {
    let mut p = TrafficParser::traffic();
    let mut stream = [0u8; 13 + MAX_FRAME_LEN];
    stream[..13].copy_from_slice(&unknown_v2(10_003));
    let mut hb = [0u8; MAX_FRAME_LEN];
    let n = encode(&adsb_heartbeat(), 0, RECEIVER, &mut hb);
    stream[13..13 + n].copy_from_slice(&hb[..n]);
    let got = stream[..13 + n].iter().filter_map(|&x| p.push(x)).count();
    assert_eq!(got, 1, "the heartbeat behind it still comes through");
    assert_eq!((p.unknown(), p.crc_failed()), (1, 0));
    assert_eq!(p.last_rejected(), Some((STX_V2, 10_003, false)));
}

#[test]
fn a_traffic_port_counts_a_known_message_whose_crc_fails() {
    let mut p = TrafficParser::traffic();
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&adsb_heartbeat(), 0, RECEIVER, &mut b);
    b[n - 1] ^= 0xFF;
    assert!(b[..n].iter().all(|&x| p.push(x).is_none()));
    assert_eq!(p.crc_failed(), 1);
    assert_eq!(p.last_rejected(), Some((STX_V2, 0, true)));
}

#[test]
fn the_ground_station_parser_records_no_rejects() {
    let mut p = Parser::new();
    let f = unknown_v2(10_003);
    let mut hb = [0u8; MAX_FRAME_LEN];
    let n = encode(&adsb_heartbeat(), 0, RECEIVER, &mut hb);
    for &x in f.iter().chain(&hb[..n]) {
        let _ = p.push(x);
    }
    assert_eq!(
        (p.unknown(), p.crc_failed(), p.last_rejected()),
        (0, 0, None)
    );
}

#[test]
fn autopilot_version_crc_extra_comes_from_its_definition_and_it_round_trips() {
    let f = [
        ("uint64_t", "capabilities", 0),
        ("uint64_t", "uid", 0),
        ("uint32_t", "flight_sw_version", 0),
        ("uint32_t", "middleware_sw_version", 0),
        ("uint32_t", "os_sw_version", 0),
        ("uint32_t", "board_version", 0),
        ("uint16_t", "vendor_id", 0),
        ("uint16_t", "product_id", 0),
        ("uint8_t", "flight_custom_version", 8),
        ("uint8_t", "middleware_custom_version", 8),
        ("uint8_t", "os_custom_version", 8),
    ];
    assert_eq!(
        crc_extra("AUTOPILOT_VERSION", &f),
        AutopilotVersion::CRC_EXTRA
    );
    assert_eq!(known_crc_extra(148), Some(AutopilotVersion::CRC_EXTRA));
    let mut uid2 = [0u8; 18];
    uid2[..12].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
    round_trip(AutopilotVersion {
        capabilities: capability::MAVLINK2 | capability::PARAM_FLOAT,
        uid: 0x0102_0304_0506_0708,
        flight_sw_version: sw_version(0, 1, 0, version_type::DEV),
        flight_custom_version: Bytes8(*b"b844767a"),
        uid2: Bytes18(uid2),
        ..AutopilotVersion::default()
    });
}

#[test]
fn autopilot_version_fields_sit_where_the_specification_puts_them() {
    let m = AutopilotVersion {
        flight_sw_version: sw_version(0, 1, 0, version_type::DEV),
        flight_custom_version: Bytes8(*b"b844767a"),
        ..AutopilotVersion::default()
    };
    let mut p = [0u8; 78];
    m.write(&mut p);
    // uint64 x2, then flight_sw_version at byte 16.
    assert_eq!(&p[16..20], &0x0001_0000u32.to_le_bytes());
    // After four uint32 and two uint16: the custom version at byte 36.
    assert_eq!(&p[36..44], b"b844767a");
}

#[test]
fn version_number_is_major_minor_patch_and_type() {
    assert_eq!(sw_version(0, 1, 0, version_type::DEV), 0x0001_0000);
    assert_eq!(sw_version(1, 2, 3, version_type::OFFICIAL), 0x0102_03FF);
}
