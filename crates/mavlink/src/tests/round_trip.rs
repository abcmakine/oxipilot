// SPDX-License-Identifier: BSD-3-Clause
//! Messages survive encoding and parsing.

use super::*;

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
