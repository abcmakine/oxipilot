// SPDX-License-Identifier: BSD-3-Clause
//! ADS-B traffic: MAVLink 1 frames, the receiver's presence and rejects.

use super::*;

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
