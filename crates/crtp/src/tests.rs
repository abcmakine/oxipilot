// SPDX-License-Identifier: BSD-3-Clause
//! Host tests: framing round trips, garbage, split reads, corrupt
//! checksums, setpoint and battery decoding.

use crate::commander::{self, Message, Setpoint, ThrustLock};
use crate::crtp::{self, Packet, port};
use crate::pm;
use crate::syslink::{self, Frame, MAX_FRAME, Parser, kind};

fn encoded(f: &Frame) -> Vec<u8> {
    let mut buf = [0u8; MAX_FRAME];
    let n = f.encode(&mut buf).unwrap();
    buf[..n].to_vec()
}

fn feed(p: &mut Parser, bytes: &[u8]) -> Vec<Frame> {
    bytes.iter().filter_map(|&b| p.push(b)).collect()
}

#[test]
fn checksum_is_fletcher_over_type_length_and_data() {
    // type 0x14, length 0: a = 0x14, b = 0x14 + 0x14.
    assert_eq!(syslink::checksum(0x14, &[]), (0x14, 0x28));
    // type 0, len 2, data 1, 2: a = 0+2+1+2 = 5; b = 0+2+3+5 = 10.
    assert_eq!(syslink::checksum(0x00, &[1, 2]), (5, 10));
}

#[test]
fn encoded_frame_has_start_bytes_and_checksum() {
    let f = pm::battery_autoupdate();
    assert_eq!(encoded(&f), [0xBC, 0xCF, 0x14, 0x00, 0x14, 0x28]);
}

#[test]
fn frame_round_trips_through_the_parser() {
    let f = Frame::new(kind::RADIO_RAW, &[0x30, 1, 2, 3]).unwrap();
    let mut p = Parser::new();
    assert_eq!(feed(&mut p, &encoded(&f)), [f]);
    assert_eq!(p.stats().frames, 1);
}

#[test]
fn split_reads_give_the_same_frames() {
    let a = Frame::new(kind::RADIO_RAW, &[0xF3]).unwrap();
    let b = Frame::new(kind::PM_BATTERY_STATE, &[1; 13]).unwrap();
    let mut stream = encoded(&a);
    stream.extend(encoded(&b));
    for cut in 0..stream.len() {
        let mut p = Parser::new();
        let mut got = feed(&mut p, &stream[..cut]);
        got.extend(feed(&mut p, &stream[cut..]));
        assert_eq!(got, [a, b], "cut at {cut}");
    }
}

#[test]
fn garbage_before_and_between_frames_is_skipped() {
    let f = Frame::new(kind::RADIO_RSSI, &[55]).unwrap();
    let mut stream = vec![0x00, 0xBC, 0x12, 0xCF, 0xFF, 0xBC];
    stream.extend(encoded(&f));
    stream.extend([0xBC, 0xBC, 0x01]);
    stream.extend(encoded(&f));
    let mut p = Parser::new();
    assert_eq!(feed(&mut p, &stream), [f, f]);
}

#[test]
fn corrupt_checksum_drops_the_frame_and_the_next_one_still_arrives() {
    let f = Frame::new(kind::RADIO_RAW, &[0x3C, 9, 9]).unwrap();
    let mut bad = encoded(&f);
    let last = bad.len() - 1;
    bad[last] ^= 0x01;
    let mut bad_a = encoded(&f);
    bad_a[last - 1] ^= 0x80;
    let mut flipped = encoded(&f);
    flipped[5] ^= 0x04; // a data byte
    let mut stream = bad;
    stream.extend(bad_a);
    stream.extend(flipped);
    stream.extend(encoded(&f));
    let mut p = Parser::new();
    assert_eq!(feed(&mut p, &stream), [f]);
    assert_eq!(p.stats().bad_checksum, 3);
}

#[test]
fn overlong_length_is_rejected_without_reading_past_the_buffer() {
    let mut stream = vec![0xBC, 0xCF, 0x00, 200];
    stream.extend([0u8; 300]);
    let f = pm::shutdown_ack();
    stream.extend(encoded(&f));
    let mut p = Parser::new();
    assert_eq!(feed(&mut p, &stream), [f]);
    assert_eq!(p.stats().too_long, 1);
}

#[test]
fn a_start_byte_read_as_an_overlong_length_still_starts_the_real_frame() {
    // A false start (start bytes and a type in noise), then a real frame:
    // its first start byte lands where the length would be.
    let mut stream = vec![0xBC, 0xCF, 0x00];
    let f = pm::shutdown_ack();
    stream.extend(encoded(&f));
    let mut p = Parser::new();
    assert_eq!(feed(&mut p, &stream), [f]);
    assert_eq!(p.stats().too_long, 1);
}

#[test]
fn random_bytes_never_panic() {
    // xorshift: deterministic pseudo-random garbage.
    let mut x: u32 = 0x1234_5678;
    let mut p = Parser::new();
    for _ in 0..200_000 {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        let b = x.to_le_bytes()[0];
        if let Some(f) = p.push(b) {
            assert!(f.data().len() <= syslink::MTU);
            let _ = Packet::parse(f.data()).map(|c| commander::decode(&c));
            let _ = pm::battery(&f);
        }
    }
}

#[test]
fn frame_longer_than_the_mtu_cannot_be_built() {
    assert!(Frame::new(0, &[0; syslink::MTU + 1]).is_none());
    assert!(Frame::new(0, &[0; syslink::MTU]).is_some());
    let mut six = [0u8; 6];
    assert!(pm::radio_ready().encode(&mut six).is_some());
    assert!(Frame::new(0, &[1]).unwrap().encode(&mut six).is_none());
}

#[test]
fn crtp_header_carries_port_and_channel() {
    let p = Packet::parse(&[0x30, 1, 2]).unwrap();
    assert_eq!((p.port(), p.channel(), p.data()), (3, 0, &[1u8, 2][..]));
    let q = Packet::new(port::MAVLINK, 2, &[7]).unwrap();
    assert_eq!((q.port(), q.channel()), (10, 2));
    assert!(Packet::new(16, 0, &[]).is_none());
    assert!(Packet::new(0, 4, &[]).is_none());
    assert!(Packet::parse(&[]).is_none());
    assert!(Packet::parse(&[0x30; 32]).is_none());
    assert!(Packet::parse(&[0x30; 31]).is_some());
}

#[test]
fn null_packet_ignores_the_link_bits() {
    assert!(Packet::parse(&[0xF3]).unwrap().is_null());
    assert!(Packet::parse(&[0xFF]).unwrap().is_null());
    assert!(!Packet::parse(&[0xF0]).unwrap().is_null());
    assert_eq!(commander::decode(&Packet::null()), Message::Null);
}

#[test]
fn crtp_packet_rides_in_a_radio_raw_frame() {
    let p = Packet::new(port::CONSOLE, 0, b"hi").unwrap();
    let f = p.to_frame();
    assert_eq!(f.kind, kind::RADIO_RAW);
    assert_eq!(Packet::parse(f.data()), Some(p));
}

#[test]
fn console_text_is_split_into_packets() {
    let text = "0123456789".repeat(7);
    let mut got = Vec::new();
    assert_eq!(crtp::console(&text, |p| got.push(p)), 3);
    let joined: Vec<u8> = got.iter().flat_map(|p| p.data().to_vec()).collect();
    assert_eq!(joined, text.as_bytes());
    assert!(got.iter().all(|p| p.port() == port::CONSOLE));
}

#[test]
fn commander_setpoint_decodes_little_endian_fields() {
    let s = Setpoint {
        roll_deg: 5.5,
        pitch_deg: -10.0,
        yaw_rate_dps: 90.0,
        thrust: 40_000,
    };
    let p = commander::encode(&s);
    assert_eq!(p.header() & 0xF3, 0x30);
    assert_eq!(p.data().len(), 14);
    assert_eq!(&p.data()[12..], &40_000u16.to_le_bytes());
    assert_eq!(commander::decode(&p), Message::Setpoint(s));
}

#[test]
fn malformed_setpoints_are_not_setpoints() {
    let short = Packet::new(port::COMMANDER, 0, &[0; 13]).unwrap();
    assert_eq!(commander::decode(&short), Message::Other);
    let mut d = [0u8; 14];
    d[0..4].copy_from_slice(&f32::NAN.to_le_bytes());
    let nan = Packet::new(port::COMMANDER, 0, &d).unwrap();
    assert_eq!(commander::decode(&nan), Message::Other);
    d[0..4].copy_from_slice(&f32::INFINITY.to_le_bytes());
    let inf = Packet::new(port::COMMANDER, 0, &d).unwrap();
    assert_eq!(commander::decode(&inf), Message::Other);
    let other_channel = Packet::new(port::COMMANDER, 1, &[0; 14]).unwrap();
    assert_eq!(commander::decode(&other_channel), Message::Other);
}

#[test]
fn generic_stop_is_recognised() {
    let stop = Packet::new(port::COMMANDER_GENERIC, 0, &[0]).unwrap();
    assert_eq!(commander::decode(&stop), Message::Stop);
    let hover = Packet::new(port::COMMANDER_GENERIC, 0, &[10, 0, 0]).unwrap();
    assert_eq!(commander::decode(&hover), Message::Other);
    let empty = Packet::new(port::COMMANDER_GENERIC, 0, &[]).unwrap();
    assert_eq!(commander::decode(&empty), Message::Other);
}

fn sp(thrust: u16) -> Message {
    Message::Setpoint(Setpoint {
        roll_deg: 0.0,
        pitch_deg: 0.0,
        yaw_rate_dps: 0.0,
        thrust,
    })
}

#[test]
fn thrust_stays_zero_until_a_zero_thrust_setpoint_is_seen() {
    let mut lock = ThrustLock::new();
    assert_eq!(lock.apply(&sp(30_000)), Some(0));
    assert!(lock.locked());
    assert_eq!(lock.apply(&sp(0)), Some(0));
    assert_eq!(lock.apply(&sp(30_000)), Some(30_000));
    assert_eq!(lock.apply(&Message::Null), None);
    assert_eq!(lock.apply(&Message::Stop), None);
    assert_eq!(lock.apply(&sp(30_000)), Some(0), "stop locks again");
}

fn battery_frame(flags: u8, v: f32, ma: f32, temp: Option<f32>) -> Frame {
    let mut d = vec![flags];
    d.extend(v.to_le_bytes());
    d.extend(ma.to_le_bytes());
    if let Some(t) = temp {
        d.extend(t.to_le_bytes());
    }
    Frame::new(kind::PM_BATTERY_STATE, &d).unwrap()
}

#[test]
fn battery_state_decodes_flags_voltage_and_current() {
    let b = pm::battery(&battery_frame(0b011, 3.92, 500.0, None)).unwrap();
    assert!(b.charging && b.usb_powered && !b.can_charge);
    assert!((b.voltage_v - 3.92).abs() < 1e-6);
    assert!((b.charge_current_ma - 500.0).abs() < 1e-6);
    assert_eq!(b.temp_c, None);
    let t = pm::battery(&battery_frame(0b100, 4.1, 0.0, Some(31.5))).unwrap();
    assert!(t.can_charge && !t.charging);
    assert_eq!(t.temp_c, Some(31.5));
}

#[test]
fn short_or_nonsense_battery_frames_are_ignored() {
    let short = Frame::new(kind::PM_BATTERY_STATE, &[1, 2, 3]).unwrap();
    assert_eq!(pm::battery(&short), None);
    assert_eq!(pm::battery(&battery_frame(0, f32::NAN, 0.0, None)), None);
    let wrong_kind = Frame::new(kind::RADIO_RAW, &[0; 9]).unwrap();
    assert_eq!(pm::battery(&wrong_kind), None);
}

#[test]
fn rssi_byte_is_a_negative_dbm() {
    let f = Frame::new(kind::RADIO_RSSI, &[62]).unwrap();
    assert_eq!(pm::rssi_dbm(&f), Some(-62));
    assert_eq!(
        pm::rssi_dbm(&Frame::new(kind::RADIO_RSSI, &[]).unwrap()),
        None
    );
    assert_eq!(pm::rssi_dbm(&pm::radio_ready()), None);
}
