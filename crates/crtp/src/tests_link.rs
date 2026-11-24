// SPDX-License-Identifier: BSD-3-Clause
//! Host tests of the syslink session (flow control, reports, one downlink
//! packet per uplink packet, link alive) and of the MAVLink tunnel
//! (pieces, reassembly through the MAVLink parser, loss, a start in the
//! middle of a frame, frames that do not fit).

use oxi_mavlink::{Endpoint, Heartbeat, MAX_FRAME_LEN, StatusText, Text50, encode};

use crate::crtp::{MAX_DATA, Packet, port};
use crate::link::{
    AUTOUPDATE_RETRY_MS, BATTERY_PERIOD_MS, LINK_TIMEOUT_MS, MAX_CREDITS, Received, Session,
};
use crate::pm;
use crate::syslink::{Frame, kind};
use crate::tunnel::{self, CHANNEL, PIECE, TxQueue};

const FROM: Endpoint = Endpoint {
    sysid: 1,
    compid: 1,
};

fn radio(p: &Packet) -> Frame {
    p.to_frame()
}

fn battery_frame(v: f32) -> Frame {
    let mut d = [0u8; 9];
    d[0] = 0x02;
    d[1..5].copy_from_slice(&v.to_le_bytes());
    d[5..9].copy_from_slice(&100.0f32.to_le_bytes());
    Frame::new(kind::PM_BATTERY_STATE, &d).unwrap()
}

/// Polls until nothing is due; the kinds sent, and the tunnel packets.
fn drain(s: &mut Session, now: u32, q: &mut TxQueue<256>) -> Vec<Frame> {
    let mut out = Vec::new();
    while let Some(f) = s.poll(now, false, || q.next_packet()) {
        out.push(f);
        assert!(out.len() < 32, "poll must run dry");
    }
    out
}

fn kinds(fs: &[Frame]) -> Vec<u8> {
    fs.iter().map(|f| f.kind).collect()
}

#[test]
fn a_new_session_asks_for_reports_and_says_it_is_ready() {
    let mut s = Session::new();
    let mut q = TxQueue::<256>::new();
    let sent = drain(&mut s, 0, &mut q);
    assert_eq!(
        kinds(&sent),
        [kind::PM_BATTERY_AUTOUPDATE, kind::RADIO_READY]
    );
    // No radio packet arrived: nothing may go down the radio.
    assert!(drain(&mut s, 10, &mut q).is_empty());
}

#[test]
fn autoupdate_is_repeated_until_the_first_battery_report() {
    let mut s = Session::new();
    let mut q = TxQueue::<256>::new();
    let _ = drain(&mut s, 0, &mut q);
    assert!(drain(&mut s, AUTOUPDATE_RETRY_MS - 1, &mut q).is_empty());
    assert_eq!(
        kinds(&drain(&mut s, AUTOUPDATE_RETRY_MS, &mut q)),
        [kind::PM_BATTERY_AUTOUPDATE]
    );
    let _ = s.receive(&battery_frame(4.0), 1500);
    assert!(drain(&mut s, 10 * AUTOUPDATE_RETRY_MS, &mut q).is_empty());
}

#[test]
fn nothing_is_sent_while_flow_control_says_stop() {
    let mut s = Session::new();
    let mut q = TxQueue::<256>::new();
    assert!(s.poll(0, true, || q.next_packet()).is_none());
    let _ = s.receive(&radio(&Packet::null()), 1);
    assert!(s.poll(2, true, || q.next_packet()).is_none());
    assert!(s.counters().flow_stops >= 2);
    // What was due is still due once the line says go.
    assert_eq!(
        kinds(&drain(&mut s, 3, &mut q)),
        [
            kind::PM_BATTERY_AUTOUPDATE,
            kind::RADIO_READY,
            kind::RADIO_RAW
        ]
    );
}

#[test]
fn each_received_radio_packet_allows_exactly_one_answer() {
    let mut s = Session::new();
    let mut q = TxQueue::<256>::new();
    let _ = drain(&mut s, 0, &mut q);
    let _ = s.receive(&radio(&Packet::null()), 1);
    let sent = drain(&mut s, 1, &mut q);
    assert_eq!(kinds(&sent), [kind::RADIO_RAW]);
    // Nothing queued: the answer is the null packet.
    assert!(Packet::parse(sent[0].data()).unwrap().is_null());
    assert!(drain(&mut s, 2, &mut q).is_empty());
    // Two packets in, a frame waiting: two pieces out, then silence.
    assert!(q.push_frame(&[7; 2 * PIECE + 3]));
    let _ = s.receive(&radio(&Packet::null()), 3);
    let _ = s.receive(&radio(&Packet::null()), 4);
    let sent = drain(&mut s, 5, &mut q);
    assert_eq!(sent.len(), 2);
    for f in &sent {
        let p = Packet::parse(f.data()).unwrap();
        assert_eq!(
            (p.port(), p.channel(), p.data().len()),
            (port::MAVLINK, CHANNEL, PIECE)
        );
    }
    assert_eq!(q.len(), 3);
    assert_eq!(s.counters().radio_tx, 3);
}

#[test]
fn credits_are_capped_and_broadcasts_open_no_slot() {
    let mut s = Session::new();
    let mut q = TxQueue::<256>::new();
    let _ = drain(&mut s, 0, &mut q);
    for t in 0..10 {
        let _ = s.receive(&radio(&Packet::null()), t);
    }
    assert_eq!(drain(&mut s, 10, &mut q).len(), usize::from(MAX_CREDITS));
    let b = Frame::new(kind::RADIO_RAW_BROADCAST, &[0x30, 0]).unwrap();
    assert!(matches!(s.receive(&b, 11), Received::Radio(_)));
    assert!(drain(&mut s, 12, &mut q).is_empty());
}

#[test]
fn a_shutdown_request_is_acknowledged_first() {
    let mut s = Session::new();
    let mut q = TxQueue::<256>::new();
    let _ = s.receive(&pm::request(kind::PM_SHUTDOWN_REQUEST), 0);
    let sent = drain(&mut s, 0, &mut q);
    assert_eq!(sent.first().map(|f| f.kind), Some(kind::PM_SHUTDOWN_ACK));
}

#[test]
fn the_link_is_alive_only_while_radio_packets_arrive() {
    let mut s = Session::new();
    assert!(!s.link_alive(0));
    let _ = s.receive(&radio(&Packet::null()), 100);
    assert!(s.link_alive(100 + LINK_TIMEOUT_MS));
    assert!(!s.link_alive(101 + LINK_TIMEOUT_MS));
    // Battery reports keep coming without a radio: not a link.
    let _ = s.receive(&battery_frame(4.0), 2000);
    assert!(!s.link_alive(2000));
    // Wrapping time.
    let mut w = Session::new();
    let _ = w.receive(&radio(&Packet::null()), u32::MAX - 5);
    assert!(w.link_alive(10));
}

#[test]
fn battery_reports_are_passed_on_at_most_every_period() {
    let mut s = Session::new();
    let mut passed = 0;
    for i in 0..100u32 {
        // 10 ms apart, as the co-processor sends them.
        if let Received::Battery(b) = s.receive(&battery_frame(3.9), i * 10) {
            assert!((b.voltage_v - 3.9).abs() < 1e-6);
            assert!(b.usb_powered);
            passed += 1;
        }
    }
    assert_eq!(passed, 1000 / BATTERY_PERIOD_MS);
    assert_eq!(s.counters().battery, 100);
    assert!(s.battery().is_some());
}

#[test]
fn corrupt_reports_are_ignored() {
    let mut s = Session::new();
    let nan = battery_frame(f32::NAN);
    assert_eq!(s.receive(&nan, 0), Received::Nothing);
    assert!(s.battery().is_none());
    let empty_radio = Frame::new(kind::RADIO_RAW, &[]).unwrap();
    assert_eq!(s.receive(&empty_radio, 0), Received::Nothing);
    assert!(!s.link_alive(0));
    let rssi = Frame::new(kind::RADIO_RSSI, &[]).unwrap();
    assert_eq!(s.receive(&rssi, 0), Received::Nothing);
    assert_eq!(s.rssi_dbm(0), None);
}

#[test]
fn rssi_is_kept_while_fresh() {
    let mut s = Session::new();
    let _ = s.receive(&Frame::new(kind::RADIO_RSSI, &[55]).unwrap(), 0);
    assert_eq!(s.rssi_dbm(500), Some(-55));
    assert_eq!(s.rssi_dbm(501), None);
}

// ---- tunnel ----

fn heartbeat_frame(seq: u8) -> Vec<u8> {
    let hb = Heartbeat {
        custom_mode: 0x0102_0304,
        mav_type: 2,
        autopilot: 3,
        base_mode: 0x81,
        system_status: 4,
        mavlink_version: 3,
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&hb, seq, FROM, &mut b);
    b[..n].to_vec()
}

fn text_frame(seq: u8) -> Vec<u8> {
    let st = StatusText {
        severity: 6,
        text: Text50::from_text("a status text long enough for three pieces"),
    };
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(&st, seq, FROM, &mut b);
    b[..n].to_vec()
}

/// All pieces the queue gives.
fn pieces<const N: usize>(q: &mut TxQueue<N>) -> Vec<Packet> {
    std::iter::from_fn(|| q.next_packet()).collect()
}

/// The receiving side: tunnel bytes of each packet into a MAVLink parser.
fn reassemble(ps: &[Packet]) -> Vec<u8> {
    let mut parser = oxi_mavlink::Parser::new();
    ps.iter()
        .filter_map(tunnel::payload)
        .flatten()
        .filter_map(|&b| parser.push(b))
        .map(|f| f.seq)
        .collect()
}

#[test]
fn frames_are_cut_into_pieces_of_at_most_18_bytes_in_order() {
    let mut q = TxQueue::<512>::new();
    let frames = [heartbeat_frame(1), text_frame(2), heartbeat_frame(3)];
    let total: usize = frames.iter().map(Vec::len).sum();
    for f in &frames {
        assert!(q.push_frame(f));
    }
    let ps = pieces(&mut q);
    assert_eq!(ps.len(), total.div_ceil(PIECE));
    assert!(ps.iter().all(|p| p.data().len() <= PIECE));
    assert!(
        ps.iter()
            .all(|p| (p.port(), p.channel()) == (port::MAVLINK, CHANNEL))
    );
    let stream: Vec<u8> = ps.iter().flat_map(|p| p.data().to_vec()).collect();
    assert_eq!(stream, frames.concat());
    assert_eq!(reassemble(&ps), [1, 2, 3]);
    assert!(q.is_empty());
}

#[test]
fn a_lost_piece_costs_only_the_frames_it_touched() {
    let mut q = TxQueue::<512>::new();
    for s in 1..=6 {
        assert!(q.push_frame(&if s % 2 == 0 {
            text_frame(s)
        } else {
            heartbeat_frame(s)
        }));
    }
    let mut ps = pieces(&mut q);
    // The second piece lies inside frame 1 and 2 (21 + 63 bytes ...).
    ps.remove(1);
    let got = reassemble(&ps);
    assert!(!got.contains(&2), "frame 2 lost a piece: {got:?}");
    assert!(got.ends_with(&[3, 4, 5, 6]), "the stream recovers: {got:?}");
}

#[test]
fn a_receiver_that_starts_in_the_middle_of_a_frame_finds_the_next_one() {
    let mut q = TxQueue::<512>::new();
    for s in 1..=4 {
        assert!(q.push_frame(&text_frame(s)));
    }
    let ps = pieces(&mut q);
    // Joining at the second piece: frame 1 is gone, the rest arrives.
    assert_eq!(reassemble(&ps[1..]), [2, 3, 4]);
}

#[test]
fn a_frame_that_does_not_fit_is_refused_whole() {
    let mut q = TxQueue::<64>::new();
    let t = text_frame(1);
    assert!(t.len() <= 64);
    assert!(q.push_frame(&t));
    let before = q.len();
    assert!(
        !q.push_frame(&heartbeat_frame(2)),
        "no room for a second frame"
    );
    assert_eq!(q.len(), before, "nothing of the refused frame is queued");
    assert_eq!(q.dropped(), 1);
    assert!(!q.push_frame(&[0; 65]), "larger than the queue");
    // After the first frame left, the second fits.
    let ps = pieces(&mut q);
    assert!(q.push_frame(&heartbeat_frame(2)));
    let mut all = ps;
    all.extend(pieces(&mut q));
    assert_eq!(reassemble(&all), [1, 2]);
}

#[test]
fn the_ring_wraps_without_losing_bytes() {
    let mut q = TxQueue::<50>::new();
    let mut ps = Vec::new();
    for s in 0..20u8 {
        assert!(q.push_frame(&heartbeat_frame(s)));
        ps.extend(pieces(&mut q));
    }
    assert_eq!(reassemble(&ps), (0..20).collect::<Vec<_>>());
}

#[test]
fn received_pieces_of_any_crtp_length_are_taken_other_ports_are_not() {
    let long = tunnel::packet(&[1; MAX_DATA]).unwrap();
    assert_eq!(tunnel::payload(&long).map(<[u8]>::len), Some(MAX_DATA));
    assert!(tunnel::packet(&[1; MAX_DATA + 1]).is_none());
    let other_channel = Packet::new(port::MAVLINK, 1, &[1]).unwrap();
    assert!(tunnel::payload(&other_channel).is_none());
    let commander = Packet::new(port::COMMANDER, CHANNEL, &[1]).unwrap();
    assert!(tunnel::payload(&commander).is_none());
    assert!(tunnel::payload(&Packet::null()).is_none());
}

#[test]
fn an_empty_or_zero_sized_queue_never_panics() {
    let mut q = TxQueue::<0>::new();
    assert!(q.push_frame(&[]));
    assert!(!q.push_frame(&[1]));
    assert!(q.next_packet().is_none());
    let mut r = TxQueue::<8>::new();
    assert!(r.push_frame(&[1, 2, 3]));
    r.clear();
    assert!(r.next_packet().is_none());
}
