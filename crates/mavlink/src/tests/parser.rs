// SPDX-License-Identifier: BSD-3-Clause
//! The stream parser: garbage, unknown messages and the bench's writes.

use super::*;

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
