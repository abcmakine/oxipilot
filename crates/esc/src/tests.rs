// SPDX-License-Identifier: BSD-3-Clause
//! Behaviour tests: the client against the simulated bootloader.

use std::collections::VecDeque;
use std::vec::Vec;

use crate::client::{CONNECT_TRIES, Client, Step};
use crate::crc::crc16;
use crate::frame::{self, BYTE_US, Request, cmd};
use crate::ident::{self, DeviceClass, Family, Outcome};
use crate::sim::{Kind, Record, SimEsc};

/// One session over a simulated wire: client bytes reach the ESC one per
/// byte time, ESC bytes reach the client as the ESC sends them; the
/// caller polls every 500 us (as the firmware task does).
struct Run {
    outcome: Outcome,
    record: Record,
    /// Every byte the client put on the wire.
    sent: Vec<u8>,
    /// Every frame, in order.
    frames: Vec<frame::Frame>,
    /// Simulated time when the client said done, us.
    took_us: u64,
}

fn run_with(esc: &mut SimEsc, abort_at: Option<u64>) -> Run {
    let mut c = Client::new();
    let mut wire: VecDeque<u8> = VecDeque::new();
    let mut wire_free_at = 0u64;
    let mut sent = Vec::new();
    let mut frames = Vec::new();
    let mut t = 0u64;
    let step = 100u64;
    loop {
        assert!(t < 5_000_000, "session never ended");
        // Client to ESC: one byte per byte time.
        if t >= wire_free_at
            && let Some(b) = wire.pop_front()
        {
            wire_free_at = t + u64::from(BYTE_US);
            esc.receive(b, wire_free_at);
        }
        // ESC to client.
        while let Some(b) = esc.transmit(t) {
            c.receive(b, t);
        }
        if abort_at.is_some_and(|a| t >= a) {
            c.abort();
        }
        if t.is_multiple_of(500) {
            match c.poll(t) {
                Step::Send(f) => {
                    sent.extend_from_slice(f.as_bytes());
                    wire.extend(f.as_bytes());
                    frames.push(f);
                }
                Step::Wait => {}
                Step::Done(o) => {
                    // Let RUN finish on the wire before the ESC is looked at.
                    while let Some(b) = wire.pop_front() {
                        wire_free_at += u64::from(BYTE_US);
                        esc.receive(b, wire_free_at);
                    }
                    return Run {
                        outcome: o,
                        record: esc.record,
                        sent,
                        frames,
                        took_us: t,
                    };
                }
            }
        }
        t += step;
    }
}

fn run(kind: Kind) -> Run {
    run_with(&mut SimEsc::new(kind), None)
}

fn found(r: &Run) -> ident::Identity {
    match r.outcome {
        Outcome::Found(id) => id,
        o => panic!("not identified: {o:?}"),
    }
}

#[test]
fn the_connect_crc_covers_only_the_sync_text() {
    assert_eq!(crc16(b"BLHeli"), 0x7DF4);
    assert_eq!(&frame::CONNECT[15..], &[0xF4, 0x7D]);
    assert_eq!(&frame::CONNECT[..9], &[0, 0, 0, 0, 0, 0, 0, 0, 0x0D]);
}

#[test]
fn crc16_arc_matches_the_standard_check_value() {
    assert_eq!(crc16(b"123456789"), 0xBB3D);
    assert_eq!(crc16(&[]), 0);
}

#[test]
fn run_is_four_zero_bytes() {
    assert_eq!(Request::Run.frame().as_bytes(), &[0, 0, 0, 0]);
}

#[test]
fn requests_carry_their_crc_low_byte_first() {
    let f = Request::SetAddress(0x1A00).frame();
    let b = f.as_bytes();
    assert_eq!(&b[..4], &[0xFF, 0, 0x1A, 0x00]);
    assert_eq!(u16::from_le_bytes([b[4], b[5]]), crc16(&b[..4]));
    let k = Request::KeepAlive.frame();
    assert_eq!(k.command(), Some(cmd::KEEP_ALIVE));
    assert!(frame::keep_alive_ok(&[frame::ACK_COMMAND_ERROR]));
    assert!(!frame::keep_alive_ok(&[]));
}

#[test]
fn a_read_of_zero_is_sent_as_one_never_as_256() {
    let f = Request::Read {
        len: 0,
        atmel: false,
    }
    .frame();
    assert_eq!(f.as_bytes()[1], 1);
}

#[test]
fn a_read_reply_with_a_wrong_crc_is_refused() {
    let data = [1u8, 2, 3];
    let c = crc16(&data).to_le_bytes();
    let good = [1, 2, 3, c[0], c[1], frame::ACK_OK];
    assert_eq!(frame::parse_read(&good, 3), Ok(&data[..]));
    let mut bad = good;
    bad[3] ^= 1;
    assert_eq!(frame::parse_read(&bad, 3), Err(frame::ReplyError::Crc));
    let mut nack = good;
    nack[5] = frame::ACK_CRC_ERROR;
    assert_eq!(
        frame::parse_read(&nack, 3),
        Err(frame::ReplyError::Nack(frame::ACK_CRC_ERROR))
    );
    assert_eq!(
        frame::parse_read(&good[..4], 3),
        Err(frame::ReplyError::Short)
    );
}

#[test]
fn a_connect_reply_needs_471_and_an_ack() {
    let ok = [b'4', b'7', b'1', 0x64, 0xE8, 0xB2, 6, 4, frame::ACK_OK];
    let i = frame::parse_connect(&ok).unwrap();
    assert_eq!(i.signature, 0xE8B2);
    assert_eq!(i.boot_version, 6);
    let mut not = ok;
    not[0] = b'5';
    assert_eq!(
        frame::parse_connect(&not),
        Err(frame::ReplyError::NotBootloader)
    );
    let mut nack = ok;
    nack[8] = frame::ACK_COMMAND_ERROR;
    assert!(frame::parse_connect(&nack).is_err());
    assert_eq!(
        frame::parse_connect(&ok[..8]),
        Err(frame::ReplyError::Short)
    );
}

#[test]
fn signatures_map_to_device_classes() {
    assert_eq!(DeviceClass::of(0xE8B2), DeviceClass::SiLabs);
    assert_eq!(DeviceClass::of(0xF390), DeviceClass::SiLabs);
    assert_eq!(DeviceClass::of(0x9307), DeviceClass::Atmel);
    assert_eq!(DeviceClass::of(0x1F06), DeviceClass::Arm);
    assert_eq!(DeviceClass::of(0x3506), DeviceClass::Arm);
    assert_eq!(DeviceClass::of(0x9006), DeviceClass::Unknown);
    assert_eq!(DeviceClass::of(0x0000), DeviceClass::Unknown);
    assert_eq!(ident::settings_block(0xE8B5).unwrap().address, 0x3000);
    assert_eq!(ident::settings_block(0xE8B2).unwrap().address, 0x1A00);
    assert_eq!(ident::settings_block(0x1F06).unwrap().address, 0x7C00);
    assert_eq!(ident::settings_block(0x3506).unwrap().address, 0xF800);
    assert!(ident::settings_block(0x9307).is_none());
    assert!(ident::settings_block(0x2B06).is_none());
}

#[test]
fn a_bluejay_esc_is_identified_and_left_running() {
    let r = run(Kind::Bluejay);
    let id = found(&r);
    assert_eq!(id.family, Family::Bluejay);
    assert_eq!((id.main, id.sub, id.layout_rev), (0, 21, 208));
    assert_eq!(ident::tag_text(&id.layout), "A_H_30");
    assert_eq!(ident::tag_text(&id.mcu), "BLHELI$EFM8B21");
    assert_eq!(r.record.runs, 1);
    assert_eq!(
        ident::line(1, &r.outcome).as_str(),
        "ESC1 Bluejay 0.21 L208 EFM8BB21 A_H_30"
    );
    // Connect, address, read, RUN: well under 100 ms.
    assert!(r.took_us < 100_000, "{}", r.took_us);
}

#[test]
fn a_blheli_s_esc_is_identified_by_its_blank_name() {
    let r = run(Kind::BlheliS);
    let id = found(&r);
    assert_eq!(id.family, Family::BlheliS);
    assert_eq!(
        ident::line(2, &r.outcome).as_str(),
        "ESC2 BLHeli_S 16.7 L33 EFM8BB21 A_H_30"
    );
    assert_eq!(r.record.runs, 1);
}

#[test]
fn an_am32_esc_is_identified_from_its_eeprom() {
    let r = run(Kind::Am32);
    let id = found(&r);
    assert_eq!(id.family, Family::Am32);
    assert_eq!((id.main, id.sub, id.layout_rev), (2, 18, 3));
    assert_eq!(
        ident::line(3, &r.outcome).as_str(),
        "ESC3 AM32 2.18 L3 F051 FLYCOLOR"
    );
    assert_eq!(r.record.max_read, usize::from(ident::AM32_READ));
}

#[test]
fn a_silent_esc_is_reported_as_no_answer_and_the_session_still_ends_with_run() {
    let r = run(Kind::Silent);
    assert_eq!(r.outcome, Outcome::NoAnswer);
    assert_eq!(ident::line(4, &r.outcome).as_str(), "ESC4 no answer");
    let last = r.frames.last().unwrap();
    assert_eq!(last.as_bytes(), Request::Run.frame().as_bytes());
    let connects = r.frames.iter().filter(|f| f.command().is_none()).count();
    assert_eq!(connects, usize::from(CONNECT_TRIES));
    // Bounded: three tries well under half a second.
    assert!(r.took_us < 300_000, "{}", r.took_us);
}

#[test]
fn an_esc_with_a_bad_crc_is_a_bad_answer_and_is_retried_a_bounded_number_of_times() {
    let r = run(Kind::BadCrc);
    assert_eq!(r.outcome, Outcome::BadAnswer(Some(0xE8B2)));
    let reads = r
        .frames
        .iter()
        .filter(|f| f.command() == Some(cmd::READ_SILABS))
        .count();
    assert_eq!(reads, usize::from(crate::client::READ_TRIES));
    assert_eq!(r.record.runs, 1);
    assert!(
        ident::line(1, &r.outcome)
            .as_str()
            .starts_with("ESC1 bad answer")
    );
}

#[test]
fn a_slow_esc_is_still_identified() {
    let r = run(Kind::Slow);
    assert_eq!(found(&r).family, Family::Bluejay);
}

#[test]
fn a_read_is_never_larger_than_the_settings_block() {
    for k in [
        Kind::Bluejay,
        Kind::BlheliS,
        Kind::Am32,
        Kind::BadCrc,
        Kind::Slow,
    ] {
        let r = run(k);
        assert!(!r.record.read_outside_block, "{k:?}");
        assert!(r.record.max_read <= ident::MAX_READ, "{k:?}");
    }
}

#[test]
fn the_client_never_sends_an_erase_or_write_command() {
    for k in [
        Kind::Bluejay,
        Kind::BlheliS,
        Kind::Am32,
        Kind::Silent,
        Kind::BadCrc,
        Kind::Slow,
    ] {
        for abort in [None, Some(3_000), Some(20_000)] {
            let r = run_with(&mut SimEsc::new(k), abort);
            assert!(!r.record.write_or_erase, "{k:?}");
            // Every frame after connect starts with an allowed command.
            for f in &r.frames {
                if let Some(c) = f.command() {
                    assert!(cmd::ALL.contains(&c), "{k:?}: {c:#04X}");
                }
            }
            // And no erase/program byte sits in a command position: the
            // only bytes on the wire are the frames above.
            let total: usize = r.frames.iter().map(|f| f.as_bytes().len()).sum();
            assert_eq!(total, r.sent.len());
            for c in [0x01u8, 0x02, 0x05, 0xFE] {
                assert!(
                    r.frames.iter().all(|f| f.command() != Some(c)),
                    "{k:?} sent {c:#04X}"
                );
            }
        }
    }
}

#[test]
fn an_aborted_session_still_sends_run() {
    let mut esc = SimEsc::new(Kind::Bluejay);
    // Abort after connect went out but before the read finished.
    let r = run_with(&mut esc, Some(12_000));
    assert_eq!(r.record.runs, 1);
    assert!(!esc.connected());
    assert!(matches!(r.outcome, Outcome::Aborted | Outcome::Found(_)));
}

#[test]
fn an_abort_before_anything_was_sent_sends_nothing() {
    let mut c = Client::new();
    c.abort();
    assert_eq!(c.poll(0), Step::Done(Outcome::Aborted));
    assert_eq!(c.poll(1_000), Step::Done(Outcome::Aborted));
}

#[test]
fn noise_without_a_valid_reply_is_a_bad_answer() {
    let mut c = Client::new();
    let mut t = 0;
    let mut runs = 0;
    loop {
        match c.poll(t) {
            Step::Send(f) => {
                if f.command() == Some(cmd::RUN) {
                    runs += 1;
                }
            }
            Step::Wait => {}
            Step::Done(o) => {
                assert_eq!(o, Outcome::BadAnswer(None));
                break;
            }
        }
        if t % 7_000 == 3_000 {
            c.receive(0x55, t);
        }
        t += 500;
        assert!(t < 2_000_000);
    }
    assert_eq!(runs, 1);
}

#[test]
fn every_line_fits_a_statustext() {
    let long = ident::Identity {
        signature: 0xF390,
        boot_version: 6,
        class: DeviceClass::SiLabs,
        family: Family::OtherSilabs,
        main: 255,
        sub: 255,
        layout_rev: 255,
        layout: *b"#XXXXXXXXXXXXXX#",
        mcu: *b"#XXXXXXXXXXXXXX#",
        name: *b"NNNNNNNNNNNNNNNN",
    };
    for o in [
        Outcome::NoAnswer,
        Outcome::Aborted,
        Outcome::BadAnswer(None),
        Outcome::BadAnswer(Some(0x1234)),
        Outcome::Found(long),
    ] {
        let l = ident::line(8, &o);
        assert!(l.as_str().len() <= ident::LINE);
        assert!(!l.as_str().is_empty());
    }
}

#[test]
fn an_erased_settings_block_is_reported_as_no_firmware() {
    let id = ident::decode(0xE8B2, 6, &[0xFF; 0x70]);
    assert_eq!(id.family, Family::NoFirmware);
    let arm = ident::decode(0x1F06, 6, &[0xFF; 0x11]);
    assert_eq!(arm.family, Family::UnknownArm);
}

#[test]
fn an_atmel_esc_is_named_but_not_read() {
    let mut c = Client::new();
    let mut t = 0;
    let mut reads = 0;
    let reply = [b'4', b'7', b'1', 0, 0x93, 0x07, 6, 4, frame::ACK_OK];
    loop {
        match c.poll(t) {
            Step::Send(f) => {
                if f.command().is_none() {
                    for &b in &reply {
                        c.receive(b, t);
                    }
                }
                if matches!(f.command(), Some(cmd::READ_ATMEL | cmd::READ_SILABS)) {
                    reads += 1;
                }
            }
            Step::Wait => {}
            Step::Done(o) => {
                let Outcome::Found(id) = o else {
                    panic!("{o:?}")
                };
                assert_eq!(id.family, Family::Atmel);
                break;
            }
        }
        t += 500;
    }
    assert_eq!(reads, 0);
}
