// SPDX-License-Identifier: BSD-3-Clause
//! The stream side against a simulated vehicle: the board's packer
//! (`oxi_mavlink::logging::Packer`) over queued `.oxl`-shaped frames, with
//! messages lost on the way.

use super::*;
use oxi_mavlink::logging::{FrameSource, Packer};
use oxi_mavlink::{Endpoint, Heartbeat, MAX_FRAME_LEN, encode};

/// An `.oxl`-shaped frame: sync, kind, length, payload, 4 CRC bytes
/// (not a real CRC: the assembler does not check it).
fn frame(kind: u8, len: usize, seed: u8) -> Vec<u8> {
    let mut f = vec![SYNC[0], SYNC[1], kind];
    f.extend_from_slice(&u16::try_from(len).unwrap().to_le_bytes());
    f.extend((0..len).map(|i| seed ^ u8::try_from(i % 241).unwrap()));
    f.extend_from_slice(&[seed, 1, 2, 3]);
    f
}

/// The board's ring: whole frames, taken piece by piece.
#[derive(Default)]
struct Ring {
    frames: std::collections::VecDeque<Vec<u8>>,
    pos: usize,
}

impl FrameSource for Ring {
    fn next_len(&mut self) -> Option<usize> {
        self.pos = 0;
        self.frames.front().map(Vec::len)
    }
    fn take(&mut self, out: &mut [u8]) {
        let f = self.frames.front().unwrap();
        out.copy_from_slice(&f[self.pos..self.pos + out.len()]);
        self.pos += out.len();
        if self.pos == f.len() {
            self.frames.pop_front();
        }
    }
}

fn pack(p: &mut Packer, ring: &mut Ring) -> Vec<LoggingData> {
    std::iter::from_fn(|| p.next(ring, (0, 0))).collect()
}

/// Header, then `n` frames of mixed kinds and sizes (blocks up to ~600 B).
fn flight(n: usize, seed: u8) -> Vec<Vec<u8>> {
    let mut v = vec![frame(KIND_HEADER, 1900, seed)];
    for i in 0..n {
        let kind = [3, 3, 2, 3, 4][i % 5];
        v.push(frame(kind, 20 + (i * 37) % 600, seed.wrapping_add(1)));
    }
    v
}

fn assemble(msgs: &[LoggingData]) -> (Vec<Vec<u8>>, Vec<bool>, StreamStats) {
    let mut a = Assembler::new();
    let mut out = Vec::new();
    let mut new = Vec::new();
    for m in msgs {
        a.feed(m, &mut |f, n| {
            out.push(f.to_vec());
            new.push(n);
        });
    }
    (out, new, a.stats())
}

#[test]
fn a_clean_stream_comes_back_frame_for_frame() {
    let frames = flight(200, 7);
    let mut ring = Ring {
        frames: frames.clone().into(),
        pos: 0,
    };
    let msgs = pack(&mut Packer::new(), &mut ring);
    let (out, new, st) = assemble(&msgs);
    assert_eq!(out, frames);
    assert!(new.iter().all(|n| !n));
    assert_eq!((st.gaps, st.lost, st.cut, st.misaligned), (0, 0, 0, 0));
    let bytes: usize = frames.iter().map(Vec::len).sum();
    assert_eq!(st.bytes, bytes as u64);
    // Full messages: the overhead stays near the 18 of 249 bytes.
    assert!(msgs.len() <= bytes.div_ceil(249) + 1, "{}", msgs.len());
}

#[test]
fn lost_messages_cost_only_the_frames_they_cut() {
    let frames = flight(300, 3);
    let mut ring = Ring {
        frames: frames.clone().into(),
        pos: 0,
    };
    let msgs: Vec<LoggingData> = pack(&mut Packer::new(), &mut ring)
        .into_iter()
        .enumerate()
        .filter(|(i, _)| i % 9 != 5 && !(100..104).contains(i))
        .map(|(_, m)| m)
        .collect();
    let (out, _, st) = assemble(&msgs);
    // Every frame written is a whole frame of the flight, in order.
    let mut k = 0;
    for f in &out {
        while frames[k] != *f {
            k += 1;
            assert!(k < frames.len(), "a frame that was not sent");
        }
    }
    assert!(out.len() < frames.len());
    assert!(st.gaps > 10 && st.cut > 0, "{st:?}");
    assert_eq!(st.misaligned, 0);
}

#[test]
fn a_late_capture_waits_for_the_header_the_vehicle_sends_again() {
    let first = flight(80, 1);
    let mut ring = Ring {
        frames: first.into(),
        pos: 0,
    };
    let mut p = Packer::new();
    let mut msgs = pack(&mut p, &mut ring);
    // The capture starts in the middle: the first 30 messages are missed.
    msgs.drain(..30);
    // The capture asks for a start (or reconnects): the vehicle clears
    // its queue, restarts and sends the header again.
    p.restart();
    let again = flight(40, 1);
    ring.frames = again.clone().into();
    msgs.extend(pack(&mut p, &mut ring));
    let (out, new, st) = assemble(&msgs);
    assert_eq!(out, again);
    assert!(new.iter().all(|n| !n));
    assert!(st.before_header > 0, "{st:?}");
}

#[test]
fn a_repeated_header_is_dropped_and_a_new_one_starts_a_new_log() {
    let mut frames = flight(20, 5);
    let same = frames[0].clone();
    frames.push(same);
    frames.push(frame(3, 50, 9));
    let reboot = frame(KIND_HEADER, 1900, 99);
    frames.push(reboot.clone());
    frames.push(frame(3, 60, 10));
    let mut ring = Ring {
        frames: frames.clone().into(),
        pos: 0,
    };
    let msgs = pack(&mut Packer::new(), &mut ring);
    let (out, new, st) = assemble(&msgs);
    assert_eq!(st.repeated_headers, 1);
    assert_eq!(out.len(), frames.len() - 1);
    let at = out.iter().position(|f| *f == reboot).unwrap();
    assert!(new[at]);
    assert_eq!(new.iter().filter(|n| **n).count(), 1);
}

#[test]
fn a_repeated_header_is_dropped_with_its_params_frames() {
    // Schema 33: the header frame, then its table in `PARAMS` frames.
    let params = [frame(KIND_PARAMS, 490, 7), frame(KIND_PARAMS, 120, 8)];
    let mut frames = vec![frame(KIND_HEADER, 120, 5)];
    frames.extend(params.iter().cloned());
    frames.push(frame(3, 300, 6));
    // A reconnect: the same header and table again, then the flight.
    let again = frames[..3].to_vec();
    frames.extend(again);
    frames.push(frame(3, 310, 9));
    let mut ring = Ring {
        frames: frames.clone().into(),
        pos: 0,
    };
    let msgs = pack(&mut Packer::new(), &mut ring);
    let (out, new, st) = assemble(&msgs);
    assert_eq!(st.repeated_headers, 1);
    assert_eq!(out.len(), frames.len() - 3);
    assert_eq!(out[..4], frames[..4]);
    assert_eq!(out[4], frames[7]);
    assert_eq!(new.iter().filter(|n| **n).count(), 0);
}

#[test]
fn the_vehicles_drop_notes_are_kept_and_counted() {
    let frames = flight(10, 2);
    let mut ring = Ring {
        frames: frames.into(),
        pos: 0,
    };
    let (out, _, st) = assemble(&pack(&mut Packer::new(), &mut ring));
    assert_eq!(st.notes, 2);
    assert_eq!(out.iter().filter(|f| f[2] == KIND_NOTE).count(), 2);
}

#[test]
fn a_tlog_gives_back_its_logging_data_among_other_messages() {
    let frames = flight(60, 4);
    let mut ring = Ring {
        frames: frames.clone().into(),
        pos: 0,
    };
    let msgs = pack(&mut Packer::new(), &mut ring);
    let vehicle = Endpoint {
        sysid: 1,
        compid: 1,
    };
    let mut tlog = Vec::new();
    let mut b = [0u8; MAX_FRAME_LEN];
    for (i, m) in msgs.iter().enumerate() {
        tlog.extend_from_slice(&(1_700_000_000_000_000u64 + i as u64).to_be_bytes());
        let n = encode(m, u8::try_from(i % 256).unwrap(), vehicle, &mut b);
        tlog.extend_from_slice(&b[..n]);
        if i % 3 == 0 {
            tlog.extend_from_slice(&0u64.to_be_bytes());
            let n = encode(&Heartbeat::default(), 0, vehicle, &mut b);
            tlog.extend_from_slice(&b[..n]);
        }
    }
    let (got, st) = tlog_logging_data(&tlog);
    assert_eq!(got, msgs);
    assert_eq!(st.logging_data as usize, msgs.len());
    assert_eq!(st.skipped, 0);
    assert!(st.records as usize > msgs.len());
    let (out, _, _) = assemble(&got);
    assert_eq!(out, frames);
}
