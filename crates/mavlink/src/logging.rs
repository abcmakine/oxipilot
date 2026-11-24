// SPDX-License-Identifier: BSD-3-Clause
//! A log streamed live in LOGGING_DATA (#266), both sides.
//!
//! The log is a sequence of whole **records** (Oxipilot: `.oxl` frames).
//! The vehicle side ([`Packer`]) fills each message with as many queued
//! bytes as fit; a record may span messages. `first_message_offset` says
//! where the first record starts in a message ([`NO_START`]: none starts
//! there), so a receiver that lost a message, or started listening late,
//! drops the cut record and continues at the next record boundary
//! ([`Unpacker`]). `sequence` counts messages (wrapping); a gap is a lost
//! message.
//!
//! What the stream carries is decided by the vehicle: records are queued
//! whole or not at all, so back-pressure on the vehicle drops whole
//! records (and says so in the log itself), never part of one.
//!
//! No allocation, `no_std`: the same code runs on the board and in the
//! host tools.

use crate::{Data249, LoggingData};

/// Data bytes a LOGGING_DATA carries at most.
pub const DATA_LEN: usize = 249;
/// `first_message_offset` when no record starts in the message.
pub const NO_START: u8 = u8::MAX;

/// Where the vehicle side reads queued records from.
pub trait FrameSource {
    /// Length of the next whole record, when one is queued. Called only
    /// at a record boundary.
    fn next_len(&mut self) -> Option<usize>;
    /// Moves the next `out.len()` bytes of the record being sent into
    /// `out`. They are always there: a record is queued whole.
    fn take(&mut self, out: &mut [u8]);
}

/// The vehicle side: records into LOGGING_DATA messages.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Packer {
    /// Bytes of the record being sent not packed yet (0: at a boundary).
    left: usize,
    seq: u16,
}

impl Packer {
    /// A packer at sequence 0.
    #[must_use]
    pub const fn new() -> Self {
        Self { left: 0, seq: 0 }
    }

    /// Whether a record is half sent.
    #[must_use]
    pub const fn mid_record(&self) -> bool {
        self.left != 0
    }

    /// Forgets the record being sent (the caller discards the rest of it
    /// from its source, e.g. the whole queue): the next message starts at
    /// a record. When a record was cut, one sequence number is skipped,
    /// so a receiver sees a gap and drops the cut record instead of
    /// joining it to the next one.
    pub fn restart(&mut self) {
        if self.left != 0 {
            self.seq = self.seq.wrapping_add(1);
        }
        self.left = 0;
    }

    /// The next message, holding as many queued bytes as fit; `None` when
    /// nothing is queued. `target`: (system, component), 0 for broadcast.
    pub fn next(&mut self, src: &mut impl FrameSource, target: (u8, u8)) -> Option<LoggingData> {
        let mut data = [0u8; DATA_LEN];
        let mut n = 0;
        let mut first = NO_START;
        while n < DATA_LEN {
            if self.left == 0 {
                match src.next_len() {
                    Some(l) if l > 0 => {
                        if first == NO_START {
                            first = u8::try_from(n).unwrap_or(NO_START);
                        }
                        self.left = l;
                    }
                    _ => break,
                }
            }
            let k = self.left.min(DATA_LEN - n);
            src.take(&mut data[n..n + k]);
            n += k;
            self.left -= k;
        }
        if n == 0 {
            return None;
        }
        let m = LoggingData {
            sequence: self.seq,
            target_system: target.0,
            target_component: target.1,
            length: u8::try_from(n).unwrap_or(u8::MAX),
            first_message_offset: first,
            data: Data249(data),
        };
        self.seq = self.seq.wrapping_add(1);
        Some(m)
    }
}

/// What one received message adds to the log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Piece<'a> {
    /// The bytes before these were cut (a lost message or the first
    /// message heard): a half-received record held so far is incomplete
    /// and must be dropped. `bytes` then starts at a record.
    pub resync: bool,
    /// Bytes to append.
    pub bytes: &'a [u8],
}

/// The ground side: LOGGING_DATA messages back into the record stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Unpacker {
    expect: Option<u16>,
    synced: bool,
    /// Messages taken.
    pub messages: u32,
    /// Sequence gaps seen.
    pub gaps: u32,
    /// Messages lost in those gaps (a sequence number skipped by the
    /// vehicle at a restart counts as one).
    pub lost: u32,
}

impl Unpacker {
    /// Nothing heard yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            expect: None,
            synced: false,
            messages: 0,
            gaps: 0,
            lost: 0,
        }
    }

    /// Takes the next received message.
    pub fn feed<'a>(&mut self, m: &'a LoggingData) -> Piece<'a> {
        self.messages = self.messages.saturating_add(1);
        let mut cut = false;
        if let Some(e) = self.expect
            && m.sequence != e
        {
            self.gaps = self.gaps.saturating_add(1);
            self.lost = self
                .lost
                .saturating_add(u32::from(m.sequence.wrapping_sub(e)));
            self.synced = false;
            cut = true;
        }
        self.expect = Some(m.sequence.wrapping_add(1));
        let len = usize::from(m.length).min(DATA_LEN);
        if self.synced {
            return Piece {
                resync: false,
                bytes: &m.data.0[..len],
            };
        }
        let first = usize::from(m.first_message_offset);
        if m.first_message_offset == NO_START || first >= len {
            return Piece {
                resync: cut,
                bytes: &[],
            };
        }
        self.synced = true;
        Piece {
            resync: true,
            bytes: &m.data.0[first..len],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Records queued whole, as the board's ring does.
    struct Queue<'a> {
        recs: &'a [&'a [u8]],
        i: usize,
        pos: usize,
    }

    impl FrameSource for Queue<'_> {
        fn next_len(&mut self) -> Option<usize> {
            let r = self.recs.get(self.i)?;
            self.pos = 0;
            Some(r.len())
        }
        fn take(&mut self, out: &mut [u8]) {
            let r = self.recs[self.i];
            out.copy_from_slice(&r[self.pos..self.pos + out.len()]);
            self.pos += out.len();
            if self.pos == r.len() {
                self.i += 1;
            }
        }
    }

    fn rec(n: usize, tag: u8) -> [u8; 600] {
        let mut r = [0u8; 600];
        for (i, b) in r[..n].iter_mut().enumerate() {
            *b = tag ^ u8::try_from(i % 251).unwrap_or(0);
        }
        r
    }

    #[test]
    fn records_span_messages_and_the_offsets_mark_their_starts() {
        let (a, b, c) = (rec(10, 1), rec(300, 2), rec(5, 3));
        let recs: [&[u8]; 3] = [&a[..10], &b[..300], &c[..5]];
        let mut q = Queue {
            recs: &recs,
            i: 0,
            pos: 0,
        };
        let mut p = Packer::new();
        let m0 = p.next(&mut q, (0, 0)).unwrap();
        assert_eq!(
            (m0.sequence, m0.length, m0.first_message_offset),
            (0, 249, 0)
        );
        let m1 = p.next(&mut q, (0, 0)).unwrap();
        // 10 + 300 = 310 bytes: 61 of the second record, then the third.
        assert_eq!(
            (m1.sequence, m1.length, m1.first_message_offset),
            (1, 66, 61)
        );
        assert!(p.next(&mut q, (0, 0)).is_none());
        let mut u = Unpacker::new();
        let mut all = [0u8; 400];
        let mut n = 0;
        for m in [&m0, &m1] {
            let piece = u.feed(m);
            all[n..n + piece.bytes.len()].copy_from_slice(piece.bytes);
            n += piece.bytes.len();
        }
        assert_eq!(n, 315);
        assert_eq!(&all[..10], &a[..10]);
        assert_eq!(&all[10..310], &b[..300]);
        assert_eq!(&all[310..315], &c[..5]);
        assert_eq!((u.gaps, u.lost), (0, 0));
    }

    #[test]
    fn a_lost_message_resyncs_at_the_next_record() {
        let (a, b) = (rec(400, 1), rec(20, 2));
        let recs: [&[u8]; 2] = [&a[..400], &b[..20]];
        let mut q = Queue {
            recs: &recs,
            i: 0,
            pos: 0,
        };
        let mut p = Packer::new();
        let m0 = p.next(&mut q, (0, 0)).unwrap();
        let m1 = p.next(&mut q, (0, 0)).unwrap();
        let mut u = Unpacker::new();
        let first = u.feed(&m0);
        assert!(first.resync);
        assert_eq!(first.bytes.len(), 249);
        // m1 never arrives; a later message of the same stream does.
        let mut m2 = m1;
        m2.sequence = 2;
        let piece = u.feed(&m2);
        assert!(piece.resync);
        assert_eq!(piece.bytes, &b[..20]);
        assert_eq!((u.gaps, u.lost), (1, 1));
    }

    #[test]
    fn a_late_listener_waits_for_a_record_start() {
        let a = rec(600, 7);
        let recs: [&[u8]; 1] = [&a[..600]];
        let mut q = Queue {
            recs: &recs,
            i: 0,
            pos: 0,
        };
        let mut p = Packer::new();
        let _missed = p.next(&mut q, (0, 0)).unwrap();
        let mid = p.next(&mut q, (0, 0)).unwrap();
        assert_eq!(mid.first_message_offset, NO_START);
        let mut u = Unpacker::new();
        assert!(u.feed(&mid).bytes.is_empty());
        // The first message heard is not a gap.
        assert_eq!(u.gaps, 0);
    }

    /// Records of `len` bytes, as many as a second of log at `bps` holds.
    struct Rate {
        len: usize,
        left: usize,
        pos: usize,
    }

    impl FrameSource for Rate {
        fn next_len(&mut self) -> Option<usize> {
            if self.left < self.len {
                return None;
            }
            self.pos = 0;
            Some(self.len)
        }
        fn take(&mut self, out: &mut [u8]) {
            out.fill(0x5A);
            self.pos += out.len();
            if self.pos == self.len {
                self.left -= self.len;
            }
        }
    }

    /// Wire bytes a second of log at `bps` costs as LOGGING_DATA, when the
    /// vehicle sends one message per `flush_ms` at least (a partly filled
    /// message waits at most that long).
    fn wire_per_second(bps: usize, record: usize, flush_ms: usize) -> usize {
        let mut p = Packer::new();
        let mut wire = 0;
        let per_flush = bps * flush_ms / 1000;
        let mut src = Rate {
            len: record,
            left: 0,
            pos: 0,
        };
        for _ in 0..1000 / flush_ms {
            src.left += per_flush;
            while let Some(m) = p.next(&mut src, (0, 0)) {
                let mut b = [0u8; crate::MAX_FRAME_LEN];
                wire += crate::encode(
                    &m,
                    0,
                    crate::Endpoint {
                        sysid: 1,
                        compid: 1,
                    },
                    &mut b,
                );
            }
        }
        wire
    }

    #[test]
    fn the_stream_and_the_telemetry_fit_usb_full_speed_with_room_to_spare() {
        // Log rates measured on the board and in SITL (ADR-0013): normal
        // mode ~13 KB/s at 1 kHz (half at 500 Hz), replay ~44.2 KB/s at
        // 1 kHz (half at 500 Hz); blocks of a few hundred bytes. USB
        // telemetry today: attitude 25 Hz, RC and servo 8 Hz, GPS, height
        // and ESC 5 Hz, heartbeat, SYS_STATUS and STATUSTEXT: under 3 KB/s,
        // 4 KB/s allowed. The bench measured 170 KB/s through USB CDC (log
        // download): the stream must leave at least half of it unused.
        const USB_BPS: usize = 170_000;
        const TELEMETRY_BPS: usize = 4_000;
        for (what, bps) in [
            ("normal 500 Hz", 6_500),
            ("normal 1 kHz", 13_000),
            ("replay 500 Hz", 22_100),
            ("replay 1 kHz", 44_200),
        ] {
            let wire = wire_per_second(bps, 390, 20);
            // LOGGING_DATA costs 18 bytes per 249: about 7 %, plus the
            // partly filled messages of the flush.
            assert!(wire * 100 < bps * 112, "{what}: {wire} B/s on the wire");
            assert!(wire + TELEMETRY_BPS < USB_BPS / 2, "{what}: {wire} B/s");
        }
    }

    #[test]
    fn a_restart_mid_record_skips_a_sequence_number() {
        let a = rec(300, 1);
        let recs: [&[u8]; 1] = [&a[..300]];
        let mut q = Queue {
            recs: &recs,
            i: 0,
            pos: 0,
        };
        let mut p = Packer::new();
        let _ = p.next(&mut q, (0, 0)).unwrap();
        assert!(p.mid_record());
        p.restart();
        assert!(!p.mid_record());
        let b = rec(5, 9);
        let recs: [&[u8]; 1] = [&b[..5]];
        let mut q = Queue {
            recs: &recs,
            i: 0,
            pos: 0,
        };
        assert_eq!(p.next(&mut q, (0, 0)).unwrap().sequence, 2);
        // At a boundary a restart costs no number.
        p.restart();
        assert!(p.next(&mut q, (0, 0)).is_none());
    }
}
