// SPDX-License-Identifier: BSD-3-Clause
//! The log stream (ADR-0028): `.oxl` frames out of LOGGING_DATA messages,
//! live from the serial port or from a ground station's `.tlog`.
//!
//! [`Assembler`] joins the messages' bytes into whole frames: it drops the
//! frame a lost message cut (the next message's `first_message_offset`
//! says where the next frame starts), skips everything before the first
//! header (a capture started late waits for the header the vehicle sends
//! at every start), skips a repeated identical header (with the `PARAMS`
//! frames of its parameter table that follow it, schema 33), and reports a
//! different header as the start of a new log (the vehicle rebooted).
//!
//! The frame layout is read only as far as framing needs it (sync bytes,
//! kind, length): the frames are written as they came, and `logdec` checks
//! their CRCs.

use oxi_mavlink::logging::Unpacker;
use oxi_mavlink::{Frame, LoggingData, Parser, STX_V2};

/// `.oxl` frame sync bytes.
pub const SYNC: [u8; 2] = [0xA5, 0x4C];
/// `.oxl` frame kind of the header.
pub const KIND_HEADER: u8 = 0;
/// `.oxl` frame kind of a logger note (frames dropped).
pub const KIND_NOTE: u8 = 4;
/// `.oxl` frame kind of a part of the header's parameter table (schema
/// 33): the header frame names the table's CRC, so an identical header
/// frame stands for an identical table.
pub const KIND_PARAMS: u8 = 5;
/// Sync, kind, length and CRC: the frame bytes besides the payload.
const FRAME_OVERHEAD: usize = 9;

/// What a stream brought.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StreamStats {
    /// LOGGING_DATA messages taken.
    pub messages: u32,
    /// Sequence gaps.
    pub gaps: u32,
    /// Messages lost in those gaps.
    pub lost: u32,
    /// Frames written (headers included).
    pub frames: u32,
    /// Bytes written.
    pub bytes: u64,
    /// Frames before the first header (a late start), not written.
    pub before_header: u32,
    /// Identical headers sent again (a reconnect), not written, nor the
    /// `PARAMS` frames that follow them.
    pub repeated_headers: u32,
    /// Frames a lost message cut, not written.
    pub cut: u32,
    /// The vehicle's own notes that it dropped frames (the host did not
    /// keep up, or its queue was full), written.
    pub notes: u32,
    /// Bytes that were not at a frame start (should stay 0).
    pub misaligned: u32,
}

/// LOGGING_DATA back into `.oxl` frames.
#[derive(Default)]
pub struct Assembler {
    unpacker: Unpacker,
    pending: Vec<u8>,
    header: Option<Vec<u8>>,
    /// The `PARAMS` frames of a repeated header are being skipped.
    repeating: bool,
    stats: StreamStats,
}

impl Assembler {
    /// Nothing heard yet.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The counts so far.
    #[must_use]
    pub fn stats(&self) -> StreamStats {
        let mut s = self.stats;
        s.messages = self.unpacker.messages;
        s.gaps = self.unpacker.gaps;
        s.lost = self.unpacker.lost;
        s
    }

    /// Takes one message; `emit(frame, new_log)` gets every frame to keep,
    /// `new_log` true for the header of a log that differs from the one
    /// before (the frames after it belong to a new file).
    pub fn feed(&mut self, m: &LoggingData, emit: &mut impl FnMut(&[u8], bool)) {
        let piece = self.unpacker.feed(m);
        if piece.resync && !self.pending.is_empty() {
            self.stats.cut += 1;
            self.pending.clear();
        }
        self.pending.extend_from_slice(piece.bytes);
        loop {
            if self.pending.len() < 5 {
                return;
            }
            if self.pending[..2] != SYNC {
                // Not at a frame start: cannot happen on a clean stream.
                self.stats.misaligned += 1;
                self.pending.remove(0);
                continue;
            }
            let len = usize::from(u16::from_le_bytes([self.pending[3], self.pending[4]]));
            let total = len + FRAME_OVERHEAD;
            if self.pending.len() < total {
                return;
            }
            let frame: Vec<u8> = self.pending.drain(..total).collect();
            self.frame(&frame, emit);
        }
    }

    fn frame(&mut self, f: &[u8], emit: &mut impl FnMut(&[u8], bool)) {
        let kind = f[2];
        if self.repeating && kind == KIND_PARAMS {
            return;
        }
        self.repeating = false;
        let new_log = match (&self.header, kind) {
            (None, KIND_HEADER) => false,
            (None, _) => {
                self.stats.before_header += 1;
                return;
            }
            (Some(h), KIND_HEADER) if h.as_slice() == f => {
                self.stats.repeated_headers += 1;
                self.repeating = true;
                return;
            }
            (Some(_), KIND_HEADER) => true,
            (Some(_), _) => {
                if kind == KIND_NOTE {
                    self.stats.notes += 1;
                }
                emit(f, false);
                self.stats.frames += 1;
                self.stats.bytes += f.len() as u64;
                return;
            }
        };
        self.header = Some(f.to_vec());
        emit(f, new_log);
        self.stats.frames += 1;
        self.stats.bytes += f.len() as u64;
    }
}

/// What a `.tlog` held.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TlogStats {
    /// Records read.
    pub records: u32,
    /// LOGGING_DATA among them.
    pub logging_data: u32,
    /// Bytes skipped (not a record this reader understands).
    pub skipped: u64,
}

/// The LOGGING_DATA messages of a ground station's `.tlog` (each record:
/// an 8-byte big-endian time stamp, then one MAVLink packet; QGroundControl,
/// Mission Planner and OxiDeck write it), in file order.
#[must_use]
pub fn tlog_logging_data(data: &[u8]) -> (Vec<LoggingData>, TlogStats) {
    let mut out = Vec::new();
    let mut st = TlogStats::default();
    let mut i = 0;
    while i + 8 + 3 <= data.len() {
        let p = i + 8;
        let total = match data[p] {
            STX_V2 => {
                let sig = if data[p + 2] & oxi_mavlink::INCOMPAT_SIGNED != 0 {
                    13
                } else {
                    0
                };
                oxi_mavlink::HEADER_LEN + usize::from(data[p + 1]) + 2 + sig
            }
            // MAVLink 1: STX, len, seq, sys, comp, id, payload, CRC.
            0xFE => 6 + usize::from(data[p + 1]) + 2,
            _ => {
                st.skipped += 1;
                i += 1;
                continue;
            }
        };
        let Some(packet) = data.get(p..p + total) else {
            st.skipped += (data.len() - i) as u64;
            break;
        };
        st.records += 1;
        if let Some(m) = parse_one(packet).and_then(|f| f.parse::<LoggingData>()) {
            st.logging_data += 1;
            out.push(m);
        }
        i = p + total;
    }
    (out, st)
}

fn parse_one(packet: &[u8]) -> Option<Frame> {
    let mut p = Parser::new();
    packet.iter().find_map(|&b| p.push(b))
}

#[cfg(test)]
mod tests;
