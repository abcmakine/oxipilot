// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink 2 tunnelled in CRTP (ADR-0024 D4): one byte stream in each
//! direction on [`port::MAVLINK`] channel [`CHANNEL`].
//!
//! The framing is the one OxiDeck's BLE plan assumes: the sender cuts the
//! MAVLink byte stream into pieces of at most [`PIECE`] bytes, one CRTP
//! packet each, in order; the receiver concatenates the pieces of the port
//! and parses MAVLink as from a serial line. There is no extra header: a
//! piece may end inside a frame and the next one continue it, so a lost
//! piece costs the frames it touched and the MAVLink parser finds the next
//! start byte by itself (its CRC rejects the broken frame).
//!
//! [`PIECE`] is 18 bytes, not the CRTP maximum of 30: with BLE one CRTP
//! packet travels in a 20-byte write or notification (one control byte,
//! the CRTP header, 18 data bytes), so 18 is the largest piece that never
//! costs two BLE transfers. Over the Crazyradio it only costs some
//! throughput. The receiver takes pieces up to the CRTP maximum.
//!
//! [`TxQueue`] is the sending side: whole frames in, pieces out. A frame
//! that does not fit is refused as a whole (stale telemetry is dropped,
//! never queued behind and never cut).

use crate::crtp::{MAX_DATA, Packet, port};

/// Largest piece of the stream sent in one CRTP packet.
pub const PIECE: usize = 18;
/// The CRTP channel of the tunnel on [`port::MAVLINK`].
pub const CHANNEL: u8 = 0;

/// The tunnelled bytes of a received packet; `None` for any other port or
/// channel (and for the null packet).
#[must_use]
pub fn payload(p: &Packet) -> Option<&[u8]> {
    (!p.is_null() && p.port() == port::MAVLINK && p.channel() == CHANNEL).then(|| p.data())
}

/// One tunnel packet carrying `bytes` (at most [`MAX_DATA`]); `None` if
/// longer.
#[must_use]
pub fn packet(bytes: &[u8]) -> Option<Packet> {
    Packet::new(port::MAVLINK, CHANNEL, bytes)
}

/// The sending side of the tunnel: a byte ring of `N` bytes that takes
/// whole frames and gives [`PIECE`]-byte packets.
#[derive(Clone, Debug)]
pub struct TxQueue<const N: usize> {
    buf: [u8; N],
    head: usize,
    len: usize,
    dropped: u32,
}

impl<const N: usize> Default for TxQueue<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> TxQueue<N> {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            head: 0,
            len: 0,
            dropped: 0,
        }
    }

    /// Bytes waiting.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Nothing waiting.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Room left, bytes.
    #[must_use]
    pub const fn free(&self) -> usize {
        N - self.len
    }

    /// Frames refused for lack of room since start.
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Queues a whole frame, or nothing: `false` (and counted) when it
    /// does not fit in the room left.
    pub fn push_frame(&mut self, frame: &[u8]) -> bool {
        if frame.len() > self.free() {
            self.dropped = self.dropped.wrapping_add(1);
            return false;
        }
        for &b in frame {
            // `len < N` here, so N > 0 and the index is in range.
            let i = (self.head + self.len) % N;
            if let Some(slot) = self.buf.get_mut(i) {
                *slot = b;
            }
            self.len += 1;
        }
        true
    }

    /// The next piece (up to [`PIECE`] bytes) as a tunnel packet, or
    /// `None` when nothing waits.
    pub fn next_packet(&mut self) -> Option<Packet> {
        if self.len == 0 {
            return None;
        }
        let n = self.len.min(PIECE);
        let mut piece = [0u8; PIECE];
        for slot in piece.iter_mut().take(n) {
            *slot = self.buf.get(self.head).copied().unwrap_or(0);
            self.head = (self.head + 1) % N;
            self.len -= 1;
        }
        packet(piece.get(..n)?)
    }

    /// Drops everything waiting (the link went away).
    pub const fn clear(&mut self) {
        self.head = 0;
        self.len = 0;
    }
}

const _: () = assert!(PIECE <= MAX_DATA);
