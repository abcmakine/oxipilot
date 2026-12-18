// SPDX-License-Identifier: BSD-3-Clause
//! The message trait and the framing of an outgoing message.

use crate::{HEADER_LEN, MAX_FRAME_LEN, STX_V2, crc, crc_accumulate};

/// A MAVLink message.
pub trait Message: Sized {
    /// Message id.
    const ID: u32;
    /// The CRC_EXTRA byte.
    const CRC_EXTRA: u8;
    /// Full payload length without extensions.
    const LEN: usize;
    /// Writes the payload (`out` is at least `LEN` bytes).
    fn write(&self, out: &mut [u8]);
    /// Reads the payload. `p` can be short (trailing zeros truncated); missing
    /// bytes count as zero.
    fn read(p: &[u8]) -> Self;
}

/// Sender identity.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Endpoint {
    /// System id (the vehicle).
    pub sysid: u8,
    /// Component id (1: autopilot).
    pub compid: u8,
}

/// Frames the message; returns the number of bytes written into `out`.
pub fn encode<M: Message>(m: &M, seq: u8, from: Endpoint, out: &mut [u8; MAX_FRAME_LEN]) -> usize {
    let mut payload = [0u8; 255];
    m.write(&mut payload);
    // Trailing zeros are truncated; at least one byte is left.
    let mut len = M::LEN.min(255);
    while len > 1 && payload[len - 1] == 0 {
        len -= 1;
    }
    let id = M::ID.to_le_bytes();
    out[0] = STX_V2;
    out[1] = u8::try_from(len).unwrap_or(u8::MAX);
    out[2] = 0;
    out[3] = 0;
    out[4] = seq;
    out[5] = from.sysid;
    out[6] = from.compid;
    out[7..10].copy_from_slice(&id[..3]);
    out[HEADER_LEN..HEADER_LEN + len].copy_from_slice(&payload[..len]);
    let c = crc_accumulate(M::CRC_EXTRA, crc(&out[1..HEADER_LEN + len]));
    out[HEADER_LEN + len..HEADER_LEN + len + 2].copy_from_slice(&c.to_le_bytes());
    HEADER_LEN + len + 2
}
