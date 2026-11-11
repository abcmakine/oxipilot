// SPDX-License-Identifier: GPL-3.0-or-later
//! RC receiver contract (UART byte-stream protocols).

use core_types::{RcInput, Timestamp};

pub mod crsf;
pub mod sbus;

/// RC protocol driver.
///
/// Channels are delivered raw in microseconds (typically 988..=2012); the
/// core applies calibration, reversal and deadband (see
/// [`RcInput`]).
pub trait Rc {
    /// Feeds one received byte; returns a frame when a complete channel
    /// frame has arrived. `t` is the reception time.
    fn push(&mut self, byte: u8, t: Timestamp) -> Option<RcInput>;

    /// UART idle line seen: the frame boundary. Drops any partial frame so
    /// a lost byte cannot shift every following frame.
    fn idle(&mut self);
}

/// Converts an 11-bit SBUS/CRSF channel value to microseconds:
/// 172 -> 988, 992 -> 1500, 1811 -> 2012 (rounded).
pub(crate) fn ticks_to_us(raw: u16) -> u16 {
    let us = (u32::from(raw & 0x7FF) * 5 + 4) / 8 + 880;
    #[allow(clippy::cast_possible_truncation, reason = "max 2160")]
    let us = us as u16;
    us
}

/// Unpacks 16 little-endian, LSB-first 11-bit channels from 22 bytes.
pub(crate) fn unpack_11bit(data: &[u8; 22]) -> [u16; 16] {
    let mut out = [0u16; 16];
    let mut acc: u32 = 0;
    let mut bits = 0;
    let mut ch = 0;
    for &b in data {
        acc |= u32::from(b) << bits;
        bits += 8;
        while bits >= 11 && ch < 16 {
            #[allow(clippy::cast_possible_truncation, reason = "masked to 11 bits")]
            let v = (acc & 0x7FF) as u16;
            out[ch] = v;
            ch += 1;
            acc >>= 11;
            bits -= 11;
        }
    }
    out
}

/// Packs 16 11-bit values LSB first, as a transmitter would (tests).
#[cfg(test)]
pub(crate) fn pack_11bit(ch: &[u16; 16]) -> [u8; 22] {
    let mut out = [0u8; 22];
    for (i, &v) in ch.iter().enumerate() {
        for bit in 0..11 {
            if v & (1 << bit) != 0 {
                let pos = i * 11 + bit;
                out[pos / 8] |= 1 << (pos % 8);
            }
        }
    }
    out
}
