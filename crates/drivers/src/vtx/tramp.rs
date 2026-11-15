// SPDX-License-Identifier: GPL-3.0-or-later
//! IRC Tramp (analog video transmitter control).
//!
//! Written from the protocol as publicly described; Betaflight's driver
//! was read for the frame layout and field order (reading log in
//! `docs/temiz-oda-politikasi.md`), no code copied.
//!
//! Line: one wire, half duplex, 9600 baud, 8N1. Every frame is 16 bytes:
//! `0F cmd p0 p1 .. p11 sum 00`, `sum` the byte sum of bytes 1..=13.
//! Requests `r` (limits) and `v` (status) are answered with the same
//! command byte; `F` (frequency, MHz), `P` (power, mW) and `I` (1 normal,
//! 0 pit mode) are not answered. On the shared wire our own request comes
//! back too: it carries zeros where a reply carries a frequency.

use super::Levels;

/// Frame length.
pub const FRAME_LEN: usize = 16;
const START: u8 = 0x0F;

fn frame(cmd: u8, param: u16) -> [u8; FRAME_LEN] {
    let mut f = [0u8; FRAME_LEN];
    f[0] = START;
    f[1] = cmd;
    f[2..4].copy_from_slice(&param.to_le_bytes());
    f[14] = checksum(&f);
    f
}

fn checksum(f: &[u8; FRAME_LEN]) -> u8 {
    f[1..14].iter().fold(0u8, |s, b| s.wrapping_add(*b))
}

/// "Report your limits" (frequency range, highest power).
#[must_use]
pub fn get_limits() -> [u8; FRAME_LEN] {
    frame(b'r', 0)
}

/// "Report your status" (frequency, power, pit mode).
#[must_use]
pub fn get_status() -> [u8; FRAME_LEN] {
    frame(b'v', 0)
}

/// Set the frequency, MHz.
#[must_use]
pub fn set_frequency(mhz: u16) -> [u8; FRAME_LEN] {
    frame(b'F', mhz)
}

/// Set the power, mW.
#[must_use]
pub fn set_power(mw: u16) -> [u8; FRAME_LEN] {
    frame(b'P', mw)
}

/// Pit mode on or off.
#[must_use]
pub fn set_pit(on: bool) -> [u8; FRAME_LEN] {
    frame(b'I', u16::from(!on))
}

/// The levels Tramp transmitters commonly have, up to `max_mw` (from
/// [`Reply::Limits`]; 0: not known, all of them). The wire value is the
/// power in mW.
#[must_use]
pub fn levels(max_mw: u16) -> Levels {
    const COMMON: [u16; 5] = [25, 100, 200, 400, 600];
    let mut pairs = [(0u16, 0u16); 5];
    let mut n = 0;
    for mw in COMMON {
        if max_mw == 0 || mw <= max_mw || n == 0 {
            pairs[n] = (mw, mw);
            n += 1;
        }
    }
    Levels::from_pairs(&pairs[..n])
}

/// What a reply said.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Reply {
    /// Answer to [`get_limits`].
    Limits {
        /// Lowest frequency, MHz.
        min_mhz: u16,
        /// Highest frequency, MHz.
        max_mhz: u16,
        /// Highest power, mW.
        max_mw: u16,
    },
    /// Answer to [`get_status`].
    Status {
        /// Frequency, MHz.
        freq_mhz: u16,
        /// Configured power, mW.
        power_mw: u16,
        /// Pit mode active.
        pit: bool,
        /// Power actually radiated, mW.
        actual_mw: u16,
    },
}

/// Byte-stream reply parser.
#[derive(Clone, Copy, Debug)]
pub struct Parser {
    buf: [u8; FRAME_LEN],
    n: usize,
    /// Frames whose checksum did not match.
    pub bad_crc: u32,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; FRAME_LEN],
            n: 0,
            bad_crc: 0,
        }
    }

    /// Feeds one byte; returns a decoded reply when one is complete.
    pub fn push(&mut self, b: u8) -> Option<Reply> {
        if self.n == 0 && b != START {
            return None;
        }
        self.buf[self.n] = b;
        self.n += 1;
        if self.n < FRAME_LEN {
            return None;
        }
        self.n = 0;
        let f = &self.buf;
        if checksum(f) != f[14] {
            self.bad_crc = self.bad_crc.saturating_add(1);
            return None;
        }
        let u16_at = |i: usize| u16::from_le_bytes([f[i], f[i + 1]]);
        // Our own request echoed back has no frequency.
        if u16_at(2) == 0 {
            return None;
        }
        match f[1] {
            b'r' => Some(Reply::Limits {
                min_mhz: u16_at(2),
                max_mhz: u16_at(4),
                max_mw: u16_at(6),
            }),
            b'v' => Some(Reply::Status {
                freq_mhz: u16_at(2),
                power_mw: u16_at(4),
                pit: f[7] != 0,
                actual_mw: u16_at(8),
            }),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(p: &mut Parser, bytes: &[u8]) -> Vec<Reply> {
        bytes.iter().filter_map(|b| p.push(*b)).collect()
    }

    fn reply(cmd: u8, fields: &[u8]) -> [u8; FRAME_LEN] {
        let mut f = [0u8; FRAME_LEN];
        f[0] = START;
        f[1] = cmd;
        f[2..2 + fields.len()].copy_from_slice(fields);
        f[14] = checksum(&f);
        f
    }

    #[test]
    fn requests_are_16_bytes_with_the_sum_of_bytes_1_to_13() {
        let f = set_frequency(5800);
        assert_eq!(f.len(), 16);
        assert_eq!(&f[..4], &[0x0F, b'F', 0xA8, 0x16]);
        assert_eq!(f[14], b'F'.wrapping_add(0xA8).wrapping_add(0x16));
        assert_eq!(f[15], 0);
        assert_eq!(set_pit(true)[2], 0, "pit mode on is 0 on the wire");
        assert_eq!(set_pit(false)[2], 1);
    }

    #[test]
    fn a_status_reply_is_decoded_and_our_own_echo_is_not() {
        let mut p = Parser::new();
        // Echo of the request (zeros), then the reply: 5800 MHz, 200 mW
        // configured, pit off, 198 mW actual.
        let mut wire = get_status().to_vec();
        wire.extend_from_slice(&reply(b'v', &[0xA8, 0x16, 200, 0, 0, 0, 198, 0]));
        assert_eq!(
            feed(&mut p, &wire),
            [Reply::Status {
                freq_mhz: 5800,
                power_mw: 200,
                pit: false,
                actual_mw: 198
            }]
        );
        assert_eq!(p.bad_crc, 0);
    }

    #[test]
    fn limits_cap_the_common_levels_and_a_bad_sum_is_counted() {
        let mut p = Parser::new();
        let r = reply(b'r', &[0x18, 0x15, 0x3A, 0x17, 200, 0]);
        assert_eq!(
            feed(&mut p, &r),
            [Reply::Limits {
                min_mhz: 5400,
                max_mhz: 5946,
                max_mw: 200
            }]
        );
        let l = levels(200);
        assert_eq!(&l.mw[..usize::from(l.n)], &[25, 100, 200]);
        assert_eq!(levels(0).n, 5);
        let mut bad = r;
        bad[5] ^= 1;
        assert!(feed(&mut p, &bad).is_empty());
        assert_eq!(p.bad_crc, 1);
    }
}
