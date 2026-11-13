// SPDX-License-Identifier: GPL-3.0-or-later
//! MSP v1 framing (MultiWii Serial Protocol, as documented publicly by the
//! Betaflight/Cleanflight projects; no code taken from them).
//!
//! Request: `$M<` len cmd payload crc. Response: `$M>` (or `$M!` for an
//! error) len cmd payload crc. `crc` = XOR of len, cmd and payload bytes.

/// `MSP_RAW_IMU`: 9 x i16 - accelerometer (512 = 1 g), gyroscope (deg/s),
/// magnetometer.
pub const RAW_IMU: u8 = 102;
/// `MSP_ATTITUDE`: roll, pitch (0.1 deg), heading (deg).
pub const ATTITUDE: u8 = 108;
/// `MSP_ALTITUDE`: estimated altitude (cm, i32), vario (cm/s, i16).
pub const ALTITUDE: u8 = 109;

/// A request with no payload.
#[must_use]
pub fn request(cmd: u8) -> [u8; 6] {
    [b'$', b'M', b'<', 0, cmd, cmd]
}

/// One response.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Reply {
    /// Command.
    pub cmd: u8,
    /// Payload.
    pub payload: Vec<u8>,
    /// The flight controller answered `$M!` (unknown command).
    pub error: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum State {
    Dollar,
    M,
    Dir,
    Len,
    Cmd,
    Payload,
    Crc,
}

/// Byte-stream parser; garbage and bad checksums are skipped.
#[derive(Debug)]
pub struct Parser {
    state: State,
    error: bool,
    len: usize,
    cmd: u8,
    crc: u8,
    payload: Vec<u8>,
    /// Frames dropped for a bad checksum.
    pub bad_crc: u32,
}

impl Default for Parser {
    fn default() -> Self {
        Self::new()
    }
}

impl Parser {
    /// New parser.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: State::Dollar,
            error: false,
            len: 0,
            cmd: 0,
            crc: 0,
            payload: Vec::new(),
            bad_crc: 0,
        }
    }

    /// Feeds one byte.
    pub fn push(&mut self, b: u8) -> Option<Reply> {
        self.state = match self.state {
            State::Dollar => {
                if b == b'$' {
                    State::M
                } else {
                    State::Dollar
                }
            }
            State::M => {
                if b == b'M' {
                    State::Dir
                } else {
                    State::Dollar
                }
            }
            State::Dir => match b {
                b'>' | b'!' => {
                    self.error = b == b'!';
                    State::Len
                }
                _ => State::Dollar,
            },
            State::Len => {
                self.len = usize::from(b);
                self.crc = b;
                self.payload.clear();
                State::Cmd
            }
            State::Cmd => {
                self.cmd = b;
                self.crc ^= b;
                if self.len == 0 {
                    State::Crc
                } else {
                    State::Payload
                }
            }
            State::Payload => {
                self.payload.push(b);
                self.crc ^= b;
                if self.payload.len() == self.len {
                    State::Crc
                } else {
                    State::Payload
                }
            }
            State::Crc => {
                self.state = State::Dollar;
                if b != self.crc {
                    self.bad_crc += 1;
                    return None;
                }
                return Some(Reply {
                    cmd: self.cmd,
                    payload: core::mem::take(&mut self.payload),
                    error: self.error,
                });
            }
        };
        None
    }
}

/// Little-endian i16 at `i`.
#[must_use]
pub fn i16_at(p: &[u8], i: usize) -> Option<i16> {
    Some(i16::from_le_bytes([*p.get(i)?, *p.get(i + 1)?]))
}

/// Little-endian i32 at `i`.
#[must_use]
pub fn i32_at(p: &[u8], i: usize) -> Option<i32> {
    Some(i32::from_le_bytes([
        *p.get(i)?,
        *p.get(i + 1)?,
        *p.get(i + 2)?,
        *p.get(i + 3)?,
    ]))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reply(cmd: u8, payload: &[u8]) -> Vec<u8> {
        let mut v = vec![b'$', b'M', b'>', u8::try_from(payload.len()).unwrap(), cmd];
        v.extend_from_slice(payload);
        let crc = v[3..].iter().fold(0u8, |a, &b| a ^ b);
        v.push(crc);
        v
    }

    #[test]
    fn request_checksum_is_the_xor_of_len_and_cmd() {
        assert_eq!(request(RAW_IMU), [b'$', b'M', b'<', 0, 102, 102]);
    }

    #[test]
    fn reply_is_parsed_after_garbage_and_a_bad_frame() {
        let mut p = Parser::new();
        let mut bytes = vec![0x00, b'$', b'X'];
        let mut bad = reply(ATTITUDE, &[1, 2, 3, 4, 5, 6]);
        let last = bad.len() - 1;
        bad[last] ^= 0xFF;
        bytes.extend(bad);
        bytes.extend(reply(ATTITUDE, &[0x10, 0, 0xF6, 0xFF, 90, 0]));
        let got: Vec<Reply> = bytes.iter().filter_map(|&b| p.push(b)).collect();
        assert_eq!(got.len(), 1);
        assert_eq!(p.bad_crc, 1);
        assert_eq!(i16_at(&got[0].payload, 0), Some(16));
        assert_eq!(i16_at(&got[0].payload, 2), Some(-10));
        assert_eq!(i16_at(&got[0].payload, 4), Some(90));
        assert_eq!(i16_at(&got[0].payload, 5), None);
    }

    #[test]
    fn error_reply_is_flagged() {
        let mut p = Parser::new();
        let mut v = reply(ALTITUDE, &[]);
        v[2] = b'!';
        let r = v.iter().find_map(|&b| p.push(b)).unwrap();
        assert!(r.error);
        assert!(r.payload.is_empty());
    }
}
