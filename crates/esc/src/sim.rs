// SPDX-License-Identifier: BSD-3-Clause
//! A simulated ESC bootloader for tests, driven byte by byte with
//! simulated time (microseconds).
//!
//! It behaves as the BLHeli-family bootloaders do on the points the client
//! relies on: it ignores everything until the connect sync (`BLHeli` and
//! its CRC), answers connect with nine bytes, checks the CRC of every
//! request (`0xC2` when wrong), answers set address with an ACK and a read
//! with data, CRC and ACK, keep-alive with `0xC1`, and leaves on RUN.
//! It also records what it was asked, so tests can assert on it: the
//! largest read, a read outside the settings block, and **any erase or
//! write request**.

use crate::crc::crc16;
use crate::frame::{ACK_COMMAND_ERROR, ACK_CRC_ERROR, ACK_OK, BYTE_US, cmd};
use crate::ident;

/// Which ESC to simulate.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    /// Bluejay 0.21 on an EFM8BB21, layout `#A_H_30#`.
    Bluejay,
    /// BLHeli_S 16.7 on an EFM8BB21, layout `#A_H_30#`, blank name.
    BlheliS,
    /// AM32 2.18 on an STM32F051, name `FLYCOLOR`.
    Am32,
    /// Never answers (no battery).
    Silent,
    /// Answers connect, but every read reply has a wrong CRC.
    BadCrc,
    /// Bluejay that waits 8 ms before replying and sends a byte every
    /// 1.5 ms.
    Slow,
}

/// What the simulated ESC was asked.
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct Record {
    /// Good connects.
    pub connects: u16,
    /// RUN requests taken.
    pub runs: u16,
    /// Largest read asked for, bytes.
    pub max_read: usize,
    /// A read reached past the settings block.
    pub read_outside_block: bool,
    /// An erase, program or set-buffer request came in.
    pub write_or_erase: bool,
    /// Requests with a bad CRC.
    pub bad_crc: u16,
}

const SIG_BB21: u16 = 0xE8B2;
const SIG_F051: u16 = 0x1F06;
const OUT_MAX: usize = 300;

/// The simulated bootloader.
pub struct SimEsc {
    kind: Kind,
    signature: u16,
    connected: bool,
    input: [u8; 32],
    n: usize,
    address: u16,
    out: [u8; OUT_MAX],
    out_len: usize,
    out_pos: usize,
    next_at: u64,
    /// What it was asked.
    pub record: Record,
}

impl SimEsc {
    /// A bootloader of `kind`, waiting for connect.
    #[must_use]
    pub const fn new(kind: Kind) -> Self {
        Self {
            kind,
            signature: match kind {
                Kind::Am32 => SIG_F051,
                _ => SIG_BB21,
            },
            connected: false,
            input: [0; 32],
            n: 0,
            address: 0,
            out: [0; OUT_MAX],
            out_len: 0,
            out_pos: 0,
            next_at: 0,
            record: Record {
                connects: 0,
                runs: 0,
                max_read: 0,
                read_outside_block: false,
                write_or_erase: false,
                bad_crc: 0,
            },
        }
    }

    fn block(&self) -> ident::SettingsBlock {
        ident::settings_block(self.signature).unwrap_or(ident::SettingsBlock {
            address: 0,
            read_len: 0,
            block_len: 0,
        })
    }

    /// The byte at flash `address`.
    fn memory(&self, address: u16) -> u8 {
        let b = self.block();
        let Some(off) = address.checked_sub(b.address).map(usize::from) else {
            return 0xFF;
        };
        let text = |s: &[u8], at: usize| s.get(off.wrapping_sub(at)).copied();
        match self.kind {
            Kind::Am32 => match off {
                0 => 1,
                1 => 3,
                2 => 12,
                3 => 2,
                4 => 18,
                5..=16 => text(b"FLYCOLOR\0\0\0\0", 5).unwrap_or(0),
                _ => 0xFF,
            },
            Kind::BlheliS => match off {
                0 => 16,
                1 => 7,
                2 => 33,
                0x40..=0x4F => text(b"#A_H_30#        ", 0x40).unwrap_or(b' '),
                0x50..=0x5F => text(b"#BLHELI$EFM8B21#", 0x50).unwrap_or(b' '),
                0x60..=0x6F => b' ',
                _ => 0x10,
            },
            _ => match off {
                0 => 0,
                1 => 21,
                2 => 208,
                0x40..=0x4F => text(b"#A_H_30#        ", 0x40).unwrap_or(b' '),
                0x50..=0x5F => text(b"#BLHELI$EFM8B21#", 0x50).unwrap_or(b' '),
                0x60..=0x6F => text(b"Bluejay (.1 RC1)", 0x60).unwrap_or(b' '),
                _ => 0x20,
            },
        }
    }

    fn reply_delay(&self) -> u64 {
        if self.kind == Kind::Slow { 8_000 } else { 200 }
    }

    fn byte_gap(&self) -> u64 {
        if self.kind == Kind::Slow {
            1_500
        } else {
            u64::from(BYTE_US)
        }
    }

    fn reply(&mut self, bytes: &[u8], now: u64) {
        self.out_len = 0;
        self.out_pos = 0;
        for &b in bytes {
            if let Some(d) = self.out.get_mut(self.out_len) {
                *d = b;
                self.out_len += 1;
            }
        }
        self.next_at = now + self.reply_delay();
    }

    /// A byte the client put on the wire, fully received at `now`.
    pub fn receive(&mut self, b: u8, now: u64) {
        if self.kind == Kind::Silent {
            return;
        }
        if self.n == self.input.len() {
            self.input.copy_within(1.., 0);
            self.n -= 1;
        }
        self.input[self.n] = b;
        self.n += 1;
        if !self.connected {
            let sync = crate::frame::CONNECT;
            if self.n >= 8 && self.input[self.n - 8..self.n] == sync[9..] {
                self.connected = true;
                self.n = 0;
                self.record.connects += 1;
                let [hi, lo] = self.signature.to_be_bytes();
                self.reply(&[b'4', b'7', b'1', 0x64, hi, lo, 6, 4, ACK_OK], now);
            }
            return;
        }
        let len = match self.input[0] {
            cmd::SET_ADDRESS | 0xFE => 6,
            _ => 4,
        };
        if self.n < len {
            return;
        }
        let req = self.input;
        self.n = 0;
        if crc16(&req[..len - 2]) != u16::from_le_bytes([req[len - 2], req[len - 1]]) {
            self.record.bad_crc += 1;
            self.reply(&[ACK_CRC_ERROR], now);
            return;
        }
        match req[0] {
            cmd::RUN => {
                self.record.runs += 1;
                self.connected = false;
            }
            cmd::SET_ADDRESS => {
                self.address = u16::from_be_bytes([req[2], req[3]]);
                self.reply(&[ACK_OK], now);
            }
            cmd::READ_SILABS | cmd::READ_ATMEL => {
                let n = if req[1] == 0 {
                    256
                } else {
                    usize::from(req[1])
                };
                self.record.max_read = self.record.max_read.max(n);
                let b = self.block();
                let end = usize::from(self.address) + n;
                if usize::from(self.address) < usize::from(b.address)
                    || end > usize::from(b.address) + usize::from(b.block_len)
                {
                    self.record.read_outside_block = true;
                }
                let mut buf = [0u8; OUT_MAX];
                for (k, d) in buf.iter_mut().take(n).enumerate() {
                    #[allow(clippy::cast_possible_truncation, reason = "flash is 64K")]
                    {
                        *d = self.memory(self.address.wrapping_add(k as u16));
                    }
                }
                let mut c = crc16(&buf[..n]).to_le_bytes();
                if self.kind == Kind::BadCrc {
                    c[0] ^= 0x55;
                }
                buf[n] = c[0];
                buf[n + 1] = c[1];
                buf[n + 2] = ACK_OK;
                self.reply(&buf[..n + 3], now);
            }
            cmd::KEEP_ALIVE => self.reply(&[ACK_COMMAND_ERROR], now),
            0x01 | 0x02 | 0x05 | 0xFE => {
                self.record.write_or_erase = true;
                self.reply(&[ACK_COMMAND_ERROR], now);
            }
            _ => self.reply(&[ACK_COMMAND_ERROR], now),
        }
    }

    /// The next byte the ESC sends, if one is due at `now`.
    pub fn transmit(&mut self, now: u64) -> Option<u8> {
        if self.out_pos < self.out_len && now >= self.next_at {
            let b = self.out.get(self.out_pos).copied();
            self.out_pos += 1;
            self.next_at = now + self.byte_gap();
            b
        } else {
            None
        }
    }

    /// Whether the ESC is in its bootloader and connected.
    #[must_use]
    pub const fn connected(&self) -> bool {
        self.connected
    }
}
