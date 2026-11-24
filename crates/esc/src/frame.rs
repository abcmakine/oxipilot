// SPDX-License-Identifier: BSD-3-Clause
//! Bootloader requests and replies.
//!
//! A request is a command byte, a parameter byte (and for set address two
//! more), then CRC-16/ARC low byte first. A reply ends with an ACK byte
//! ([`ACK_OK`] and the error codes below). Connect is the exception: a
//! fixed preamble whose CRC covers only `BLHeli`, answered with nine bytes
//! and no CRC.
//!
//! Only the requests E14 needs exist ([`Request`]). Erase (0x02), program
//! flash (0x01), program EEPROM (0x05) and set buffer (0xFE, which only
//! feeds a write) are deliberately absent: the enum cannot express them,
//! so no caller can send them by mistake.

use crate::crc::crc16;

/// Bit rate of the bootloader link.
pub const BAUD: u32 = 19_200;
/// Wire time of one byte (start, 8 data, stop), microseconds, rounded up.
pub const BYTE_US: u32 = 521;
/// Longest request (connect).
pub const MAX_FRAME: usize = 17;

/// Reply: command done.
pub const ACK_OK: u8 = 0x30;
/// Reply: verify error.
pub const ACK_VERIFY_ERROR: u8 = 0xC0;
/// Reply: unknown or refused command (also the answer to keep-alive).
pub const ACK_COMMAND_ERROR: u8 = 0xC1;
/// Reply: the request's CRC was wrong.
pub const ACK_CRC_ERROR: u8 = 0xC2;

/// Command bytes this crate sends.
pub mod cmd {
    /// Leave the bootloader and start the ESC firmware.
    pub const RUN: u8 = 0x00;
    /// Read flash (SiLabs).
    pub const READ_SILABS: u8 = 0x03;
    /// Read flash (Atmel).
    pub const READ_ATMEL: u8 = 0x07;
    /// Keep-alive; a live bootloader answers [`super::ACK_COMMAND_ERROR`].
    pub const KEEP_ALIVE: u8 = 0xFD;
    /// Set the address for the next read.
    pub const SET_ADDRESS: u8 = 0xFF;
    /// Every command byte [`super::Request`] can produce after connect.
    pub const ALL: [u8; 5] = [RUN, READ_SILABS, READ_ATMEL, KEEP_ALIVE, SET_ADDRESS];
}

/// The connect sync text; the connect CRC covers only these bytes.
const SYNC: &[u8; 6] = b"BLHeli";
const SYNC_CRC: u16 = crc16(SYNC);

/// The connect request: eight zero bytes, 0x0D, `BLHeli`, CRC of
/// `BLHeli` (`F4 7D`).
pub const CONNECT: [u8; MAX_FRAME] = [
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0x0D,
    SYNC[0],
    SYNC[1],
    SYNC[2],
    SYNC[3],
    SYNC[4],
    SYNC[5],
    SYNC_CRC.to_le_bytes()[0],
    SYNC_CRC.to_le_bytes()[1],
];

/// Length of the connect reply: `4 7 1 x sigH sigL boot pages ACK`.
pub const CONNECT_REPLY: usize = 9;

/// A request the read-only client may send.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Request {
    /// Wake the bootloader and ask who it is.
    Connect,
    /// Set the flash address of the next read.
    SetAddress(u16),
    /// Read `len` bytes (1..=255; 0 is sent as 1, never as 256).
    Read {
        /// Number of bytes.
        len: u8,
        /// Atmel read command instead of the SiLabs one.
        atmel: bool,
    },
    /// Keep the bootloader awake.
    KeepAlive,
    /// Leave the bootloader.
    Run,
}

/// An encoded request.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Frame {
    bytes: [u8; MAX_FRAME],
    len: u8,
}

impl Frame {
    /// The bytes to put on the wire.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        self.bytes.get(..usize::from(self.len)).unwrap_or(&[])
    }

    /// Wire time, microseconds.
    #[must_use]
    pub const fn wire_us(&self) -> u32 {
        self.len as u32 * BYTE_US
    }

    /// The command byte (`None` for connect).
    #[must_use]
    pub fn command(&self) -> Option<u8> {
        if usize::from(self.len) == MAX_FRAME {
            None
        } else {
            self.bytes.first().copied()
        }
    }

    fn with_crc(body: &[u8]) -> Self {
        let mut bytes = [0u8; MAX_FRAME];
        let n = body.len().min(MAX_FRAME - 2);
        bytes[..n].copy_from_slice(&body[..n]);
        let c = crc16(&bytes[..n]).to_le_bytes();
        bytes[n] = c[0];
        bytes[n + 1] = c[1];
        #[allow(clippy::cast_possible_truncation, reason = "at most 17")]
        Self {
            bytes,
            len: (n + 2) as u8,
        }
    }
}

impl Request {
    /// The request on the wire.
    #[must_use]
    pub fn frame(self) -> Frame {
        match self {
            Self::Connect => Frame {
                bytes: CONNECT,
                #[allow(clippy::cast_possible_truncation, reason = "17")]
                len: MAX_FRAME as u8,
            },
            Self::SetAddress(a) => {
                let [hi, lo] = a.to_be_bytes();
                Frame::with_crc(&[cmd::SET_ADDRESS, 0, hi, lo])
            }
            Self::Read { len, atmel } => Frame::with_crc(&[
                if atmel {
                    cmd::READ_ATMEL
                } else {
                    cmd::READ_SILABS
                },
                len.max(1),
            ]),
            Self::KeepAlive => Frame::with_crc(&[cmd::KEEP_ALIVE, 0]),
            Self::Run => Frame::with_crc(&[cmd::RUN, 0]),
        }
    }
}

/// What the bootloader said in its connect reply.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BootInfo {
    /// Device signature, high byte first (`0xE8B2` for an EFM8BB21).
    pub signature: u16,
    /// The byte after `471` (an interface or pin code; unused).
    pub code: u8,
    /// Bootloader version.
    pub boot_version: u8,
    /// Bootloader pages.
    pub boot_pages: u8,
}

/// Why a reply was not accepted.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ReplyError {
    /// Fewer bytes than the reply needs.
    Short,
    /// The connect reply does not start with `471`.
    NotBootloader,
    /// The ACK byte was not [`ACK_OK`] (the byte it was).
    Nack(u8),
    /// The read data's CRC does not match.
    Crc,
}

/// Parses a connect reply (nine bytes).
///
/// # Errors
/// [`ReplyError`] when it is short, not from a bootloader, or not ACKed.
pub fn parse_connect(r: &[u8]) -> Result<BootInfo, ReplyError> {
    let Some(&[a, b, c, code, hi, lo, boot_version, boot_pages, ack]) = r
        .get(..CONNECT_REPLY)
        .and_then(|s| <&[u8; 9]>::try_from(s).ok())
    else {
        return Err(ReplyError::Short);
    };
    if [a, b, c] != *b"471" {
        return Err(ReplyError::NotBootloader);
    }
    if ack != ACK_OK {
        return Err(ReplyError::Nack(ack));
    }
    Ok(BootInfo {
        signature: u16::from_be_bytes([hi, lo]),
        code,
        boot_version,
        boot_pages,
    })
}

/// Parses a one-byte ACK reply (set address).
///
/// # Errors
/// [`ReplyError::Short`] or [`ReplyError::Nack`].
pub fn parse_ack(r: &[u8]) -> Result<(), ReplyError> {
    match r.first() {
        None => Err(ReplyError::Short),
        Some(&ACK_OK) => Ok(()),
        Some(&b) => Err(ReplyError::Nack(b)),
    }
}

/// Whether a keep-alive reply says the bootloader is alive (it answers the
/// unknown command with [`ACK_COMMAND_ERROR`]).
#[must_use]
pub fn keep_alive_ok(r: &[u8]) -> bool {
    r.first() == Some(&ACK_COMMAND_ERROR)
}

/// Bytes a read reply of `len` data bytes has: data, CRC (2), ACK.
#[must_use]
pub const fn read_reply_len(len: u8) -> usize {
    let n = if len == 0 { 1 } else { len as usize };
    n + 3
}

/// Parses a read reply of `len` data bytes; returns the data.
///
/// # Errors
/// [`ReplyError::Short`], [`ReplyError::Nack`] or [`ReplyError::Crc`].
pub fn parse_read(r: &[u8], len: u8) -> Result<&[u8], ReplyError> {
    let n = read_reply_len(len) - 3;
    let (Some(data), Some(&[lo, hi, ack])) = (r.get(..n), r.get(n..n + 3)) else {
        return Err(ReplyError::Short);
    };
    if ack != ACK_OK {
        return Err(ReplyError::Nack(ack));
    }
    if crc16(data) != u16::from_le_bytes([lo, hi]) {
        return Err(ReplyError::Crc);
    }
    Ok(data)
}
