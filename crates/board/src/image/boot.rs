// SPDX-License-Identifier: BSD-3-Clause
//! The board image's boot block (ADR-0042 part 4): what the board file's
//! `[boot]` says, for OxiBoot to read at run time.
//!
//! A separate block after the base image and its S1 block (if any), in the
//! S1 block's form: magic [`BOOT_MAGIC`], `u16` version, `u16` length,
//! records `tag u8, length u8, data`, CRC-32 of the block before it. A
//! board without `[boot]` has no block, so its image keeps every byte
//! (the F405 golden images); the firmware's decoders
//! ([`super::BoardImage::decode`], [`super::BoardSetup::decode`]) stop
//! before it and never see it.
//!
//! Records:
//!
//! - [`BOOT_BOARD`] (8 bytes): ROM entry ([`ROM_ENTRY_CODES`] order of
//!   [`crate::board::ROM_ENTRY_WAYS`]), LED pin, LED flags (bit 0 active
//!   low), button pin, button level (`0` low, `1` high, [`super::NONE`]),
//!   VBUS pin, wait `u16` ms ([`WAIT_DEFAULT`]: OxiBoot's default).
//! - [`BOOT_INTERIM`] (12 bytes), only under a shipped bootloader: loader
//!   (`0` ArduPilot's), stay register (`0` RTC backup 0), parameters (`0`
//!   RAM), a zero byte, board id `u32`, stay value `u32`.

use super::{ImageError, MAGIC, S1_MAGIC, crc32};

/// Magic of the boot block.
pub const BOOT_MAGIC: [u8; 4] = *b"OXBT";
/// Version of the boot block.
pub const BOOT_VERSION: u16 = 1;
/// Record: the board's boot facts.
pub const BOOT_BOARD: u8 = 1;
/// Record: the interim under a shipped bootloader.
pub const BOOT_INTERIM: u8 = 2;
/// [`BootSetup::wait_ms`] value meaning "OxiBoot's default".
pub const WAIT_DEFAULT: u16 = 0xFFFF;
/// ROM entry codes, the index into [`crate::board::ROM_ENTRY_WAYS`].
pub const ROM_ENTRY_CODES: usize = 4;

/// The interim facts ([`BOOT_INTERIM`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Interim {
    /// `0`: ArduPilot's bootloader.
    pub loader: u8,
    /// `0`: RTC backup register 0.
    pub stay_register: u8,
    /// `0`: parameters in RAM.
    pub params: u8,
    /// The upload file's board id.
    pub board_id: u32,
    /// The stay request's value.
    pub stay_value: u32,
}

/// The decoded boot block.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BootSetup {
    /// ROM entry code (`0` button, `1` pads, `2` co-processor, `3` none).
    pub rom_entry: u8,
    /// OxiBoot's LED pin code ([`super::NONE`]: none).
    pub led: u8,
    /// The LED lights when low.
    pub led_active_low: bool,
    /// Button pin code.
    pub button: u8,
    /// Button level when pressed (`0` low, `1` high, [`super::NONE`]).
    pub button_level: u8,
    /// VBUS sense pin code ([`super::NONE`]: the chip's own).
    pub vbus: u8,
    /// Wait with USB power, ms ([`WAIT_DEFAULT`]).
    pub wait_ms: u16,
    /// Present under a shipped bootloader.
    pub interim: Option<Interim>,
}

/// The block's start after the base image and an S1 block, if any.
fn block_start(img: &[u8]) -> Result<usize, ImageError> {
    if img.len() < 8 || img[..4] != MAGIC {
        return Err(ImageError::BadHeader);
    }
    let mut at = 8 + usize::from(u16::from_le_bytes([img[6], img[7]])) + 4;
    if img.get(at..at + 4) == Some(&S1_MAGIC[..]) {
        let len = img.get(at + 6..at + 8).ok_or(ImageError::BadData)?;
        at += 8 + usize::from(u16::from_le_bytes([len[0], len[1]])) + 4;
    }
    Ok(at)
}

impl BootSetup {
    /// Decodes the boot block of the board image `img` starts with.
    /// `Ok(None)`: no block (a board without `[boot]`, or erased flash
    /// after the image): OxiBoot uses the chip's defaults.
    ///
    /// # Errors
    /// Not a board image, a bad block header or checksum, a malformed or
    /// unknown record, no [`BOOT_BOARD`] record.
    pub fn decode(img: &[u8]) -> Result<Option<Self>, ImageError> {
        let start = block_start(img)?;
        let Some(head) = img.get(start..start + 8) else {
            return Ok(None);
        };
        if head[..4] != BOOT_MAGIC {
            return Ok(None);
        }
        if u16::from_le_bytes([head[4], head[5]]) != BOOT_VERSION {
            return Err(ImageError::BadHeader);
        }
        let end = start + 8 + usize::from(u16::from_le_bytes([head[6], head[7]]));
        let crc = img.get(end..end + 4).ok_or(ImageError::BadData)?;
        if crc32(&img[start..end]) != u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]) {
            return Err(ImageError::BadChecksum);
        }
        let b = &img[start + 8..end];
        let mut out: Option<Self> = None;
        let mut interim = None;
        let mut i = 0;
        while i < b.len() {
            let (Some(&tag), Some(&len)) = (b.get(i), b.get(i + 1)) else {
                return Err(ImageError::BadData);
            };
            let d = b
                .get(i + 2..i + 2 + usize::from(len))
                .ok_or(ImageError::BadData)?;
            let w = |at: usize| u32::from_le_bytes([d[at], d[at + 1], d[at + 2], d[at + 3]]);
            match (tag, d.len()) {
                (BOOT_BOARD, 8) if out.is_none() => {
                    if usize::from(d[0]) >= ROM_ENTRY_CODES {
                        return Err(ImageError::BadData);
                    }
                    out = Some(Self {
                        rom_entry: d[0],
                        led: d[1],
                        led_active_low: d[2] & 1 != 0,
                        button: d[3],
                        button_level: d[4],
                        vbus: d[5],
                        wait_ms: u16::from_le_bytes([d[6], d[7]]),
                        interim: None,
                    });
                }
                (BOOT_INTERIM, 12) if interim.is_none() => {
                    interim = Some(Interim {
                        loader: d[0],
                        stay_register: d[1],
                        params: d[2],
                        board_id: w(4),
                        stay_value: w(8),
                    });
                }
                _ => return Err(ImageError::BadData),
            }
            i += 2 + usize::from(len);
        }
        let mut s = out.ok_or(ImageError::BadData)?;
        s.interim = interim;
        Ok(Some(s))
    }
}

/// The boot block of a linted board; empty when it has no `[boot]`.
///
/// # Errors
/// A value that does not fit the format (lint refuses it first).
#[cfg(feature = "std")]
pub fn block(board: &crate::board::BoardDef) -> Result<std::vec::Vec<u8>, std::string::String> {
    use crate::board::{INTERIM_LOADERS, INTERIM_PARAMS, ROM_ENTRY_WAYS, STAY_REGISTERS};
    use std::vec::Vec;
    let Some(b) = &board.boot else {
        return Ok(Vec::new());
    };
    let code = |list: &[&str], v: &str, what: &str| {
        list.iter()
            .position(|x| *x == v)
            .and_then(|i| u8::try_from(i).ok())
            .ok_or_else(|| std::format!("boot.{what} = \"{v}\": unknown"))
    };
    let pin = |p: Option<&str>| super::pin_code(p.and_then(crate::Pin::parse));
    let led = b.led.as_deref().or(board.board.led.as_deref());
    let low = b.led_active_low.unwrap_or(board.board.led_active_low);
    let level = match b.button_level.as_deref() {
        None => super::NONE,
        Some("low") => 0,
        Some("high") => 1,
        Some(v) => return Err(std::format!("boot.button_level = \"{v}\": unknown")),
    };
    let mut r = Vec::new();
    let mut d = std::vec![
        code(ROM_ENTRY_WAYS, &b.rom_entry, "rom_entry")?,
        pin(led),
        u8::from(low),
        pin(b.button.as_deref()),
        level,
        pin(b.vbus.as_deref()),
    ];
    d.extend_from_slice(&b.wait_ms.unwrap_or(WAIT_DEFAULT).to_le_bytes());
    r.push(BOOT_BOARD);
    r.push(8);
    r.extend(d);
    if let Some(i) = &b.interim {
        r.push(BOOT_INTERIM);
        r.push(12);
        r.push(code(INTERIM_LOADERS, &i.loader, "interim.loader")?);
        r.push(code(
            STAY_REGISTERS,
            &i.stay_register,
            "interim.stay_register",
        )?);
        r.push(code(INTERIM_PARAMS, &i.params, "interim.params")?);
        r.push(0);
        r.extend_from_slice(&i.board_id.to_le_bytes());
        r.extend_from_slice(&i.stay_value.to_le_bytes());
    }
    let len = u16::try_from(r.len()).map_err(|_| "boot block too large")?;
    let mut out = Vec::new();
    out.extend_from_slice(&BOOT_MAGIC);
    out.extend_from_slice(&BOOT_VERSION.to_le_bytes());
    out.extend_from_slice(&len.to_le_bytes());
    out.extend(r);
    let crc = crc32(&out);
    out.extend_from_slice(&crc.to_le_bytes());
    Ok(out)
}
