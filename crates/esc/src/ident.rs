// SPDX-License-Identifier: BSD-3-Clause
//! Who an ESC is: device class from the bootloader signature, where its
//! settings block is, and what that block says.
//!
//! Facts used (checked against the BLHeli_S, Bluejay and AM32 sources and
//! esc-configurator's layout tables, clean-room log 2026-11-17):
//!
//! | Class | Signature | Settings block |
//! |---|---|---|
//! | SiLabs EFM8 | `0xE801..=0xF8FF` (BB10 `E8B1`, BB21 `E8B2`, BB51 `E8B5`) | flash `0x1A00` (`0x3000` on BB51): +0 main revision, +1 sub revision, +2 layout revision, +0x40 layout tag, +0x50 MCU tag, +0x60 name (16 chars each) |
//! | Atmel | `9307`, `930A`, `930F`, `940B` | EEPROM (not read in E14) |
//! | ARM | low byte `06`, high byte `01..=8F` | AM32: flash `0x7C00` (high byte `1F`, 32K) or `0xF800` (`35`, 64K): +0 boot flag, +1 layout revision, +2 bootloader revision, +3 major, +4 minor, +5 name (12 chars) |
//!
//! BLHeli_S 16.7 has layout revision 33 and a blank name; Bluejay has a
//! layout revision above 200 (208 for 0.21) and a name starting with
//! `Bluejay`. BLHeli_32 cannot be told apart beyond "ARM, unknown".

use core::fmt::Write as _;

/// A 16-character tag from the settings block.
pub type Tag = [u8; 16];

/// What kind of MCU the bootloader runs on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DeviceClass {
    /// SiLabs EFM8 / C8051 (BLHeli_S, Bluejay).
    SiLabs,
    /// Atmel AVR (BLHeli).
    Atmel,
    /// ARM (AM32, BLHeli_32).
    Arm,
    /// A signature none of the above.
    Unknown,
}

impl DeviceClass {
    /// Class of a signature (high byte first).
    #[must_use]
    pub const fn of(signature: u16) -> Self {
        let [hi, lo] = signature.to_be_bytes();
        if matches!(signature, 0x9307 | 0x930A | 0x930F | 0x940B) {
            Self::Atmel
        } else if signature > 0xE800 && signature < 0xF900 {
            Self::SiLabs
        } else if lo == 0x06 && hi > 0 && hi < 0x90 {
            Self::Arm
        } else {
            Self::Unknown
        }
    }
}

/// Size of the BLHeli_S settings block, the smallest SiLabs layout
/// (Bluejay's is 0xFF): the name ends at 0x70.
pub const SILABS_BLOCK: u16 = 0x70;
/// Size of the AM32 settings block.
pub const AM32_BLOCK: u16 = 0xB0;
/// Bytes of the AM32 block E14 reads: up to the end of the name.
pub const AM32_READ: u8 = 0x11;
/// Largest read the client makes.
pub const MAX_READ: usize = SILABS_BLOCK as usize;

/// Where an ESC's settings block is and how much of it E14 reads.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SettingsBlock {
    /// Flash address of the block.
    pub address: u16,
    /// Bytes read from its start (never more than `block_len`).
    pub read_len: u8,
    /// Size of the block for this class.
    pub block_len: u16,
}

/// The settings block of a signature, or `None` when E14 does not read
/// this class (Atmel, ARM parts other than 32K and 64K, unknown).
#[must_use]
pub const fn settings_block(signature: u16) -> Option<SettingsBlock> {
    match DeviceClass::of(signature) {
        DeviceClass::SiLabs => Some(SettingsBlock {
            address: if signature == 0xE8B5 { 0x3000 } else { 0x1A00 },
            #[allow(clippy::cast_possible_truncation, reason = "0x70")]
            read_len: SILABS_BLOCK as u8,
            block_len: SILABS_BLOCK,
        }),
        DeviceClass::Arm => {
            let address = match signature >> 8 {
                0x1F => 0x7C00,
                0x35 => 0xF800,
                _ => return None,
            };
            Some(SettingsBlock {
                address,
                read_len: AM32_READ,
                block_len: AM32_BLOCK,
            })
        }
        DeviceClass::Atmel | DeviceClass::Unknown => None,
    }
}

/// Firmware family.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Family {
    /// BLHeli_S (SiLabs, blank name).
    BlheliS,
    /// Bluejay (SiLabs, name `Bluejay...` or layout above 200).
    Bluejay,
    /// Another SiLabs firmware that writes a name (JESC, BLHeli_M, ...).
    OtherSilabs,
    /// SiLabs bootloader, settings block erased (no firmware).
    NoFirmware,
    /// AM32 (ARM).
    Am32,
    /// ARM, not AM32 or not readable (BLHeli_32 cannot be identified).
    UnknownArm,
    /// Atmel (BLHeli), settings not read.
    Atmel,
    /// A signature of no known class, or settings not read.
    Unknown,
}

/// An ESC that answered.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Identity {
    /// Bootloader signature.
    pub signature: u16,
    /// Bootloader version from the connect reply.
    pub boot_version: u8,
    /// Device class.
    pub class: DeviceClass,
    /// Firmware family.
    pub family: Family,
    /// Firmware main revision (AM32: major).
    pub main: u8,
    /// Firmware sub revision (AM32: minor).
    pub sub: u8,
    /// Settings layout revision.
    pub layout_rev: u8,
    /// Layout tag (SiLabs, e.g. `#A_H_30#`); blank otherwise.
    pub layout: Tag,
    /// MCU tag (SiLabs, e.g. `#BLHELI$EFM8B21#`); blank otherwise.
    pub mcu: Tag,
    /// Name (Bluejay, AM32); blank on BLHeli_S.
    pub name: Tag,
}

/// The result of one ESC's session.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Outcome {
    /// Nothing came back (unpowered ESC, not in its bootloader).
    NoAnswer,
    /// Bytes came back but never a valid reply; the signature when the
    /// connect worked and the settings read did not.
    BadAnswer(Option<u16>),
    /// Identified.
    Found(Identity),
    /// The session was ended early (USB link lost, time limit).
    Aborted,
}

const BLANK: Tag = [b' '; 16];

fn tag(b: &[u8], at: usize, len: usize) -> Tag {
    let mut t = BLANK;
    if let Some(src) = b.get(at..at + len) {
        for (d, &s) in t.iter_mut().zip(src) {
            *d = s;
        }
    }
    t
}

/// The printable text of a tag: up to the first byte that is not ASCII
/// text, without surrounding spaces and `#`.
#[must_use]
pub fn tag_text(t: &Tag) -> &str {
    let end = t
        .iter()
        .position(|&c| !(0x20..0x7F).contains(&c))
        .unwrap_or(t.len());
    let s = core::str::from_utf8(t.get(..end).unwrap_or(&[])).unwrap_or("");
    s.trim_matches(|c: char| c == ' ' || c == '#')
}

/// Decodes the settings block read from an ESC with `signature`
/// (`settings`: the bytes read from the block start).
#[must_use]
pub fn decode(signature: u16, boot_version: u8, settings: &[u8]) -> Identity {
    let class = DeviceClass::of(signature);
    let at = |i: usize| settings.get(i).copied().unwrap_or(0xFF);
    let mut id = Identity {
        signature,
        boot_version,
        class,
        family: match class {
            DeviceClass::Atmel => Family::Atmel,
            DeviceClass::Arm => Family::UnknownArm,
            DeviceClass::SiLabs | DeviceClass::Unknown => Family::Unknown,
        },
        main: 0,
        sub: 0,
        layout_rev: 0,
        layout: BLANK,
        mcu: BLANK,
        name: BLANK,
    };
    if settings.is_empty() {
        return id;
    }
    match class {
        DeviceClass::SiLabs => {
            id.main = at(0);
            id.sub = at(1);
            id.layout_rev = at(2);
            id.layout = tag(settings, 0x40, 16);
            id.mcu = tag(settings, 0x50, 16);
            id.name = tag(settings, 0x60, 16);
            let name = tag_text(&id.name);
            id.family = if id.main == 0xFF && id.sub == 0xFF && id.layout_rev == 0xFF {
                Family::NoFirmware
            } else if name.starts_with("Bluejay") || id.layout_rev > 200 {
                Family::Bluejay
            } else if name.is_empty() {
                // As esc-configurator: a SiLabs ESC without a name is BLHeli_S.
                Family::BlheliS
            } else {
                Family::OtherSilabs
            };
        }
        DeviceClass::Arm => {
            id.layout_rev = at(1);
            id.main = at(3);
            id.sub = at(4);
            id.name = tag(settings, 5, 12);
            let erased = settings.iter().all(|&b| b == 0xFF);
            if !erased && id.layout_rev != 0xFF && id.layout_rev != 0 {
                id.family = Family::Am32;
            }
        }
        DeviceClass::Atmel | DeviceClass::Unknown => {}
    }
    id
}

/// The MCU's name from its signature, if known.
#[must_use]
pub const fn mcu_name(signature: u16) -> Option<&'static str> {
    match signature {
        0xE8B1 => Some("EFM8BB10"),
        0xE8B2 => Some("EFM8BB21"),
        0xE8B5 => Some("EFM8BB51"),
        0x1F06 => Some("F051"),
        0x3506 => Some("ARM64K"),
        _ => None,
    }
}

/// Longest status line (MAVLink STATUSTEXT).
pub const LINE: usize = 50;

/// A 50-byte line buffer that drops what does not fit.
pub struct Line {
    buf: [u8; LINE],
    len: usize,
}

impl Line {
    /// Empty line.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            buf: [0; LINE],
            len: 0,
        }
    }

    /// The text.
    #[must_use]
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(self.buf.get(..self.len).unwrap_or(&[])).unwrap_or("")
    }

    /// The bytes, zero-padded to 50 (a STATUSTEXT payload).
    #[must_use]
    pub const fn padded(&self) -> [u8; LINE] {
        self.buf
    }
}

impl Default for Line {
    fn default() -> Self {
        Self::new()
    }
}

impl core::fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &c in s.as_bytes() {
            if let Some(d) = self.buf.get_mut(self.len) {
                *d = c;
                self.len += 1;
            }
        }
        Ok(())
    }
}

/// The one-line report for output `index` (1-based), at most 50
/// characters: `ESC1 Bluejay 0.21 L208 EFM8BB21 A_H_30`,
/// `ESC2 no answer`, `ESC3 bad answer`.
#[must_use]
pub fn line(index: u8, o: &Outcome) -> Line {
    let mut l = Line::new();
    let _ = write!(l, "ESC{index} ");
    let _ = match o {
        Outcome::NoAnswer => write!(l, "no answer"),
        Outcome::Aborted => write!(l, "not asked (session ended)"),
        Outcome::BadAnswer(None) => write!(l, "bad answer"),
        Outcome::BadAnswer(Some(s)) => match mcu_name(*s) {
            Some(m) => write!(l, "bad answer, {m} settings unreadable"),
            None => write!(l, "bad answer, sig {s:04X} settings unreadable"),
        },
        Outcome::Found(id) => write_identity(&mut l, id),
    };
    l
}

fn write_mcu(l: &mut Line, id: &Identity) -> core::fmt::Result {
    match mcu_name(id.signature) {
        Some(m) => write!(l, " {m}"),
        None => write!(l, " sig {:04X}", id.signature),
    }
}

fn write_identity(l: &mut Line, id: &Identity) -> core::fmt::Result {
    let ver = |l: &mut Line| write!(l, " {}.{} L{}", id.main, id.sub, id.layout_rev);
    match id.family {
        Family::Bluejay | Family::BlheliS | Family::OtherSilabs => {
            match id.family {
                Family::Bluejay => write!(l, "Bluejay")?,
                Family::BlheliS => write!(l, "BLHeli_S")?,
                _ => write!(l, "{}", tag_text(&id.name))?,
            }
            ver(l)?;
            write_mcu(l, id)?;
            let layout = tag_text(&id.layout);
            if !layout.is_empty() {
                write!(l, " {layout}")?;
            }
            Ok(())
        }
        Family::Am32 => {
            write!(l, "AM32")?;
            ver(l)?;
            write_mcu(l, id)?;
            let name = tag_text(&id.name);
            if !name.is_empty() {
                write!(l, " {name}")?;
            }
            Ok(())
        }
        Family::NoFirmware => {
            write!(l, "no firmware (bootloader only)")?;
            write_mcu(l, id)
        }
        Family::UnknownArm => write!(l, "ARM, firmware unknown sig {:04X}", id.signature),
        Family::Atmel => write!(l, "Atmel BLHeli sig {:04X} (not read)", id.signature),
        Family::Unknown => write!(l, "unknown ESC sig {:04X}", id.signature),
    }
}
