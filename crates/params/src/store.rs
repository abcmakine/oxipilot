// SPDX-License-Identifier: BSD-3-Clause
//! Power-safe storage of the parameter records in two slots of any
//! medium (ADR-0034; format 3 and the program unit, ADR-0050).
//!
//! A slot is one erase unit of the medium (an F405 sector, an H7 sector,
//! a part of an FRAM). The medium programs in units of `U` bytes
//! ([`Flash::unit`]: 4 on the F405 and an FRAM, 32 on the H7, whose flash
//! word carries an ECC); a unit is programmed once between erases. A slot
//! holds the payload (the records at the places the writer chose: the
//! core's table, then the OSD settings) and a trailer at the **end of the
//! slot**, so no build constant decides where a reader looks.
//!
//! **Format 3** (the only one written). Words at fixed places from the
//! slot's end:
//!
//! | from the end | word |
//! |---|---|
//! | -44 | payload length in bytes |
//! | -40, -36 | record 0 (the core's table): offset, room |
//! | -32, -28 | record 1 (the OSD settings): offset, room |
//! | -24 | slot 0's fingerprint when this slot was committed |
//! | -20 | trailer length ([`trailer_len`] of the unit) |
//! | -16 | CRC-32 over the payload, the words -44..-20, sequence, version |
//! | -12 | sequence number |
//! | -8 | format version ([`FORMAT_VERSION`]) |
//! | -4 | magic [`SLOT_MAGIC`]: the commit |
//!
//! These 44 bytes are rounded up to whole units (the rest left `0xFF`);
//! below them, in a unit of its own, the open mark [`OPEN_MARK`] at
//! -(trailer length). The trailer is 48 B with a 4-byte unit (as format
//! 2, so a slot's size does not change) and 96 B with a 32-byte one. The
//! last unit is the commit: it holds the magic, and with a unit of 16 or
//! more the CRC, sequence and version too.
//!
//! **Format 2** (written before ADR-0050, read only): the same words with
//! the open mark at -16 and the body one word lower (-48 payload length
//! .. -24 trailer length, -20 CRC). The sequence, version and magic keep
//! their places in every format, so a slot of a version this code does
//! not know is still recognised (and kept). A stored format-2 slot loads;
//! the next save writes the other slot in format 3.
//!
//! [`save`] checks the records, then erases the slot that is not current
//! (unless it already reads erased: [`erase_spare`] may have done it in
//! the background) and programs it unit by unit in address order: the
//! open mark, the payload, the trailer, the commit last. A power cut at
//! any point leaves the current slot as it was. [`select`] takes the
//! newest slot whose core record decodes; slot 0 read as an old
//! single-slot store ranks first when it was rewritten after the newest
//! slot (older firmware, after a downgrade), last otherwise (migration).
//! A slot the medium cannot read (a unit torn by a power cut whose ECC
//! does not check) is an invalid slot, never a fault.
//!
//! Everything goes through [`Flash`], so the logic is tested on the host
//! with a medium that loses power after any erase or unit.

use core::sync::atomic::{Ordering, compiler_fence};

use crate::{crc32_update, image_len};

mod carry;
mod save;
mod select;

pub use save::{erase_spare, save};
#[cfg(test)]
use select::{classify, word_at, word_from_end};
use select::{
    core_ok, erased, erased_slot, fingerprint, newer, select_from, seqs, survey, trailer_crc,
};
pub use select::{cut_save, select};

/// Trailer magic, `OXPS` in ASCII (little-endian word).
pub const SLOT_MAGIC: u32 = u32::from_le_bytes(*b"OXPS");
/// Programmed right after the erase: a save of ours was started here.
pub const OPEN_MARK: u32 = u32::from_le_bytes(*b"OPEN");
/// The slot format this code writes.
pub const FORMAT_VERSION: u32 = 3;
/// The slot format written before ADR-0050: read, never written.
pub const FORMAT_V2: u32 = 2;
/// Bytes of the trailer with a 4-byte unit, and of every format-2
/// trailer: the least a slot needs beside its payload.
pub const TRAILER_LEN: usize = 48;
/// The largest program unit the store supports (the H7's flash word).
pub const MAX_UNIT: usize = 32;
/// What an erased word reads.
pub const ERASED: u32 = 0xFFFF_FFFF;
/// Magic of a [`Carry`] holding a save request, `PSV2`.
pub const CARRY_MAGIC: u32 = u32::from_le_bytes(*b"PSV2");
/// [`Carry`] flag: the operator asked for this save (not the automatic one).
pub const CARRY_DELIBERATE: u32 = 1;

/// The program units the store supports.
const UNITS: [usize; 4] = [4, 8, 16, 32];
/// Bytes of format 3's trailer words, before rounding to units.
const TAIL: usize = 44;
/// The body rounded to the largest unit: the trailer image's buffer.
const MAX_BODY: usize = TAIL.next_multiple_of(MAX_UNIT);

// Format 3: word offsets from the slot's end.
const E_LEN: usize = 44;
const E_CRC: usize = 16;
const E_TLEN: usize = 20;
const E_SEQ: usize = 12;
const E_VERSION: usize = 8;
const E_MAGIC: usize = 4;

// Format 2: word offsets from the start of its 48-byte trailer (the
// payload length at 0, the two regions from 4).
const T_FP: usize = 20;
const T_TLEN: usize = 24;
const T_CRC: usize = 28;
const T_OPEN: usize = 32;

/// Bytes of format 3's trailer with program unit `unit`; `None` for a
/// unit the store does not support (not a power of two from 4 to
/// [`MAX_UNIT`]).
#[must_use]
pub const fn trailer_len(unit: usize) -> Option<usize> {
    if unit.is_power_of_two() && unit >= 4 && unit <= MAX_UNIT {
        Some(TAIL.next_multiple_of(unit) + unit)
    } else {
        None
    }
}

/// Where a record lies in a slot's payload.
#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Region {
    /// Byte offset from the slot's start.
    pub offset: u32,
    /// Bytes kept for the record (it may be shorter; the rest is erased).
    pub room: u32,
}

impl Region {
    /// A region of `room` bytes at `offset`.
    #[must_use]
    pub const fn new(offset: u32, room: u32) -> Self {
        Self { offset, room }
    }

    /// One past its last byte, `None` on overflow.
    fn end(self) -> Option<usize> {
        usize::try_from(self.offset)
            .ok()?
            .checked_add(usize::try_from(self.room).ok()?)
    }

    /// Its bytes in `slot`; empty when it does not fit.
    #[must_use]
    pub fn bytes(self, slot: &[u8]) -> &[u8] {
        let (Ok(at), Some(end)) = (usize::try_from(self.offset), self.end()) else {
            return &[];
        };
        slot.get(at..end).unwrap_or(&[])
    }
}

/// The records of a slot: the core's table, then the OSD settings.
pub type Layout = [Region; 2];

/// Where the single-slot store of F15g kept its records in slot 0: the
/// core's table at 0 (2048 B), the OSD settings at 2048 (512 B). Fixed
/// forever: it is how an old store, or one written by older firmware
/// after a downgrade, is read.
pub const F15G_LAYOUT: Layout = [Region::new(0, 2048), Region::new(2048, 512)];

/// The two slots of a store, as the platform's medium gives them.
pub trait Flash {
    /// The program unit in bytes: a power of two from 4 to [`MAX_UNIT`]
    /// (the MCU table's `program_bytes` for internal flash, 4 for an
    /// FRAM). Another value makes every save fail (`TooLong`).
    fn unit(&self) -> usize;
    /// Bytes of `slot` (0 or 1), the whole erase unit, readable or not; 0
    /// for an unknown slot.
    fn slot_len(&self, slot: usize) -> usize;
    /// The bytes of `slot`; `None` when the medium cannot read all of it
    /// (a unit torn by a power cut whose ECC does not check). A slot
    /// shorter than a trailer, or an unknown slot (empty), is never
    /// valid.
    fn read(&self, slot: usize) -> Option<&[u8]>;
    /// Erases `slot`: every byte reads `0xFF` afterwards.
    ///
    /// # Errors
    /// The medium reported an error; the slot's content is undefined.
    fn erase(&mut self, slot: usize) -> Result<(), FlashError>;
    /// Programs one unit, `data` ([`Self::unit`] bytes), at byte `offset`
    /// of `slot`, a multiple of the unit; only an erased unit is ever
    /// programmed.
    ///
    /// # Errors
    /// The medium reported an error; the unit's content is undefined.
    fn program(&mut self, slot: usize, offset: usize, data: &[u8]) -> Result<(), FlashError>;
}

/// A medium operation that failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// The erase failed.
    Erase,
    /// Programming a unit failed.
    Program,
}

/// What the records are read from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Format {
    /// A slot written by [`save`] (format 3) or by the firmware before
    /// it (format 2), trailer checked, core record decodes.
    Slot,
    /// Slot 0 as an old single-slot store (no trailer, a valid core
    /// record, [`F15G_LAYOUT`] or the layout given to [`select`]).
    Legacy,
    /// Nothing that decodes: the newest slot with a broken record, or
    /// slot 0's bytes as they are (erased, damaged).
    Nothing,
}

/// The slot the records are read from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Selection {
    /// Slot whose payload holds the records.
    pub slot: usize,
    /// Its sequence number (0 for [`Format::Legacy`] and an empty store).
    pub seq: u32,
    /// What was found.
    pub format: Format,
    /// Where the records are in that slot.
    pub records: Layout,
    /// The other slot holds a save that did not complete (our open mark
    /// without a commit, a slot the medium cannot read, or for
    /// [`Format::Slot`] anything neither valid, erased nor an old store).
    pub other_incomplete: bool,
    /// [`Format::Legacy`] chosen over a valid slot: slot 0 was rewritten
    /// after that slot was committed, by firmware that writes the old
    /// format (a Save after a downgrade).
    pub after_downgrade: bool,
    /// A newer slot was passed over because its core record does not
    /// decode.
    pub fell_back: bool,
    /// A slot in a format version this code does not read, newer than
    /// what was selected: its version. It is kept (see [`save`]).
    pub newer_format: Option<u32>,
}

/// Why [`save`] did not make a new slot current. In every case the slot
/// that was current before is untouched.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SaveError {
    /// Payload or layout larger than the slot, not whole words, or a
    /// program unit the store does not support.
    TooLong,
    /// The core record does not decode, or the OSD record neither decodes
    /// nor is empty: nothing was erased.
    BadRecord,
    /// The carry-over buffer does not check: nothing was erased.
    BadCarry,
    /// The target slot holds a newer format and the save is automatic:
    /// nothing was erased.
    NewerFormat,
    /// The erase of the target slot failed.
    Erase,
    /// Programming the target slot failed.
    Program,
    /// Written, but the slot does not read back as the newest valid one.
    Verify,
}

impl From<FlashError> for SaveError {
    fn from(e: FlashError) -> Self {
        match e {
            FlashError::Erase => Self::Erase,
            FlashError::Program => Self::Program,
        }
    }
}

/// A checked trailer.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Trailer {
    seq: u32,
    records: Layout,
    slot0_fp: u32,
}

/// What a slot holds, as far as its trailer tells.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    Valid(Trailer),
    /// Committed by a format version this code does not read.
    Unknown {
        version: u32,
        seq: u32,
    },
    /// Our open mark and no valid commit, or a slot the medium cannot
    /// read: a save (or an erase) of ours did not complete.
    Open,
    /// Anything else: erased, an old store, leftovers, another program's
    /// data.
    Other,
}
/// A save request that survives a reset (the platform keeps one in RAM
/// that the runtime does not zero): the payload of `N` bytes, where its
/// records lie, whether the operator asked for it, and a CRC over all of
/// it. Every bit pattern is a valid value, so whatever the RAM holds
/// after a power-up can be read; only a checked one is ever saved.
#[repr(C)]
pub struct Carry<const N: usize> {
    magic: u32,
    flags: u32,
    records: Layout,
    len: u32,
    crc: u32,
    data: [u8; N],
}

#[cfg(test)]
mod tests;
