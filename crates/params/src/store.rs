// SPDX-License-Identifier: GPL-3.0-or-later
//! Power-safe storage of the parameter records in two flash slots
//! (ADR-0034).
//!
//! A slot is one erase unit (an F405 sector). It holds the payload, the
//! records exactly as the single-slot store had them (the core's table at
//! offset 0, the OSD settings after it), and a 16-byte trailer right after
//! the payload's capacity:
//!
//! | offset | word |
//! |---|---|
//! | capacity + 0 | sequence number |
//! | capacity + 4 | payload length in bytes |
//! | capacity + 8 | CRC-32 over sequence, length (little-endian) and the payload |
//! | capacity + 12 | magic `OXS1`, programmed last: the commit |
//!
//! [`save`] erases and writes the slot that is not current and programs
//! the magic last, so a power cut at any point leaves the current slot as
//! it was. [`select`] takes the valid slot with the newest sequence
//! number; with none, slot 0 read as an old single-slot store (migration:
//! its first record is a valid table and it has no trailer).
//!
//! Everything goes through [`Flash`], so the logic is tested on the host
//! with a flash that loses power after any erase or word.

use crate::{crc32_update, image_len};

/// Trailer magic, `OXS1` in ASCII (little-endian word).
pub const SLOT_MAGIC: u32 = u32::from_le_bytes(*b"OXS1");
/// Bytes of the trailer after the payload.
pub const TRAILER_LEN: usize = 16;
/// What an erased word reads.
pub const ERASED: u32 = 0xFFFF_FFFF;

/// Bytes a slot must have for a payload of `capacity` bytes.
#[must_use]
pub const fn slot_len(capacity: usize) -> usize {
    capacity + TRAILER_LEN
}

/// The two slots of a store, as the platform's flash gives them.
pub trait Flash {
    /// The bytes of `slot` (0 or 1) from its start. Shorter than
    /// [`slot_len`] or an unknown slot: that slot is never valid.
    fn read(&self, slot: usize) -> &[u8];
    /// Erases `slot`: every byte reads `0xFF` afterwards.
    ///
    /// # Errors
    /// The flash reported an error; the slot's content is undefined.
    fn erase(&mut self, slot: usize) -> Result<(), FlashError>;
    /// Programs the 32-bit `word` (little-endian) at byte `offset` of
    /// `slot`; only an erased word is ever programmed.
    ///
    /// # Errors
    /// The flash reported an error; the word's content is undefined.
    fn program(&mut self, slot: usize, offset: usize, word: u32) -> Result<(), FlashError>;
}

/// A flash operation that failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// The erase failed.
    Erase,
    /// Programming a word failed.
    Program,
}

/// What a slot holds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Format {
    /// A slot written by [`save`], trailer checked.
    Slot,
    /// Slot 0 as an old single-slot store (no trailer, a valid first record).
    Legacy,
    /// Nothing valid: slot 0's bytes as they are (erased, damaged).
    Nothing,
}

/// The slot the records are read from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Selection {
    /// Slot whose payload holds the records (0 when nothing is valid).
    pub slot: usize,
    /// Its sequence number (0 for [`Format::Legacy`] and [`Format::Nothing`]).
    pub seq: u32,
    /// What was found.
    pub format: Format,
    /// The other slot is neither valid, nor erased, nor an old store: a
    /// save into it did not complete (only reported for [`Format::Slot`]).
    pub other_incomplete: bool,
}

/// Why [`save`] did not make a new slot current. In every case the slot
/// that was current before is untouched.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SaveError {
    /// Payload longer than the capacity, or a capacity that is not whole words.
    TooLong,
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

fn word_at(b: &[u8], at: usize) -> Option<u32> {
    let w = b.get(at..at.checked_add(4)?)?;
    Some(u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
}

fn trailer_crc(seq: u32, len: u32, payload: impl Iterator<Item = u32>) -> u32 {
    let mut c = crc32_update(0xFFFF_FFFF, &seq.to_le_bytes());
    c = crc32_update(c, &len.to_le_bytes());
    for w in payload {
        c = crc32_update(c, &w.to_le_bytes());
    }
    !c
}

/// The sequence number of a slot with a valid trailer.
fn valid_seq(b: &[u8], capacity: usize) -> Option<u32> {
    if word_at(b, capacity + 12)? != SLOT_MAGIC {
        return None;
    }
    let seq = word_at(b, capacity)?;
    let len = word_at(b, capacity + 4)?;
    let crc = word_at(b, capacity + 8)?;
    let n = usize::try_from(len).ok()?;
    if n > capacity || !n.is_multiple_of(4) {
        return None;
    }
    let payload = b.get(..n)?;
    let words = payload
        .chunks_exact(4)
        .map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
    (trailer_crc(seq, len, words) == crc).then_some(seq)
}

/// Whether slot bytes are an old single-slot store: a valid first record.
fn legacy(b: &[u8], capacity: usize) -> bool {
    b.get(..capacity).is_some_and(|p| image_len(p).is_ok())
}

fn erased(b: &[u8], capacity: usize) -> bool {
    b.get(..slot_len(capacity))
        .is_some_and(|s| s.iter().all(|&x| x == 0xFF))
}

/// `a` is newer than `b` (serial-number order: a wrap does not matter).
const fn newer(a: u32, b: u32) -> bool {
    a != b && a.wrapping_sub(b) < 0x8000_0000
}

/// The slot to read at boot (see the module text). `capacity` is the
/// payload's size in bytes.
#[must_use]
pub fn select<F: Flash + ?Sized>(flash: &F, capacity: usize) -> Selection {
    let mut best: Option<(usize, u32)> = None;
    for slot in 0..2 {
        if let Some(seq) = valid_seq(flash.read(slot), capacity) {
            best = match best {
                Some((_, b)) if !newer(seq, b) => best,
                _ => Some((slot, seq)),
            };
        }
    }
    if let Some((slot, seq)) = best {
        let other = flash.read(1 - slot);
        let other_incomplete = valid_seq(other, capacity).is_none()
            && !erased(other, capacity)
            && !(slot == 1 && legacy(other, capacity));
        return Selection {
            slot,
            seq,
            format: Format::Slot,
            other_incomplete,
        };
    }
    let format = if legacy(flash.read(0), capacity) {
        Format::Legacy
    } else {
        Format::Nothing
    };
    Selection {
        slot: 0,
        seq: 0,
        format,
        other_incomplete: false,
    }
}

/// Writes `payload` (whole words, little-endian, at most `capacity` bytes)
/// into the slot that is not current, trailer last, and returns the new
/// selection. Words equal to [`ERASED`] are left erased.
///
/// # Errors
/// [`SaveError`]; the slot current before is then still the one
/// [`select`] picks.
pub fn save<F: Flash + ?Sized>(
    flash: &mut F,
    capacity: usize,
    payload: &[u32],
) -> Result<Selection, SaveError> {
    let n = payload.len().checked_mul(4).ok_or(SaveError::TooLong)?;
    let len = u32::try_from(n).map_err(|_| SaveError::TooLong)?;
    if n > capacity || !capacity.is_multiple_of(4) {
        return Err(SaveError::TooLong);
    }
    let current = select(flash, capacity);
    let (target, seq) = match current.format {
        Format::Slot => (1 - current.slot, current.seq.wrapping_add(1)),
        Format::Legacy => (1, 1),
        Format::Nothing => (0, 1),
    };
    flash.erase(target)?;
    for (i, &w) in payload.iter().enumerate() {
        if w != ERASED {
            flash.program(target, 4 * i, w)?;
        }
    }
    let crc = trailer_crc(seq, len, payload.iter().copied());
    flash.program(target, capacity, seq)?;
    flash.program(target, capacity + 4, len)?;
    flash.program(target, capacity + 8, crc)?;
    flash.program(target, capacity + 12, SLOT_MAGIC)?;
    let now = select(flash, capacity);
    if now.format == Format::Slot && now.slot == target && now.seq == seq {
        Ok(now)
    } else {
        Err(SaveError::Verify)
    }
}

#[cfg(test)]
mod tests;
