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

fn word_at(b: &[u8], at: usize) -> Option<u32> {
    let w = b.get(at..at.checked_add(4)?)?;
    Some(u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
}

/// The word `from_end` bytes before the end of `b`.
fn word_from_end(b: &[u8], from_end: usize) -> Option<u32> {
    word_at(b, b.len().checked_sub(from_end)?)
}

/// Start of a format-2 trailer in a slot of `len` bytes (also where an
/// old single-slot store's bytes are clipped for the fingerprint).
const fn trailer_at(len: usize) -> Option<usize> {
    len.checked_sub(TRAILER_LEN)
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

/// CRC over the payload and the trailer words that describe it.
fn trailer_crc(payload: &[u8], described: &[u32; 7], seq: u32, version: u32) -> u32 {
    let mut c = crc32_update(0xFFFF_FFFF, payload);
    for w in described {
        c = crc32_update(c, &w.to_le_bytes());
    }
    c = crc32_update(c, &seq.to_le_bytes());
    !crc32_update(c, &version.to_le_bytes())
}

/// The slot holds our open mark at a place a save of ours puts it: format
/// 2's (-16) or format 3's for any supported unit.
fn open_marked(b: &[u8]) -> bool {
    let v3 = UNITS
        .iter()
        .filter_map(|&u| trailer_len(u))
        .any(|t| word_from_end(b, t) == Some(OPEN_MARK));
    v3 || word_from_end(b, TRAILER_LEN - T_OPEN) == Some(OPEN_MARK)
}

/// Whether `slot` holds a save of ours that did not complete (our open
/// mark without the commit): for a status line that reads the slot's
/// bytes itself (the FRAM's).
#[must_use]
pub fn cut_save(slot: &[u8]) -> bool {
    matches!(classify(Some(slot)), Kind::Open)
}

fn classify(b: Option<&[u8]>) -> Kind {
    let Some(b) = b else {
        return Kind::Open;
    };
    if word_from_end(b, E_MAGIC) != Some(SLOT_MAGIC) {
        return if open_marked(b) {
            Kind::Open
        } else {
            Kind::Other
        };
    }
    let (Some(version), Some(seq)) = (word_from_end(b, E_VERSION), word_from_end(b, E_SEQ)) else {
        return Kind::Other;
    };
    let trailer = match version {
        FORMAT_VERSION => valid_v3(b, seq),
        FORMAT_V2 => valid_v2(b, seq),
        _ => return Kind::Unknown { version, seq },
    };
    trailer.map_or(Kind::Open, Kind::Valid)
}

/// The records described by `d` (payload length, then two regions),
/// checked against the room before the trailer, `before`.
fn described_records(d: &[u32; 7], before: usize) -> Option<(usize, Layout)> {
    let n = usize::try_from(d[0]).ok()?;
    if n > before || !n.is_multiple_of(4) {
        return None;
    }
    let records = [Region::new(d[1], d[2]), Region::new(d[3], d[4])];
    if records.iter().any(|r| r.end().is_none_or(|e| e > n)) {
        return None;
    }
    Some((n, records))
}

/// The trailer of a format-3 slot, checked.
fn valid_v3(b: &[u8], seq: u32) -> Option<Trailer> {
    let tlen = usize::try_from(word_from_end(b, E_TLEN)?).ok()?;
    let unit = UNITS.into_iter().find(|&u| trailer_len(u) == Some(tlen))?;
    if !b.len().is_multiple_of(unit) {
        return None;
    }
    let before = b.len().checked_sub(tlen)?;
    let mut d = [0u32; 7];
    for (k, x) in d.iter_mut().enumerate() {
        *x = word_from_end(b, E_LEN - 4 * k)?;
    }
    let (n, records) = described_records(&d, before)?;
    let crc = word_from_end(b, E_CRC)?;
    (trailer_crc(b.get(..n)?, &d, seq, FORMAT_VERSION) == crc).then_some(Trailer {
        seq,
        records,
        slot0_fp: d[5],
    })
}

/// The trailer of a format-2 slot, checked.
fn valid_v2(b: &[u8], seq: u32) -> Option<Trailer> {
    let t = trailer_at(b.len())?;
    let mut d = [0u32; 7];
    for (k, x) in d.iter_mut().enumerate() {
        *x = word_at(b, t + 4 * k)?;
    }
    if usize::try_from(d[T_TLEN / 4]).ok()? != TRAILER_LEN {
        return None;
    }
    let (n, records) = described_records(&d, t)?;
    let crc = word_at(b, t + T_CRC)?;
    (trailer_crc(b.get(..n)?, &d, seq, FORMAT_V2) == crc).then_some(Trailer {
        seq,
        records,
        slot0_fp: d[T_FP / 4],
    })
}

/// Slot 0's fingerprint: FNV-1a (32-bit) of the old layout's bytes
/// (clipped to the part of the slot before a 48-byte trailer). Only older
/// firmware changes these bytes without writing a trailer.
///
/// Not a CRC-32: the records end in their own CRC-32, and a CRC over a
/// message followed by its CRC is the same constant for every message of
/// that length, so a CRC fingerprint would not tell two tables apart.
fn fingerprint(slot0: &[u8], legacy: &Layout) -> u32 {
    let end = legacy.iter().filter_map(|r| r.end()).max().unwrap_or(0);
    let end = end.min(trailer_at(slot0.len()).unwrap_or(0));
    slot0
        .get(..end)
        .unwrap_or(&[])
        .iter()
        .fold(0x811C_9DC5, |h, &b| {
            (h ^ u32::from(b)).wrapping_mul(0x0100_0193)
        })
}

/// The core record (record 0) of `records` decodes in `slot`.
fn core_ok(slot: &[u8], records: &Layout) -> bool {
    image_len(records[0].bytes(slot)).is_ok()
}

/// An erased slot (one too short for a trailer is not).
fn erased_slot(b: &[u8]) -> bool {
    b.len() >= TRAILER_LEN && erased(b)
}

fn erased(b: &[u8]) -> bool {
    b.iter().all(|&x| x == 0xFF)
}

/// `a` is newer than `b` (serial-number order: a wrap does not matter).
const fn newer(a: u32, b: u32) -> bool {
    a != b && a.wrapping_sub(b) < 0x8000_0000
}

/// The sequence numbers of both slots that carry one (valid or unknown).
fn seqs(k: &[Kind; 2]) -> [Option<u32>; 2] {
    k.map(|k| match k {
        Kind::Valid(t) => Some(t.seq),
        Kind::Unknown { seq, .. } => Some(seq),
        Kind::Open | Kind::Other => None,
    })
}

/// Both slots' bytes (empty for one the medium cannot read) and kinds.
fn survey<F: Flash + ?Sized>(flash: &F) -> ([&[u8]; 2], [Kind; 2]) {
    let r = [flash.read(0), flash.read(1)];
    (r.map(|s| s.unwrap_or(&[])), r.map(classify))
}

/// The slot to read at boot (see the module text). `legacy` is where an
/// old single-slot store keeps its records in slot 0 ([`F15G_LAYOUT`] on
/// a board).
#[must_use]
pub fn select<F: Flash + ?Sized>(flash: &F, legacy: Layout) -> Selection {
    let (b, k) = survey(flash);
    select_from(&b, &k, legacy)
}

fn select_from(b: &[&[u8]; 2], k: &[Kind; 2], legacy: Layout) -> Selection {
    // Valid slots, newest first (slot 0 on a tie).
    let valid = |s: usize| match k[s] {
        Kind::Valid(t) => Some((s, t)),
        _ => None,
    };
    let mut order = [valid(0), valid(1)];
    if let [Some((_, a)), Some((_, c))] = order
        && newer(c.seq, a.seq)
    {
        order.swap(0, 1);
    }
    if order[0].is_none() {
        order.swap(0, 1);
    }
    let legacy_ok = matches!(k[0], Kind::Other) && image_len(legacy[0].bytes(b[0])).is_ok();
    let legacy_first =
        legacy_ok && order[0].is_none_or(|(_, t)| fingerprint(b[0], &legacy) != t.slot0_fp);

    let mut fell_back = false;
    let mut found = None;
    if legacy_first {
        found = Some((0, 0, Format::Legacy, legacy));
    } else {
        for (s, t) in order.iter().flatten() {
            if core_ok(b[*s], &t.records) {
                found = Some((*s, t.seq, Format::Slot, t.records));
                break;
            }
            fell_back = true;
        }
        if found.is_none() && legacy_ok {
            found = Some((0, 0, Format::Legacy, legacy));
        }
    }
    let (slot, seq, format, records) = found.unwrap_or_else(|| match order[0] {
        // A valid trailer whose record does not decode: read it, so the
        // boot reports a corrupt store.
        Some((s, t)) => (s, t.seq, Format::Nothing, t.records),
        None => (0, 0, Format::Nothing, legacy),
    });
    let other = 1 - slot;
    let other_incomplete = match format {
        _ if matches!(k[other], Kind::Open) => true,
        Format::Slot => {
            matches!(k[other], Kind::Other) && !erased_slot(b[other]) && !(other == 0 && legacy_ok)
        }
        Format::Legacy | Format::Nothing => false,
    };
    let newer_format = (0..2).find_map(|s| match k[s] {
        Kind::Unknown { version, seq: u } if format != Format::Slot || newer(u, seq) => {
            Some(version)
        }
        _ => None,
    });
    Selection {
        slot,
        seq,
        format,
        records,
        other_incomplete,
        after_downgrade: format == Format::Legacy && order[0].is_some() && legacy_first,
        fell_back,
        newer_format,
    }
}

/// The slot the next save writes: the one not current; slot 1 after an
/// old single-slot store; with nothing valid, slot 0 unless only slot 0
/// holds a newer format.
fn target_of(k: &[Kind; 2], current: &Selection) -> usize {
    let unknown = |s: usize| matches!(k[s], Kind::Unknown { .. });
    match current.format {
        Format::Slot => 1 - current.slot,
        Format::Legacy => 1,
        Format::Nothing => usize::from(unknown(0) && !unknown(1)),
    }
}

/// Erases the slot the next save will write, so that the save only
/// programs (ADR-0050: run in the background on a medium whose erase does
/// not stall the control loop). Returns the slot erased, `None` when
/// nothing was: the slot already reads erased, or it holds something only
/// the operator's Save may replace (a newer format, another program's
/// data, an old single-slot store), or the store is unused. Erasing an
/// older slot of ours gives up the fallback to it.
///
/// # Errors
/// The erase failed; the slot is then left for the save to erase again.
pub fn erase_spare<F: Flash + ?Sized>(
    flash: &mut F,
    legacy: Layout,
) -> Result<Option<usize>, FlashError> {
    let (b, k) = survey(flash);
    let current = select_from(&b, &k, legacy);
    let target = target_of(&k, &current);
    let ours = match k[target] {
        Kind::Valid(_) | Kind::Open => true,
        Kind::Unknown { .. } | Kind::Other => false,
    };
    if !ours || current.format == Format::Nothing {
        return Ok(None);
    }
    flash.erase(target)?;
    Ok(Some(target))
}

/// Checks the records of a save: the core record decodes, the OSD record
/// decodes or is empty, both inside the payload.
fn records_ok(payload: &[u8], records: &Layout) -> bool {
    let fits = records
        .iter()
        .all(|r| r.end().is_some_and(|e| e <= payload.len()));
    let second = records[1].bytes(payload);
    fits && core_ok(payload, records) && (erased(second) || image_len(second).is_ok())
}

/// Programs `bytes` (a whole number of units) at `at` of `slot`, unit by
/// unit in address order, leaving units that are all `0xFF` erased.
fn program_units<F: Flash + ?Sized>(
    flash: &mut F,
    slot: usize,
    at: usize,
    bytes: &[u8],
    unit: usize,
) -> Result<(), FlashError> {
    let mut buf = [0xFFu8; MAX_UNIT];
    for (i, c) in bytes.chunks(unit).enumerate() {
        let u = &mut buf[..unit];
        u.fill(0xFF);
        u[..c.len()].copy_from_slice(c);
        if !erased(u) {
            flash.program(slot, at + i * unit, u)?;
        }
    }
    Ok(())
}

/// Writes `payload` (whole words, little-endian; the records at
/// `records`) into the slot that is not current, in format 3, trailer
/// last, and returns the new selection. Units that are all `0xFF` are
/// left erased. The records are checked before anything is erased; the
/// target is not erased again when it already reads erased. A slot of a
/// newer format is erased only when `deliberate` (the operator's Save).
///
/// # Errors
/// [`SaveError`]; the slot current before is then still the one
/// [`select`] picks.
pub fn save<F: Flash + ?Sized>(
    flash: &mut F,
    legacy: Layout,
    payload: &[u8],
    records: Layout,
    deliberate: bool,
) -> Result<Selection, SaveError> {
    let len = u32::try_from(payload.len()).map_err(|_| SaveError::TooLong)?;
    if !payload.len().is_multiple_of(4) {
        return Err(SaveError::TooLong);
    }
    let unit = flash.unit();
    let tlen = trailer_len(unit).ok_or(SaveError::TooLong)?;
    if !records_ok(payload, &records) {
        return Err(SaveError::BadRecord);
    }
    let (b, k) = survey(flash);
    let current = select_from(&b, &k, legacy);
    let target = target_of(&k, &current);
    if matches!(k[target], Kind::Unknown { .. }) && !deliberate {
        return Err(SaveError::NewerFormat);
    }
    let seq = match seqs(&k) {
        [Some(a), Some(c)] => (if newer(c, a) { c } else { a }).wrapping_add(1),
        [Some(a), None] | [None, Some(a)] => a.wrapping_add(1),
        [None, None] => 1,
    };
    let slot_len = flash.slot_len(target);
    let t = slot_len
        .checked_sub(tlen)
        .filter(|&t| t >= payload.len().next_multiple_of(unit) && slot_len.is_multiple_of(unit))
        .ok_or(SaveError::TooLong)?;
    // Slot 0's fingerprint after this save: unchanged when slot 1 is the
    // target, read back after the payload when slot 0 is.
    let mut fp = fingerprint(b[0], &legacy);
    let target_erased = target_erased(flash, target, slot_len);

    if !target_erased {
        flash.erase(target)?;
    }
    let mut open = [0xFFu8; MAX_UNIT];
    open[..4].copy_from_slice(&OPEN_MARK.to_le_bytes());
    flash.program(target, t, &open[..unit])?;
    program_units(flash, target, 0, payload, unit)?;
    if target == 0 {
        fp = fingerprint(flash.read(0).unwrap_or(&[]), &legacy);
    }
    let r = records;
    let described = [
        len,
        r[0].offset,
        r[0].room,
        r[1].offset,
        r[1].room,
        fp,
        u32::try_from(tlen).map_err(|_| SaveError::TooLong)?,
    ];
    let crc = trailer_crc(payload, &described, seq, FORMAT_VERSION);
    // The trailer's body and commit, rounded to units, as one image.
    let body = tlen - unit;
    let mut image = [0xFFu8; MAX_BODY];
    let image = &mut image[..body];
    let mut put = |from_end: usize, w: u32| {
        let at = body - from_end;
        image[at..at + 4].copy_from_slice(&w.to_le_bytes());
    };
    for (k, &w) in described.iter().enumerate() {
        put(E_LEN - 4 * k, w);
    }
    put(E_CRC, crc);
    put(E_SEQ, seq);
    put(E_VERSION, FORMAT_VERSION);
    put(E_MAGIC, SLOT_MAGIC);
    program_units(flash, target, slot_len - body, image, unit)?;
    let now = select(flash, legacy);
    if now.format == Format::Slot && now.slot == target && now.seq == seq {
        Ok(now)
    } else {
        Err(SaveError::Verify)
    }
}

/// The target reads erased over its whole length (so a save may program
/// it without erasing it first).
fn target_erased<F: Flash + ?Sized>(flash: &F, target: usize, slot_len: usize) -> bool {
    flash
        .read(target)
        .is_some_and(|s| s.len() == slot_len && erased_slot(s))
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

impl<const N: usize> Default for Carry<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Carry<N> {
    /// An empty buffer (nothing pending).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            magic: 0,
            flags: 0,
            records: [Region::new(0, 0); 2],
            len: 0,
            crc: 0,
            data: [0; N],
        }
    }

    fn checksum(&self) -> u32 {
        let mut c = crc32_update(0xFFFF_FFFF, &self.flags.to_le_bytes());
        for r in &self.records {
            c = crc32_update(c, &r.offset.to_le_bytes());
            c = crc32_update(c, &r.room.to_le_bytes());
        }
        c = crc32_update(c, &self.len.to_le_bytes());
        let n = usize::try_from(self.len).unwrap_or(usize::MAX).min(N);
        !crc32_update(c, self.data.get(..n).unwrap_or(&[]))
    }

    /// Fills the buffer with `blobs` (record 0, record 1) at `records`
    /// and marks it pending; the payload ends at the last record's room,
    /// rounded up to a word.
    ///
    /// # Errors
    /// [`SaveError::TooLong`]: a record longer than its room or a layout
    /// beyond `N` bytes; the buffer is then not pending.
    pub fn put(
        &mut self,
        blobs: [&[u8]; 2],
        records: Layout,
        deliberate: bool,
    ) -> Result<(), SaveError> {
        self.magic = 0;
        let end = records
            .iter()
            .map(|r| r.end())
            .try_fold(0, |m, e| e.map(|e| m.max(e)));
        let len = end
            .and_then(|e| e.checked_next_multiple_of(4))
            .filter(|&n| n <= N)
            .ok_or(SaveError::TooLong)?;
        if blobs
            .iter()
            .zip(&records)
            .any(|(b, r)| r.bytes(&self.data[..len]).len() < b.len())
        {
            return Err(SaveError::TooLong);
        }
        self.data[..len].fill(0xFF);
        for (b, r) in blobs.iter().zip(&records) {
            let at = usize::try_from(r.offset).unwrap_or(usize::MAX);
            if let Some(d) = self.data.get_mut(at..at.saturating_add(b.len())) {
                d.copy_from_slice(b);
            }
        }
        self.flags = if deliberate { CARRY_DELIBERATE } else { 0 };
        self.records = records;
        self.len = u32::try_from(len).map_err(|_| SaveError::TooLong)?;
        self.crc = self.checksum();
        compiler_fence(Ordering::SeqCst);
        self.magic = CARRY_MAGIC;
        Ok(())
    }

    /// As [`Self::put`], but record 0 is written in place: `encode` gets
    /// that record's room in the buffer (erased, `0xFF`) and returns the
    /// bytes it wrote, so the caller needs no copy of the image of its
    /// own. `None`, or more than the room, is [`SaveError::TooLong`]; the
    /// buffer is then not pending. Bytes of the room after the ones written
    /// are left erased, as [`Self::put`] leaves them.
    ///
    /// # Errors
    /// [`SaveError::TooLong`], as [`Self::put`], or from `encode`.
    pub fn put_encoded(
        &mut self,
        encode: impl FnOnce(&mut [u8]) -> Option<usize>,
        osd: &[u8],
        records: Layout,
        deliberate: bool,
    ) -> Result<(), SaveError> {
        self.magic = 0;
        let end = records
            .iter()
            .map(|r| r.end())
            .try_fold(0, |m, e| e.map(|e| m.max(e)));
        let len = end
            .and_then(|e| e.checked_next_multiple_of(4))
            .filter(|&n| n <= N)
            .ok_or(SaveError::TooLong)?;
        if records[1].bytes(&self.data[..len]).len() < osd.len() {
            return Err(SaveError::TooLong);
        }
        self.data[..len].fill(0xFF);
        let at = usize::try_from(records[0].offset).map_err(|_| SaveError::TooLong)?;
        let room = usize::try_from(records[0].room).map_err(|_| SaveError::TooLong)?;
        let rec = self
            .data
            .get_mut(at..at.saturating_add(room).min(len))
            .ok_or(SaveError::TooLong)?;
        let n = encode(rec)
            .filter(|&n| n <= rec.len())
            .ok_or(SaveError::TooLong)?;
        rec[n..].fill(0xFF);
        let at = usize::try_from(records[1].offset).unwrap_or(usize::MAX);
        if let Some(d) = self.data.get_mut(at..at.saturating_add(osd.len())) {
            d.copy_from_slice(osd);
        }
        self.flags = if deliberate { CARRY_DELIBERATE } else { 0 };
        self.records = records;
        self.len = u32::try_from(len).map_err(|_| SaveError::TooLong)?;
        self.crc = self.checksum();
        compiler_fence(Ordering::SeqCst);
        self.magic = CARRY_MAGIC;
        Ok(())
    }

    /// A save request is pending (it may still fail its check).
    #[must_use]
    pub fn pending(&self) -> bool {
        self.magic == CARRY_MAGIC
    }

    /// Writes a pending request into the store, after clearing the mark so
    /// that a request that fails cannot repeat on every boot. `None` when
    /// nothing was pending.
    pub fn commit<F: Flash + ?Sized>(
        &mut self,
        flash: &mut F,
        legacy: Layout,
    ) -> Option<Result<Selection, SaveError>> {
        if !self.pending() {
            return None;
        }
        self.magic = 0;
        compiler_fence(Ordering::SeqCst);
        let n = usize::try_from(self.len).ok().filter(|&n| n <= N);
        let (Some(n), true) = (n, self.crc == self.checksum()) else {
            return Some(Err(SaveError::BadCarry));
        };
        let deliberate = self.flags & CARRY_DELIBERATE != 0;
        Some(save(
            flash,
            legacy,
            &self.data[..n],
            self.records,
            deliberate,
        ))
    }
}

#[cfg(test)]
mod tests;
