// SPDX-License-Identifier: BSD-3-Clause
//! Power-safe storage of the parameter records in two flash slots
//! (ADR-0034, format revised in E1b).
//!
//! A slot is one erase unit (an F405 sector). It holds the payload, the
//! records at the places the writer chose (today exactly as the
//! single-slot store had them: the core's table at 0, the OSD settings at
//! 2048), and a [`TRAILER_LEN`]-byte trailer at the **end of the slot**,
//! so no build constant decides where a reader looks:
//!
//! | from the end | word |
//! |---|---|
//! | -48 | payload length in bytes |
//! | -44, -40 | record 0 (the core's table): offset, room |
//! | -36, -32 | record 1 (the OSD settings): offset, room |
//! | -28 | slot 0's fingerprint when this slot was committed |
//! | -24 | trailer length ([`TRAILER_LEN`]) |
//! | -20 | CRC-32 over the payload, the words -48..-24, sequence, version |
//! | -16 | open mark [`OPEN_MARK`], programmed first |
//! | -12 | sequence number |
//! | -8 | format version ([`FORMAT_VERSION`]) |
//! | -4 | magic [`SLOT_MAGIC`], programmed last: the commit |
//!
//! The last four words keep their place in every version, so a slot of a
//! format this code does not know is still recognised (and kept).
//!
//! [`save`] checks the records, then erases and writes the slot that is
//! not current, magic last, so a power cut at any point leaves the current
//! slot as it was. [`select`] takes the newest slot whose core record
//! decodes; slot 0 read as an old single-slot store ranks first when it
//! was rewritten after the newest slot (older firmware, after a
//! downgrade), last otherwise (migration).
//!
//! Everything goes through [`Flash`], so the logic is tested on the host
//! with a flash that loses power after any erase or word.

use core::sync::atomic::{Ordering, compiler_fence};

use crate::{crc32_update, image_len};

/// Trailer magic, `OXPS` in ASCII (little-endian word).
pub const SLOT_MAGIC: u32 = u32::from_le_bytes(*b"OXPS");
/// Programmed right after the erase: a save of ours was started here.
pub const OPEN_MARK: u32 = u32::from_le_bytes(*b"OPEN");
/// The slot format this code writes and reads.
pub const FORMAT_VERSION: u32 = 2;
/// Bytes of the trailer at the end of a slot.
pub const TRAILER_LEN: usize = 48;
/// [`TRAILER_LEN`] as the trailer stores it.
const TRAILER_WORD: u32 = 48;
const _: () = assert!(TRAILER_WORD as usize == TRAILER_LEN);
/// What an erased word reads.
pub const ERASED: u32 = 0xFFFF_FFFF;
/// Magic of a [`Carry`] holding a save request, `PSV2`.
pub const CARRY_MAGIC: u32 = u32::from_le_bytes(*b"PSV2");
/// [`Carry`] flag: the operator asked for this save (not the automatic one).
pub const CARRY_DELIBERATE: u32 = 1;

// Trailer word offsets from the start of the trailer.
const T_LEN: usize = 0;
const T_REC: usize = 4;
const T_FP: usize = 20;
const T_TLEN: usize = 24;
const T_CRC: usize = 28;
const T_OPEN: usize = 32;
const T_SEQ: usize = 36;
const T_VERSION: usize = 40;
const T_MAGIC: usize = 44;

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

/// The two slots of a store, as the platform's flash gives them.
pub trait Flash {
    /// The bytes of `slot` (0 or 1): the whole erase unit. Shorter than
    /// a trailer or an unknown slot: that slot is never valid.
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

/// What the records are read from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Format {
    /// A slot written by [`save`], trailer checked, core record decodes.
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
    /// without a commit, or for [`Format::Slot`] anything neither valid,
    /// erased nor an old store).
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
    /// Payload or layout larger than the slot, or not whole words.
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

/// Start of the trailer in a slot of `len` bytes.
const fn trailer_at(len: usize) -> Option<usize> {
    len.checked_sub(TRAILER_LEN)
}

/// A checked trailer of this format version.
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
    /// Our open mark and no valid commit: a save of ours did not complete.
    Open,
    /// Anything else: erased, an old store, leftovers.
    Other,
}

/// CRC over the payload and the trailer words that describe it.
fn trailer_crc(payload: &[u8], described: &[u32; 7], seq: u32) -> u32 {
    let mut c = crc32_update(0xFFFF_FFFF, payload);
    for w in described {
        c = crc32_update(c, &w.to_le_bytes());
    }
    c = crc32_update(c, &seq.to_le_bytes());
    !crc32_update(c, &FORMAT_VERSION.to_le_bytes())
}

fn classify(b: &[u8]) -> Kind {
    let Some(t) = trailer_at(b.len()) else {
        return Kind::Other;
    };
    let w = |o: usize| word_at(b, t + o);
    if w(T_MAGIC) != Some(SLOT_MAGIC) {
        return if w(T_OPEN) == Some(OPEN_MARK) {
            Kind::Open
        } else {
            Kind::Other
        };
    }
    let (Some(version), Some(seq)) = (w(T_VERSION), w(T_SEQ)) else {
        return Kind::Other;
    };
    if version != FORMAT_VERSION {
        return Kind::Unknown { version, seq };
    }
    match valid_trailer(b, t, seq) {
        Some(tr) => Kind::Valid(tr),
        None => Kind::Open,
    }
}

/// The trailer at `t` of a version-2 slot, checked.
fn valid_trailer(b: &[u8], t: usize, seq: u32) -> Option<Trailer> {
    let mut d = [0u32; 7];
    for (k, x) in d.iter_mut().enumerate() {
        *x = word_at(b, t + 4 * k)?;
    }
    if usize::try_from(d[T_TLEN / 4]).ok()? != TRAILER_LEN {
        return None;
    }
    let n = usize::try_from(d[T_LEN / 4]).ok()?;
    if n > t || !n.is_multiple_of(4) {
        return None;
    }
    let records = [
        Region::new(d[T_REC / 4], d[T_REC / 4 + 1]),
        Region::new(d[T_REC / 4 + 2], d[T_REC / 4 + 3]),
    ];
    if records.iter().any(|r| r.end().is_none_or(|e| e > n)) {
        return None;
    }
    let crc = word_at(b, t + T_CRC)?;
    (trailer_crc(b.get(..n)?, &d, seq) == crc).then_some(Trailer {
        seq,
        records,
        slot0_fp: d[T_FP / 4],
    })
}

/// Slot 0's fingerprint: FNV-1a (32-bit) of the old layout's bytes
/// (clipped to the part of the slot before the trailer). Only older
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

/// The slot to read at boot (see the module text). `legacy` is where an
/// old single-slot store keeps its records in slot 0 ([`F15G_LAYOUT`] on
/// a board).
#[must_use]
pub fn select<F: Flash + ?Sized>(flash: &F, legacy: Layout) -> Selection {
    let b = [flash.read(0), flash.read(1)];
    let k = [classify(b[0]), classify(b[1])];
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

/// Checks the records of a save: the core record decodes, the OSD record
/// decodes or is empty, both inside the payload.
fn records_ok(payload: &[u8], records: &Layout) -> bool {
    let fits = records
        .iter()
        .all(|r| r.end().is_some_and(|e| e <= payload.len()));
    let second = records[1].bytes(payload);
    fits && core_ok(payload, records) && (erased(second) || image_len(second).is_ok())
}

/// Writes `payload` (whole words, little-endian; the records at
/// `records`) into the slot that is not current, trailer last, and
/// returns the new selection. Words equal to [`ERASED`] are left erased.
/// The records are checked before anything is erased. A slot of a newer
/// format is erased only when `deliberate` (the operator's Save).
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
    if !records_ok(payload, &records) {
        return Err(SaveError::BadRecord);
    }
    let k = [classify(flash.read(0)), classify(flash.read(1))];
    let current = select_from(&[flash.read(0), flash.read(1)], &k, legacy);
    let unknown = |s: usize| matches!(k[s], Kind::Unknown { .. });
    let target = match current.format {
        Format::Slot => 1 - current.slot,
        Format::Legacy => 1,
        Format::Nothing => usize::from(unknown(0) && !unknown(1)),
    };
    if unknown(target) && !deliberate {
        return Err(SaveError::NewerFormat);
    }
    let seq = match seqs(&k) {
        [Some(a), Some(c)] => (if newer(c, a) { c } else { a }).wrapping_add(1),
        [Some(a), None] | [None, Some(a)] => a.wrapping_add(1),
        [None, None] => 1,
    };
    let slot_len = flash.read(target).len();
    let t = trailer_at(slot_len)
        .filter(|&t| t >= payload.len() && slot_len.is_multiple_of(4))
        .ok_or(SaveError::TooLong)?;
    // Slot 0's fingerprint after this save: unchanged when slot 1 is the
    // target, read back after the payload when slot 0 is.
    let mut fp = fingerprint(flash.read(0), &legacy);

    flash.erase(target)?;
    flash.program(target, t + T_OPEN, OPEN_MARK)?;
    for (i, w) in payload.chunks_exact(4).enumerate() {
        let w = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
        if w != ERASED {
            flash.program(target, 4 * i, w)?;
        }
    }
    if target == 0 {
        fp = fingerprint(flash.read(0), &legacy);
    }
    let r = records;
    let described = [
        len,
        r[0].offset,
        r[0].room,
        r[1].offset,
        r[1].room,
        fp,
        TRAILER_WORD,
    ];
    for (i, &w) in described.iter().enumerate() {
        if w != ERASED {
            flash.program(target, t + 4 * i, w)?;
        }
    }
    let crc = trailer_crc(payload, &described, seq);
    for (at, w) in [(T_CRC, crc), (T_SEQ, seq), (T_VERSION, FORMAT_VERSION)] {
        if w != ERASED {
            flash.program(target, t + at, w)?;
        }
    }
    flash.program(target, t + T_MAGIC, SLOT_MAGIC)?;
    let now = select(flash, legacy);
    if now.format == Format::Slot && now.slot == target && now.seq == seq {
        Ok(now)
    } else {
        Err(SaveError::Verify)
    }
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
