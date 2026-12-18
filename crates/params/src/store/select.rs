// SPDX-License-Identifier: BSD-3-Clause
//! Reading the slots: each one classified by its trailer, and the slot in
//! effect selected at boot.

use super::*;

pub(super) fn word_at(b: &[u8], at: usize) -> Option<u32> {
    let w = b.get(at..at.checked_add(4)?)?;
    Some(u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
}

/// The word `from_end` bytes before the end of `b`.
pub(super) fn word_from_end(b: &[u8], from_end: usize) -> Option<u32> {
    word_at(b, b.len().checked_sub(from_end)?)
}

/// Start of a format-2 trailer in a slot of `len` bytes (also where an
/// old single-slot store's bytes are clipped for the fingerprint).
const fn trailer_at(len: usize) -> Option<usize> {
    len.checked_sub(TRAILER_LEN)
}

/// CRC over the payload and the trailer words that describe it.
pub(super) fn trailer_crc(payload: &[u8], described: &[u32; 7], seq: u32, version: u32) -> u32 {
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

pub(super) fn classify(b: Option<&[u8]>) -> Kind {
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
pub(super) fn fingerprint(slot0: &[u8], legacy: &Layout) -> u32 {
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
pub(super) fn core_ok(slot: &[u8], records: &Layout) -> bool {
    image_len(records[0].bytes(slot)).is_ok()
}

/// An erased slot (one too short for a trailer is not).
pub(super) fn erased_slot(b: &[u8]) -> bool {
    b.len() >= TRAILER_LEN && erased(b)
}

pub(super) fn erased(b: &[u8]) -> bool {
    b.iter().all(|&x| x == 0xFF)
}

/// `a` is newer than `b` (serial-number order: a wrap does not matter).
pub(super) const fn newer(a: u32, b: u32) -> bool {
    a != b && a.wrapping_sub(b) < 0x8000_0000
}

/// The sequence numbers of both slots that carry one (valid or unknown).
pub(super) fn seqs(k: &[Kind; 2]) -> [Option<u32>; 2] {
    k.map(|k| match k {
        Kind::Valid(t) => Some(t.seq),
        Kind::Unknown { seq, .. } => Some(seq),
        Kind::Open | Kind::Other => None,
    })
}

/// Both slots' bytes (empty for one the medium cannot read) and kinds.
pub(super) fn survey<F: Flash + ?Sized>(flash: &F) -> ([&[u8]; 2], [Kind; 2]) {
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

pub(super) fn select_from(b: &[&[u8]; 2], k: &[Kind; 2], legacy: Layout) -> Selection {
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
