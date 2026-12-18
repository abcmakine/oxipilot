// SPDX-License-Identifier: BSD-3-Clause
//! The save: the records checked, the spare slot erased (now or in the
//! background), then programmed unit by unit with the commit last.

use super::*;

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
