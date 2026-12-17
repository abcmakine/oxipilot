// SPDX-License-Identifier: BSD-3-Clause
//! Two-slot store behaviour, with a flash that loses power anywhere.

extern crate std;

use std::vec;
use std::vec::Vec;

use super::*;
use crate::{ParamDef, ParamSet};
use core_types::{ParamId, ParamValue};

static DEFS: [ParamDef; 2] = [
    ParamDef {
        name: "RTL_RETURN_ALT",
        default: ParamValue::F32(10.0),
        min: 2.0,
        max: 120.0,
        disarmed_only: false,
        unit: "m",
        doc: "test",
        convert: crate::Convert::Same,
    },
    ParamDef {
        name: "FS_ACTION",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "test",
        convert: crate::Convert::Same,
    },
];

/// Small enough to sweep every cut point of every starting state; the
/// real store is swept once in `every_cut_at_the_firmware_capacity`.
const CAP: usize = 192;
/// Where the second record (the OSD settings on the board) starts.
const SECOND: usize = 96;
/// A sector is larger than the payload; the trailer sits at its end.
const SECTOR: usize = 256;
/// The records as the test firmware writes them, and as the test's "old
/// single-slot store" kept them in slot 0.
const LAYOUT: Layout = [Region::new(0, 96), Region::new(96, 96)];
const LEGACY: Layout = LAYOUT;

/// How a power cut leaves the operation it interrupts.
#[derive(Clone, Copy, Debug)]
enum Tear {
    /// Not started.
    Before,
    /// Finished (the cut falls right after it).
    After,
    /// Erase: the first half of the sector erased. Program: the low 16
    /// bits programmed (the first two bytes of the word).
    A,
    /// Erase: every other word erased. Program: every other bit.
    B,
    /// Erase: random bits set over the old content. Program: the high 16
    /// bits programmed (the last two bytes).
    C,
}

const TEARS: [Tear; 5] = [Tear::Before, Tear::After, Tear::A, Tear::B, Tear::C];

/// Format 2's trailer words this file writes by hand (offsets from the
/// trailer's start; the store reads them, it no longer writes them).
const T_LEN: usize = 0;
const T_REC: usize = 4;
const T_SEQ: usize = 36;
const T_VERSION: usize = 40;
const T_MAGIC: usize = 44;

/// A medium of two slots that obeys NOR rules (programming only clears
/// bits, a unit is programmed only when erased), programs `unit` bytes at
/// a time and loses power at one chosen operation. With `ecc`, a unit
/// whose program or erase was cut does not read (as the H7's flash word
/// with a double ECC error): the whole slot then reads `None`.
#[derive(Clone)]
struct Fake {
    slots: [Vec<u8>; 2],
    unit: usize,
    ecc: bool,
    /// Units that do not read (per slot, per unit).
    torn: [Vec<bool>; 2],
    /// Operations done so far.
    ops: usize,
    /// Cut at this operation, torn this way.
    cut: Option<(usize, Tear)>,
    dead: bool,
    /// Pseudo-random state for `Tear::C`.
    rng: u32,
    erases: [usize; 2],
}

impl Fake {
    fn blank() -> Self {
        Self::sectors(SECTOR, SECTOR)
    }

    fn sectors(a: usize, b: usize) -> Self {
        Self::medium(4, false, a, b)
    }

    /// A medium of program unit `unit`, with or without ECC.
    fn medium(unit: usize, ecc: bool, a: usize, b: usize) -> Self {
        Self {
            slots: [vec![0xFF; a], vec![0xFF; b]],
            unit,
            ecc,
            torn: [vec![false; a / unit], vec![false; b / unit]],
            ops: 0,
            cut: None,
            dead: false,
            rng: 0x1234_5678,
            erases: [0; 2],
        }
    }

    /// The same flash after a power cycle: whatever is in the cells stays.
    fn reboot(&self) -> Self {
        let mut f = Self::medium(self.unit, self.ecc, 0, 0);
        f.slots = self.slots.clone();
        f.torn = self.torn.clone();
        f.erases = self.erases;
        f
    }

    fn cut_at(mut self, op: usize, tear: Tear) -> Self {
        self.cut = Some((op, tear));
        self
    }

    fn next_rand(&mut self) -> u8 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        self.rng.to_le_bytes()[0]
    }

    /// The bytes of `slot` as they are, readable or not.
    fn bytes(&self, slot: usize) -> &[u8] {
        self.slots.get(slot).map_or(&[], Vec::as_slice)
    }

    /// Programs `data` at `offset` as one operation, whatever the unit
    /// (older firmware programs words).
    fn prog(&mut self, slot: usize, offset: usize, data: &[u8]) -> Result<(), FlashError> {
        let tear = self.step().map_err(|()| FlashError::Program)?;
        let n = data.len();
        let cell = &mut self.slots[slot][offset..offset + n];
        assert!(
            cell.iter().all(|&b| b == 0xFF),
            "programmed a unit that was not erased (slot {slot}, offset {offset})"
        );
        // Bits of `data` not yet programmed when the power went: A the
        // first half programmed, B every other bit, C the second half.
        for (i, (c, &d)) in cell.iter_mut().zip(data).enumerate() {
            let pending = match tear {
                None | Some(Tear::After) => 0,
                Some(Tear::Before) => 0xFF,
                Some(Tear::A) => {
                    if i < n / 2 {
                        0
                    } else {
                        0xFF
                    }
                }
                Some(Tear::B) => 0xAA,
                Some(Tear::C) => {
                    if i < n / 2 {
                        0xFF
                    } else {
                        0
                    }
                }
            };
            *c &= d | pending;
        }
        if self.ecc && matches!(tear, Some(Tear::A | Tear::B | Tear::C)) {
            for u in offset / self.unit..(offset + n).div_ceil(self.unit) {
                self.torn[slot][u] = true;
            }
        }
        match tear {
            None => Ok(()),
            Some(_) => Err(FlashError::Program),
        }
    }

    /// Programs one 32-bit word, as older firmware does.
    fn prog_word(&mut self, slot: usize, offset: usize, w: u32) -> Result<(), FlashError> {
        self.prog(slot, offset, &w.to_le_bytes())
    }

    /// `Some(tear)` when this operation is the one cut.
    fn step(&mut self) -> Result<Option<Tear>, ()> {
        if self.dead {
            return Err(());
        }
        let op = self.ops;
        self.ops += 1;
        match self.cut {
            Some((at, tear)) if at == op => {
                self.dead = true;
                Ok(Some(tear))
            }
            _ => Ok(None),
        }
    }
}

impl Flash for Fake {
    fn unit(&self) -> usize {
        self.unit
    }

    fn slot_len(&self, slot: usize) -> usize {
        self.bytes(slot).len()
    }

    fn read(&self, slot: usize) -> Option<&[u8]> {
        let torn = self.torn.get(slot).is_some_and(|t| t.contains(&true));
        (!torn).then(|| self.bytes(slot))
    }

    fn erase(&mut self, slot: usize) -> Result<(), FlashError> {
        let tear = self.step().map_err(|()| FlashError::Erase)?;
        self.erases[slot] += 1;
        let n = self.slots[slot].len();
        let units = self.torn[slot].len();
        match tear {
            None | Some(Tear::After) => self.torn[slot].fill(false),
            Some(Tear::Before) => {}
            Some(Tear::A) => self.torn[slot][..units / 2].fill(false),
            Some(Tear::B | Tear::C) => self.torn[slot].fill(self.ecc),
        }
        match tear {
            None | Some(Tear::After) => self.slots[slot].fill(0xFF),
            Some(Tear::Before) => {}
            Some(Tear::A) => self.slots[slot][..n / 2].fill(0xFF),
            Some(Tear::B) => {
                for w in self.slots[slot].chunks_mut(8) {
                    w[..4].fill(0xFF);
                }
            }
            Some(Tear::C) => {
                for i in 0..n {
                    let r = self.next_rand();
                    self.slots[slot][i] |= r;
                }
            }
        }
        match tear {
            None => Ok(()),
            Some(_) => Err(FlashError::Erase),
        }
    }

    fn program(&mut self, slot: usize, offset: usize, data: &[u8]) -> Result<(), FlashError> {
        assert_eq!(data.len(), self.unit, "one unit at a time");
        assert_eq!(offset % self.unit, 0, "a unit's place");
        self.prog(slot, offset, data)
    }
}

/// A record of the test table with `alt` and `action`.
fn record(alt: f32, action: i32, out: &mut [u8]) {
    let mut t = ParamSet::new(&DEFS);
    t.set(
        &ParamId::from_name("RTL_RETURN_ALT"),
        ParamValue::F32(alt),
        false,
    )
    .unwrap();
    t.set(
        &ParamId::from_name("FS_ACTION"),
        ParamValue::I32(action),
        false,
    )
    .unwrap();
    assert!(t.encode(out) > 0);
}

/// A payload of `layout`: the core record with `alt` and the second
/// record (the OSD settings on the board) with `action`.
fn payload_in(layout: &Layout, alt: f32, action: i32) -> Vec<u8> {
    let end = layout.iter().map(|r| r.end().unwrap()).max().unwrap();
    let mut b = vec![0xFFu8; end];
    let r0 = layout[0].offset as usize;
    let r1 = layout[1].offset as usize;
    record(alt, 1, &mut b[r0..r0 + layout[0].room as usize]);
    record(10.0, action, &mut b[r1..r1 + layout[1].room as usize]);
    b
}

fn payload(alt: f32, action: i32) -> Vec<u8> {
    payload_in(&LAYOUT, alt, action)
}

/// The records of a slot, each cut to its image (empty when it does not
/// decode): what a boot would load.
type Tables = (Vec<u8>, Vec<u8>);

fn tables_in(slot: &[u8], layout: &Layout) -> Tables {
    let one = |r: Region| {
        let b = r.bytes(slot);
        image_len(b).map_or_else(|_| Vec::new(), |n| b[..n].to_vec())
    };
    (one(layout[0]), one(layout[1]))
}

fn tables(p: &[u8]) -> Tables {
    tables_in(p, &LAYOUT)
}

/// The records the boot would load.
fn loaded(f: &Fake) -> (Selection, Tables) {
    let sel = select(f, LEGACY);
    (sel, tables_in(f.bytes(sel.slot), &sel.records))
}

fn sv(f: &mut Fake, p: &[u8]) -> Result<Selection, SaveError> {
    save(f, LEGACY, p, LAYOUT, true)
}

/// A board with the single-slot store of F15g: the records at the start
/// of slot 0, no trailer.
fn legacy_flash(p: &[u8]) -> Fake {
    let mut f = Fake::blank();
    f.slots[0][..p.len()].copy_from_slice(p);
    f
}

/// What older firmware does on Save: erase slot 0, write the records in
/// the old layout, no trailer.
fn old_firmware_save(f: &mut Fake, p: &[u8]) -> Result<(), FlashError> {
    f.erase(0)?;
    for (i, w) in p.chunks_exact(4).enumerate() {
        let w = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
        if w != ERASED {
            f.prog_word(0, 4 * i, w)?;
        }
    }
    Ok(())
}

/// What a boot after a cut may find: the table current before the save,
/// or the new one, and nothing else.
fn assert_old_or_new(f: &Fake, old: Option<&Tables>, new: &Tables, what: &str) {
    let (sel, got) = loaded(f);
    match sel.format {
        Format::Slot | Format::Legacy => assert!(
            &got == new || old == Some(&got),
            "{what}: the boot found neither the old nor the new table ({sel:?})"
        ),
        Format::Nothing => assert!(
            old.is_none(),
            "{what}: a valid table existed and the boot found none ({sel:?})"
        ),
    }
}

/// Number of flash operations a save from this state takes.
fn ops_of_save(f: &Fake, p: &[u8]) -> usize {
    let mut g = f.reboot();
    sv(&mut g, p).unwrap();
    g.ops
}

/// Cuts a save from `start` at every operation and every tear; the next
/// boot must find `old` or `new`, and a following save must succeed.
fn sweep(start: &Fake, old: Option<&[u8]>, label: &str) {
    let new = payload(42.0, 2);
    let after = payload(7.0, 0);
    let old = old.map(tables);
    let total = ops_of_save(start, &new);
    for op in 0..total {
        for tear in TEARS {
            let mut f = start.reboot().cut_at(op, tear);
            assert!(
                sv(&mut f, &new).is_err(),
                "{label}: a cut save reported success"
            );
            let what = std::format!("{label}, cut at op {op} of {total} ({tear:?})");
            let boot = f.reboot();
            assert_old_or_new(&boot, old.as_ref(), &tables(&new), &what);
            // Saving again after the cut works and becomes current.
            let mut g = boot.reboot();
            let sel = sv(&mut g, &after).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            assert_eq!(sel.format, Format::Slot, "{what}");
            assert_eq!(
                loaded(&g).1,
                tables(&after),
                "{what}: the save after the cut"
            );
        }
    }
    // Uncut, the new table is current.
    let mut f = start.reboot();
    let sel = sv(&mut f, &new).unwrap();
    assert_eq!(loaded(&f), (sel, tables(&new)), "{label}: uncut save");
}

#[test]
fn a_cut_save_onto_blank_flash_gives_the_new_table_or_none() {
    sweep(&Fake::blank(), None, "blank flash");
}

#[test]
fn a_cut_save_after_an_old_single_slot_store_keeps_it() {
    let old = payload(15.0, 0);
    sweep(&legacy_flash(&old), Some(&old), "old store");
}

#[test]
fn leftovers_in_the_second_sector_do_not_hide_an_old_store() {
    let old = payload(15.0, 0);
    let mut f = legacy_flash(&old);
    for (i, b) in f.slots[1].iter_mut().enumerate() {
        *b = u8::try_from(i % 251).unwrap().wrapping_mul(37); // a former firmware's code
    }
    assert_eq!(select(&f, LEGACY).format, Format::Legacy);
    sweep(&f, Some(&old), "old store, leftovers in slot 1");
}

#[test]
fn a_cut_save_after_one_save_keeps_it() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &old).unwrap();
    sweep(&f, Some(&old), "one slot written");
}

#[test]
fn a_cut_save_with_both_slots_written_keeps_the_newest() {
    let older = payload(5.0, 1);
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &older).unwrap();
    sv(&mut f, &old).unwrap();
    assert_eq!(select(&f, LEGACY).seq, 2);
    sweep(&f, Some(&old), "both slots written");
    // And from slot 0 current as well (three saves).
    sv(&mut f, &older).unwrap();
    assert_eq!(select(&f, LEGACY).slot, 0);
    sweep(&f, Some(&older), "both slots written, slot 0 newest");
}

#[test]
fn a_cut_save_after_the_migration_keeps_the_newest() {
    // Old store in slot 0, the first save in slot 1: the next save
    // replaces the old store, and a cut there keeps slot 1.
    let old = payload(15.0, 0);
    let first = payload(16.0, 1);
    let mut f = legacy_flash(&old);
    sv(&mut f, &first).unwrap();
    sweep(&f, Some(&first), "after the migration");
}

#[test]
fn two_cut_saves_in_a_row_still_keep_the_old_table() {
    // Whatever the first cut left, a second save cut anywhere gives what
    // the first boot found, or the second save's table.
    let old = payload(15.0, 0);
    let first = payload(42.0, 2);
    let second = payload(7.0, 1);
    let mut start = Fake::blank();
    sv(&mut start, &old).unwrap();
    let total = ops_of_save(&start, &first);
    for op1 in 0..total {
        for tear1 in TEARS {
            let mut f = start.reboot().cut_at(op1, tear1);
            let _ = sv(&mut f, &first);
            let between = f.reboot();
            let (_, found) = loaded(&between);
            let total2 = ops_of_save(&between, &second);
            for op2 in (0..total2).step_by(3) {
                for tear2 in [Tear::A, Tear::C] {
                    let mut g = between.reboot().cut_at(op2, tear2);
                    let _ = sv(&mut g, &second);
                    let what = std::format!("cuts {op1} ({tear1:?}) then {op2} ({tear2:?})");
                    assert_old_or_new(&g.reboot(), Some(&found), &tables(&second), &what);
                }
            }
        }
    }
}

#[test]
fn every_cut_at_the_firmware_capacity() {
    // The board's payload: 2048 B core table + 512 B OSD record, in a
    // larger sector, read with the F15g layout as the old one.
    const BOARD_CAP: usize = 2560;
    let mut old_b = vec![0xFFu8; BOARD_CAP];
    let mut new_b = vec![0xFFu8; BOARD_CAP];
    let mut t = ParamSet::new(&DEFS);
    assert!(t.encode(&mut old_b) > 0);
    t.set(&ParamId::from_name("FS_ACTION"), ParamValue::I32(2), false)
        .unwrap();
    assert!(t.encode(&mut new_b) > 0);
    // Fill the rest of the core record's room with a pattern, and the OSD
    // record's room after its image, so every payload word is programmed.
    for (i, b) in new_b.iter_mut().enumerate().take(2048).skip(64) {
        *b = u8::try_from(i % 251).unwrap();
    }
    let n = t.encode(&mut new_b[2048..]);
    for (i, b) in new_b.iter_mut().enumerate().skip(2048 + n) {
        *b = u8::try_from(i % 241).unwrap();
    }
    let mut start = Fake::sectors(4096, 4096);
    save(&mut start, F15G_LAYOUT, &old_b, F15G_LAYOUT, true).unwrap();
    let mut probe = start.reboot();
    save(&mut probe, F15G_LAYOUT, &new_b, F15G_LAYOUT, true).unwrap();
    let total = probe.ops;
    assert!(total > 600, "every word is programmed ({total} operations)");
    for op in 0..total {
        for tear in TEARS {
            let mut f = start.reboot().cut_at(op, tear);
            let _ = save(&mut f, F15G_LAYOUT, &new_b, F15G_LAYOUT, true);
            let sel = select(&f, F15G_LAYOUT);
            let got = &f.bytes(sel.slot)[..BOARD_CAP];
            assert_eq!(sel.format, Format::Slot, "cut at {op} ({tear:?})");
            assert!(
                got == &old_b[..] || got == &new_b[..],
                "cut at {op} ({tear:?})"
            );
            // The new table is current exactly when the magic is complete.
            assert_eq!(
                got == &new_b[..],
                op == total - 1 && matches!(tear, Tear::After),
                "cut at {op} ({tear:?})"
            );
        }
    }
}

#[test]
fn a_cut_save_reports_the_other_slot_incomplete() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &old).unwrap();
    assert!(
        !select(&f, LEGACY).other_incomplete,
        "the other slot is erased"
    );
    let mut g = f.reboot().cut_at(5, Tear::A);
    let _ = sv(&mut g, &payload(2.5, 1));
    let sel = select(&g, LEGACY);
    assert_eq!((sel.format, sel.slot, sel.seq), (Format::Slot, 0, 1));
    assert!(sel.other_incomplete);
    // A complete save clears it: the other slot then holds the older table.
    let mut h = g.reboot();
    sv(&mut h, &payload(2.0, 1)).unwrap();
    assert!(!select(&h, LEGACY).other_incomplete);
}

#[test]
fn a_cut_first_save_after_an_old_store_is_reported_by_its_open_mark() {
    let mut f = legacy_flash(&payload(15.0, 0));
    let mut g = f.reboot().cut_at(4, Tear::After);
    let _ = sv(&mut g, &payload(2.5, 1));
    let sel = select(&g, LEGACY);
    assert_eq!(sel.format, Format::Legacy);
    assert!(sel.other_incomplete, "slot 1 has the open mark");
    // Leftovers of a former firmware are not a cut save.
    f.slots[1].fill(0x5A);
    assert!(!select(&f, LEGACY).other_incomplete);
}

#[test]
fn the_first_save_after_an_old_store_keeps_it_as_the_fallback() {
    let old = payload(15.0, 0);
    let mut f = legacy_flash(&old);
    let sel = sv(&mut f, &payload(42.0, 2)).unwrap();
    assert_eq!((sel.slot, sel.seq), (1, 1));
    assert_eq!(
        f.erases,
        [0, 0],
        "the old store is not erased, slot 1 was blank"
    );
    assert!(
        !sel.other_incomplete,
        "an old store is not an incomplete save"
    );
    assert!(!sel.after_downgrade, "the old store is older than the slot");
    assert_eq!(&f.bytes(0)[..CAP], &old[..]);
    // The next save goes to slot 0 and replaces the old store.
    let sel = sv(&mut f, &payload(43.0, 2)).unwrap();
    assert_eq!((sel.slot, sel.seq, f.erases), (0, 2, [1, 0]));
}

#[test]
fn saves_alternate_between_the_slots() {
    let mut f = Fake::blank();
    for k in 1..=6u32 {
        let p = payload(f32::from(u8::try_from(k).unwrap()) + 2.0, 1);
        let sel = sv(&mut f, &p).unwrap();
        assert_eq!(sel.seq, k);
        assert_eq!(sel.slot, usize::from(k % 2 == 0));
        assert_eq!(loaded(&f).1, tables(&p));
    }
    assert_eq!(
        f.erases,
        [2, 2],
        "wear is shared (a blank slot is not erased)"
    );
}

/// Writes a format-2 slot by hand, as the firmware before ADR-0050 did: `payload` with `layout`, sequence
/// `seq`, the given slot-0 fingerprint.
fn write_slot(f: &mut Fake, slot: usize, p: &[u8], layout: Layout, seq: u32, fp: u32) {
    f.erase(slot).unwrap();
    let t = f.bytes(slot).len() - TRAILER_LEN;
    for (i, w) in p.chunks_exact(4).enumerate() {
        let w = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
        if w != ERASED {
            f.prog_word(slot, 4 * i, w).unwrap();
        }
    }
    let d = [
        u32::try_from(p.len()).unwrap(),
        layout[0].offset,
        layout[0].room,
        layout[1].offset,
        layout[1].room,
        fp,
        48,
    ];
    for (i, &w) in d.iter().enumerate() {
        f.prog_word(slot, t + 4 * i, w).unwrap();
    }
    f.prog_word(slot, t + T_CRC, trailer_crc(p, &d, seq, FORMAT_V2))
        .unwrap();
    f.prog_word(slot, t + T_OPEN, OPEN_MARK).unwrap();
    f.prog_word(slot, t + T_SEQ, seq).unwrap();
    f.prog_word(slot, t + T_VERSION, FORMAT_V2).unwrap();
    f.prog_word(slot, t + T_MAGIC, SLOT_MAGIC).unwrap();
}

/// Writes only the fixed tail of a slot of another format version.
fn write_foreign(f: &mut Fake, slot: usize, version: u32, seq: u32) {
    f.erase(slot).unwrap();
    let t = f.bytes(slot).len() - TRAILER_LEN;
    f.slots[slot][..64].fill(0x3C); // its records, unreadable to us
    f.prog_word(slot, t + T_SEQ, seq).unwrap();
    f.prog_word(slot, t + T_VERSION, version).unwrap();
    f.prog_word(slot, t + T_MAGIC, SLOT_MAGIC).unwrap();
}

#[test]
fn the_newest_sequence_wins_across_a_wrap() {
    assert!(newer(1, 0));
    assert!(newer(0, u32::MAX));
    assert!(!newer(u32::MAX, 0));
    assert!(!newer(5, 5));
    let p = payload(9.0, 1);
    let mut g = Fake::blank();
    write_slot(&mut g, 0, &payload(3.0, 1), LAYOUT, u32::MAX, 0);
    let sel = sv(&mut g, &p).unwrap();
    assert_eq!((sel.slot, sel.seq), (1, 0));
    assert_eq!(loaded(&g).1, tables(&p));
}

#[test]
fn equal_sequence_numbers_choose_slot_0() {
    let mut f = Fake::blank();
    write_slot(&mut f, 0, &payload(3.0, 1), LAYOUT, 4, 0);
    write_slot(&mut f, 1, &payload(9.0, 1), LAYOUT, 4, 0);
    assert_eq!(select(&f, LEGACY).slot, 0);
}

#[test]
fn a_damaged_trailer_or_payload_is_not_valid() {
    let p = payload(3.0, 1);
    let t = SECTOR - TRAILER_LEN;
    for (at, bit) in [
        (0, 0x01),
        (SECOND + 3, 0x80),
        (t + T_LEN, 0x04),
        (t + T_REC, 0x01),
        (t + T_REC + 12, 0x10),
        (t + T_FP, 0x01),
        (t + T_TLEN, 0x10),
        (t + T_CRC, 0x02),
        (t + T_SEQ, 0x01),
        (t + T_MAGIC, 0x01),
    ] {
        let mut f = Fake::blank();
        write_slot(&mut f, 1, &p, LAYOUT, 3, 0);
        f.slots[1][at] ^= bit;
        assert_eq!(
            select(&f, LEGACY).format,
            Format::Nothing,
            "bit flipped at {at}"
        );
    }
}

#[test]
fn a_trailer_length_or_record_beyond_the_slot_is_not_valid() {
    let p = payload(3.0, 1);
    let t = SECTOR - TRAILER_LEN;
    for (at, value) in [
        (T_LEN, u32::try_from(t + 4).unwrap()),
        (T_LEN, 6),
        (T_REC + 12, 200),
        (T_REC + 8, u32::MAX),
        (T_TLEN, 64),
    ] {
        let mut f = Fake::blank();
        write_slot(&mut f, 0, &p, LAYOUT, 1, 0);
        // The same CRC rule, but a value the slot cannot have.
        let mut d = [0u32; 7];
        for (k, x) in d.iter_mut().enumerate() {
            *x = word_at(&f.slots[0], t + 4 * k).unwrap();
        }
        d[at / 4] = value;
        let n = (d[0] as usize).min(t);
        let crc = trailer_crc(&f.slots[0][..n], &d, 1, FORMAT_V2);
        f.slots[0][t + at..t + at + 4].copy_from_slice(&value.to_le_bytes());
        f.slots[0][t + T_CRC..t + T_CRC + 4].copy_from_slice(&crc.to_le_bytes());
        assert_ne!(
            select(&f, LEGACY).format,
            Format::Slot,
            "word {at} = {value}"
        );
    }
}

#[test]
fn a_short_or_missing_slot_is_never_valid_and_does_not_panic() {
    let mut f = Fake::blank();
    f.slots[1] = vec![0xFF; 7];
    assert_eq!(select(&f, LEGACY).format, Format::Nothing);
    assert_eq!(sv(&mut f, &payload(3.0, 1)).map(|s| s.slot), Ok(0));
    assert_eq!(sv(&mut f, &payload(4.0, 1)), Err(SaveError::TooLong));
    let mut g = Fake::blank();
    write_slot(&mut g, 0, &payload(3.0, 1), LAYOUT, 1, 0);
    g.slots[1].clear();
    let sel = select(&g, LEGACY);
    assert_eq!((sel.format, sel.slot), (Format::Slot, 0));
    assert!(sel.other_incomplete, "a slot too short to hold a table");
}

#[test]
fn a_payload_longer_than_the_slot_is_refused_untouched() {
    let mut f = Fake::blank();
    let mut long = vec![0xFF; SECTOR - TRAILER_LEN + 4];
    long[..CAP].copy_from_slice(&payload(3.0, 1));
    assert_eq!(sv(&mut f, &long), Err(SaveError::TooLong));
    assert_eq!(
        sv(&mut f, &payload(3.0, 1)[..CAP - 2]),
        Err(SaveError::TooLong)
    );
    assert_eq!(f.ops, 0, "nothing erased");
}

#[test]
fn a_shorter_payload_is_valid_and_the_rest_reads_erased() {
    let mut f = Fake::blank();
    let p = payload(3.0, 1);
    let layout = [LAYOUT[0], Region::new(96, 0)];
    let sel = save(&mut f, LEGACY, &p[..SECOND], layout, true).unwrap();
    assert_eq!(sel.format, Format::Slot);
    assert!(
        f.bytes(0)[SECOND..SECTOR - TRAILER_LEN]
            .iter()
            .all(|&b| b == 0xFF)
    );
}

#[test]
fn erased_words_are_not_programmed() {
    let mut f = Fake::blank();
    let mut p = vec![0xFF; CAP];
    record(3.0, 1, &mut p[..SECOND]);
    let words = p.chunks_exact(4).filter(|w| w != &[0xFF; 4]).count();
    sv(&mut f, &p).unwrap();
    assert_eq!(
        f.ops,
        1 + words + 7 + 4,
        "open mark, the record's words, seven trailer words, CRC, sequence, version, magic (a blank slot is not erased)"
    );
}

/// A flash whose programming silently does nothing.
struct Stuck(Fake);

impl Flash for Stuck {
    fn unit(&self) -> usize {
        self.0.unit
    }
    fn slot_len(&self, slot: usize) -> usize {
        self.0.slot_len(slot)
    }
    fn read(&self, slot: usize) -> Option<&[u8]> {
        Flash::read(&self.0, slot)
    }
    fn erase(&mut self, slot: usize) -> Result<(), FlashError> {
        self.0.erase(slot)
    }
    fn program(&mut self, _: usize, _: usize, _: &[u8]) -> Result<(), FlashError> {
        Ok(())
    }
}

#[test]
fn a_save_that_does_not_read_back_fails_and_keeps_the_old_table() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &old).unwrap();
    let mut s = Stuck(f.reboot());
    assert_eq!(
        save(&mut s, LEGACY, &payload(2.5, 1), LAYOUT, true),
        Err(SaveError::Verify)
    );
    assert_eq!(loaded(&s.0).1, tables(&old));
}

#[test]
fn flash_errors_are_reported_and_keep_the_old_table() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    // Two saves: the next one's target holds a table and is erased first.
    sv(&mut f, &old).unwrap();
    sv(&mut f, &old).unwrap();
    let mut e = f.reboot().cut_at(0, Tear::Before);
    assert_eq!(sv(&mut e, &payload(2.5, 1)), Err(SaveError::Erase));
    let mut p = f.reboot().cut_at(3, Tear::B);
    assert_eq!(sv(&mut p, &payload(2.5, 1)), Err(SaveError::Program));
    assert_eq!(loaded(&e.reboot()).1, tables(&old));
    assert_eq!(loaded(&p.reboot()).1, tables(&old));
}

// --- P1: the slot describes itself ------------------------------------

/// Layouts of firmware builds with other capacities.
const WIDE: Layout = [Region::new(0, 144), Region::new(144, 64)];
const NARROW: Layout = [Region::new(0, 64), Region::new(64, 64)];

#[test]
fn a_store_written_with_one_capacity_is_read_by_a_build_with_another() {
    for (first, then) in [
        (LAYOUT, WIDE),
        (WIDE, LAYOUT),
        (NARROW, WIDE),
        (WIDE, NARROW),
    ] {
        let what = std::format!("{first:?} then {then:?}");
        let a = payload_in(&first, 15.0, 0);
        let b = payload_in(&then, 42.0, 2);
        let mut f = Fake::blank();
        save(&mut f, LEGACY, &a, first, true).unwrap();
        // The other build finds the slot and both records where the
        // first one put them.
        let sel = select(&f, LEGACY);
        assert_eq!((sel.format, sel.records), (Format::Slot, first), "{what}");
        assert_eq!(loaded(&f).1, tables_in(&a, &first), "{what}");
        assert!(
            !loaded(&f).1.1.is_empty(),
            "{what}: the second record is found"
        );
        // Its save goes to the other slot and keeps the first as the
        // fallback, readable with its own layout.
        let sel = save(&mut f, LEGACY, &b, then, true).unwrap();
        assert_eq!((sel.slot, sel.seq, sel.records), (1, 2, then), "{what}");
        assert_eq!(f.erases, [0, 0], "{what}: both slots were blank");
        assert_eq!(loaded(&f).1, tables_in(&b, &then), "{what}");
        f.slots[1][0] ^= 0x01; // the newest slot broken: the fallback
        assert_eq!(loaded(&f).1, tables_in(&a, &first), "{what}: fallback");
    }
}

#[test]
fn the_trailer_is_found_at_the_end_of_any_slot_length() {
    let mut f = Fake::sectors(SECTOR, 2 * SECTOR);
    let a = payload(15.0, 0);
    sv(&mut f, &a).unwrap();
    let b = payload(16.0, 1);
    let sel = sv(&mut f, &b).unwrap();
    assert_eq!(sel.slot, 1);
    assert_eq!(&f.bytes(1)[2 * SECTOR - 4..], &SLOT_MAGIC.to_le_bytes());
    assert_eq!(loaded(&f).1, tables(&b));
}

#[test]
fn a_newer_format_is_reported_and_kept_unless_the_save_is_deliberate() {
    let ours = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &ours).unwrap(); // slot 0, seq 1
    write_foreign(&mut f, 1, 4, 10);
    let sel = select(&f, LEGACY);
    assert_eq!(
        (sel.format, sel.slot, sel.newer_format),
        (Format::Slot, 0, Some(4))
    );
    assert!(!sel.other_incomplete, "a newer format is not a cut save");
    assert_eq!(loaded(&f).1, tables(&ours));
    // The automatic save leaves it alone.
    let mut g = f.reboot();
    assert_eq!(
        save(&mut g, LEGACY, &payload(2.5, 1), LAYOUT, false),
        Err(SaveError::NewerFormat)
    );
    assert_eq!(g.ops, 0, "nothing erased");
    // The operator's Save replaces it, numbered past it.
    let sel = sv(&mut g, &payload(2.5, 1)).unwrap();
    assert_eq!((sel.slot, sel.seq, sel.newer_format), (1, 11, None));
}

#[test]
fn an_older_foreign_slot_is_not_reported() {
    let mut f = Fake::blank();
    write_foreign(&mut f, 0, 7, 1);
    let sel = select(&f, LEGACY);
    assert_eq!((sel.format, sel.newer_format), (Format::Nothing, Some(7)));
    // Nothing of ours: an automatic save goes to the free slot.
    let sel = save(&mut f, LEGACY, &payload(3.0, 1), LAYOUT, false).unwrap();
    assert_eq!((sel.slot, sel.seq, sel.newer_format), (1, 2, None));
    // Both slots foreign: only a deliberate save, into slot 0.
    let mut g = Fake::blank();
    write_foreign(&mut g, 0, 4, 5);
    write_foreign(&mut g, 1, 4, 6);
    assert_eq!(
        save(&mut g, LEGACY, &payload(3.0, 1), LAYOUT, false),
        Err(SaveError::NewerFormat)
    );
    let sel = sv(&mut g, &payload(3.0, 1)).unwrap();
    assert_eq!((sel.slot, sel.seq, sel.newer_format), (0, 7, None));
}

// --- P2: a Save under older firmware is the newest state --------------

/// The arrangements the slots can be in when the board is downgraded,
/// with the table older firmware then loads from slot 0.
fn arrangements() -> Vec<(&'static str, Fake)> {
    let mut v = Vec::new();
    let mut a = legacy_flash(&payload(15.0, 0));
    sv(&mut a, &payload(16.0, 0)).unwrap();
    v.push(("old store, slot 1 newest", a.reboot()));
    sv(&mut a, &payload(17.0, 0)).unwrap();
    v.push(("slot 0 newest, slot 1 older", a.reboot()));
    sv(&mut a, &payload(18.0, 0)).unwrap();
    v.push(("slot 1 newest, slot 0 older", a.reboot()));
    let mut d = Fake::blank();
    sv(&mut d, &payload(19.0, 0)).unwrap();
    v.push(("slot 0 only", d));
    let mut e = Fake::blank();
    write_slot(&mut e, 1, &payload(20.0, 0), LAYOUT, 4, 0);
    v.push(("slot 1 only", e));
    v
}

#[test]
fn a_save_under_older_firmware_wins_after_the_upgrade_in_every_arrangement() {
    let down = payload(33.0, 2);
    for (label, start) in arrangements() {
        let mut f = start.reboot();
        old_firmware_save(&mut f, &down).unwrap();
        let (sel, got) = loaded(&f);
        assert_eq!(got, tables(&down), "{label}: the downgrade's table loads");
        assert_eq!(sel.format, Format::Legacy, "{label}");
        // Reported as written by older firmware when a slot it beat is
        // left (with slot 0 the only slot, it is a plain old store).
        let slot_left = matches!(classify(start.read(1)), Kind::Valid(_));
        assert_eq!(sel.after_downgrade, slot_left, "{label}");
        // The next save keeps it as the fallback and becomes current.
        let up = payload(44.0, 1);
        let before = f.erases;
        let sel = sv(&mut f, &up).unwrap();
        assert_eq!(sel.slot, 1, "{label}: the old store is not erased");
        assert_eq!(f.erases[0], before[0], "{label}");
        assert_eq!(loaded(&f).1, tables(&up), "{label}");
        // A cut in that save keeps the downgrade's table.
        let mut g = start.reboot();
        old_firmware_save(&mut g, &down).unwrap();
        let total = ops_of_save(&g, &up);
        for op in 0..total {
            for tear in TEARS {
                let mut h = g.reboot().cut_at(op, tear);
                let _ = sv(&mut h, &up);
                let what = std::format!("{label}: cut at {op} ({tear:?})");
                assert_old_or_new(&h.reboot(), Some(&tables(&down)), &tables(&up), &what);
            }
        }
    }
}

#[test]
fn no_save_under_older_firmware_leaves_the_newest_slot_in_effect() {
    // Downgraded and upgraded again without a Save: slot 0 is as it was.
    for (label, start) in arrangements() {
        let sel = select(&start, LEGACY);
        assert!(!sel.after_downgrade, "{label}");
        assert_eq!(sel.format, Format::Slot, "{label}");
    }
}

#[test]
fn a_cut_save_under_older_firmware_gives_a_whole_core_table() {
    // Older firmware is not power safe itself; whatever its cut leaves,
    // the upgraded boot loads a core table that was saved, never garbage.
    let down = payload(33.0, 2);
    for (label, start) in arrangements() {
        let ever: Vec<Vec<u8>> = [15.0, 16.0, 17.0, 18.0, 19.0, 20.0, 33.0]
            .iter()
            .map(|&a| tables(&payload(a, 0)).0)
            .collect();
        let mut probe = start.reboot();
        old_firmware_save(&mut probe, &down).unwrap();
        for op in 0..probe.ops {
            for tear in TEARS {
                let mut f = start.reboot().cut_at(op, tear);
                let _ = old_firmware_save(&mut f, &down);
                let (sel, got) = loaded(&f.reboot());
                if sel.format != Format::Nothing {
                    assert!(
                        ever.contains(&got.0),
                        "{label}: cut at {op} ({tear:?}) gave a table never saved ({sel:?})"
                    );
                }
            }
        }
    }
}

#[test]
fn an_older_firmware_save_of_the_very_same_bytes_cannot_be_told_apart() {
    // The documented limit: older firmware saves exactly what slot 0 held
    // when the newest slot was committed; the newest slot stays in effect.
    let mut f = legacy_flash(&payload(15.0, 0));
    let newest = payload(16.0, 1);
    sv(&mut f, &newest).unwrap();
    old_firmware_save(&mut f, &payload(15.0, 0)).unwrap();
    let (sel, got) = loaded(&f);
    assert_eq!((sel.format, sel.slot), (Format::Slot, 1));
    assert_eq!(got, tables(&newest));
}

#[test]
fn a_torn_erase_of_slot_0_that_keeps_its_records_does_not_win() {
    // Slot 1 newest; a save into slot 0 whose erase only cleared the
    // trailer: the records left there are the ones slot 1 recorded.
    let mut f = Fake::blank();
    sv(&mut f, &payload(15.0, 0)).unwrap();
    let newest = payload(16.0, 1);
    sv(&mut f, &newest).unwrap();
    let t = SECTOR - TRAILER_LEN;
    f.slots[0][t..].fill(0xFF);
    let (sel, got) = loaded(&f);
    assert_eq!(
        (sel.format, sel.slot, sel.after_downgrade),
        (Format::Slot, 1, false)
    );
    assert_eq!(got, tables(&newest));
}

// --- P5: records checked before the erase, and at boot ----------------

#[test]
fn a_save_with_a_broken_record_erases_nothing() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &old).unwrap();
    let mut g = f.reboot();
    let mut bad = payload(42.0, 2);
    bad[10] ^= 0x20; // core record
    assert_eq!(sv(&mut g, &bad), Err(SaveError::BadRecord));
    let mut bad = payload(42.0, 2);
    bad[SECOND + 10] ^= 0x20; // OSD record, neither valid nor empty
    assert_eq!(sv(&mut g, &bad), Err(SaveError::BadRecord));
    let garbage = vec![0x5Au8; CAP];
    assert_eq!(sv(&mut g, &garbage), Err(SaveError::BadRecord));
    let beyond = [LAYOUT[0], Region::new(96, 200)];
    assert_eq!(
        save(&mut g, LEGACY, &old, beyond, true),
        Err(SaveError::BadRecord)
    );
    assert_eq!(g.ops, 0, "nothing erased");
    assert_eq!(loaded(&g).1, tables(&old));
    // An empty OSD record is fine.
    let mut p = payload(42.0, 2);
    p[SECOND..].fill(0xFF);
    assert!(sv(&mut g, &p).is_ok());
}

#[test]
fn a_slot_with_a_valid_trailer_and_a_broken_record_falls_back() {
    let good = payload(15.0, 0);
    let mut broken = payload(42.0, 2);
    broken[10] ^= 0x20; // committed anyway (a firmware bug), CRC over it
    // The other slot holds a good table.
    let mut f = Fake::blank();
    sv(&mut f, &good).unwrap();
    let fp = fingerprint(&f.slots[0], &LEGACY);
    write_slot(&mut f, 1, &broken, LAYOUT, 2, fp);
    let (sel, got) = loaded(&f);
    assert_eq!(
        (sel.format, sel.slot, sel.fell_back),
        (Format::Slot, 0, true)
    );
    assert_eq!(got, tables(&good));
    // The next save replaces the broken slot, not the good one.
    let sel = sv(&mut f, &payload(7.0, 1)).unwrap();
    assert_eq!((sel.slot, sel.seq, sel.fell_back), (1, 3, false));
    // An old store behind it.
    let mut g = legacy_flash(&good);
    let fp = fingerprint(&g.slots[0], &LEGACY);
    write_slot(&mut g, 1, &broken, LAYOUT, 1, fp);
    let (sel, got) = loaded(&g);
    assert_eq!((sel.format, sel.fell_back), (Format::Legacy, true));
    assert_eq!(got, tables(&good));
    // Nothing behind it: reported, and the broken slot is what is read.
    let mut h = Fake::blank();
    write_slot(&mut h, 1, &broken, LAYOUT, 1, 0);
    let sel = select(&h, LEGACY);
    assert_eq!(
        (sel.format, sel.slot, sel.fell_back),
        (Format::Nothing, 1, true)
    );
}

#[test]
fn a_carried_save_is_written_once() {
    let mut f = Fake::blank();
    let mut c: Carry<CAP> = Carry::new();
    assert_eq!(c.commit(&mut f, LEGACY), None, "nothing pending");
    let p = payload(42.0, 2);
    c.put([&p[..80], &p[SECOND..SECOND + 80]], LAYOUT, true)
        .unwrap();
    assert!(c.pending());
    let sel = c.commit(&mut f, LEGACY).unwrap().unwrap();
    assert_eq!(sel.format, Format::Slot);
    assert_eq!(loaded(&f).1, tables(&p));
    assert_eq!(c.commit(&mut f, LEGACY), None, "not again at the next boot");
}

#[test]
fn a_table_encoded_in_place_is_the_same_save_as_one_copied_in() {
    let p = payload(42.0, 2);
    let mut copied: Carry<CAP> = Carry::new();
    copied
        .put([&p[..80], &p[SECOND..SECOND + 80]], LAYOUT, true)
        .unwrap();
    let mut in_place: Carry<CAP> = Carry::new();
    let encode = |b: &mut [u8]| {
        // The room is erased, and the whole record's room is given.
        assert_eq!(b.len(), 96);
        assert!(b.iter().all(|&x| x == 0xFF));
        b[..80].copy_from_slice(&p[..80]);
        Some(80)
    };
    in_place
        .put_encoded(encode, &p[SECOND..SECOND + 80], LAYOUT, true)
        .unwrap();
    assert!(in_place.pending());
    assert_eq!(in_place.data, copied.data);
    assert_eq!(in_place.crc, copied.crc);
    let mut f = Fake::blank();
    let sel = in_place.commit(&mut f, LEGACY).unwrap().unwrap();
    assert_eq!(sel.format, Format::Slot);
    assert_eq!(loaded(&f).1, tables(&p));
}

#[test]
fn an_encoder_that_fails_or_overruns_leaves_nothing_pending() {
    let p = payload(42.0, 2);
    let osd = &p[SECOND..SECOND + 80];
    let mut c: Carry<CAP> = Carry::new();
    assert_eq!(
        c.put_encoded(|_| None, osd, LAYOUT, false),
        Err(SaveError::TooLong)
    );
    assert!(!c.pending());
    assert_eq!(
        c.put_encoded(|b| Some(b.len() + 1), osd, LAYOUT, false),
        Err(SaveError::TooLong)
    );
    assert!(!c.pending());
    // An OSD record longer than its room: refused before encoding.
    let long = [0u8; 97];
    let mut called = false;
    let r = c.put_encoded(
        |_| {
            called = true;
            Some(0)
        },
        &long,
        LAYOUT,
        false,
    );
    assert_eq!(r, Err(SaveError::TooLong));
    assert!(!called && !c.pending());
}

#[test]
fn a_garbage_carry_buffer_is_refused_and_erases_nothing() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    sv(&mut f, &old).unwrap();
    let p = payload(42.0, 2);
    // Every byte of a filled buffer flipped in turn, as RAM after a
    // brown-out may hold it.
    let mut good: Carry<CAP> = Carry::new();
    good.put([&p[..SECOND], &p[SECOND..]], LAYOUT, true)
        .unwrap();
    let crc = good.crc;
    for k in 0..CAP {
        let mut c: Carry<CAP> = Carry::new();
        c.put([&p[..SECOND], &p[SECOND..]], LAYOUT, true).unwrap();
        c.data[k] ^= 0x04;
        let mut g = f.reboot();
        assert_eq!(
            c.commit(&mut g, LEGACY),
            Some(Err(SaveError::BadCarry)),
            "byte {k}"
        );
        assert_eq!(g.ops, 0, "byte {k}: nothing erased");
        assert!(!c.pending(), "byte {k}: cleared");
    }
    for (what, change) in [("flags", 0usize), ("layout", 1), ("length", 2), ("crc", 3)] {
        let mut c: Carry<CAP> = Carry::new();
        c.put([&p[..SECOND], &p[SECOND..]], LAYOUT, true).unwrap();
        match change {
            0 => c.flags ^= 2,
            1 => c.records[1].room ^= 4,
            2 => c.len = u32::MAX,
            _ => c.crc = crc ^ 1,
        }
        let mut g = f.reboot();
        assert_eq!(
            c.commit(&mut g, LEGACY),
            Some(Err(SaveError::BadCarry)),
            "{what}"
        );
        assert_eq!(g.ops, 0, "{what}: nothing erased");
    }
    // A buffer whose checksum holds but whose record does not decode is
    // refused by the record check, still before the erase.
    let mut c: Carry<CAP> = Carry::new();
    c.put([&[0x5A; 40], &[]], LAYOUT, true).unwrap();
    let mut g = f.reboot();
    assert_eq!(c.commit(&mut g, LEGACY), Some(Err(SaveError::BadRecord)));
    assert_eq!(g.ops, 0);
    assert_eq!(loaded(&g).1, tables(&old));
}

#[test]
fn a_carry_keeps_whether_the_operator_asked() {
    let mut f = Fake::blank();
    sv(&mut f, &payload(15.0, 0)).unwrap();
    write_foreign(&mut f, 1, 4, 9);
    let p = payload(42.0, 2);
    let mut c: Carry<CAP> = Carry::new();
    c.put([&p[..SECOND], &p[SECOND..]], LAYOUT, false).unwrap();
    assert_eq!(
        c.commit(&mut f.reboot(), LEGACY),
        Some(Err(SaveError::NewerFormat))
    );
    c.put([&p[..SECOND], &p[SECOND..]], LAYOUT, true).unwrap();
    let mut g = f.reboot();
    assert_eq!(
        c.commit(&mut g, LEGACY).map(|r| r.map(|s| s.slot)),
        Some(Ok(1))
    );
}

#[test]
fn the_fingerprint_tells_tables_of_one_length_apart() {
    // A CRC-32 would not: each record ends in its own CRC-32.
    let fps: Vec<u32> = [15.0, 16.0, 33.0]
        .iter()
        .map(|&a| fingerprint(&legacy_flash(&payload(a, 0)).slots[0], &LEGACY))
        .collect();
    assert!(
        fps[0] != fps[1] && fps[1] != fps[2] && fps[0] != fps[2],
        "{fps:x?}"
    );
}

#[test]
fn a_carry_refuses_a_record_longer_than_its_room() {
    let mut c: Carry<CAP> = Carry::new();
    assert_eq!(
        c.put([&[0; 97], &[]], LAYOUT, true),
        Err(SaveError::TooLong)
    );
    assert_eq!(
        c.put([&[], &[]], [Region::new(0, 96), Region::new(96, 100)], true),
        Err(SaveError::TooLong)
    );
    assert!(!c.pending());
}

// --- ADR-0050 PS1: the program unit, format 3, the background erase ----

/// The media of the plan: a 4-byte unit (F405 flash, FRAM), the H7's
/// 32-byte flash word with ECC, and the two crossed, so the format does
/// not lean on either property alone.
const MEDIA: [(usize, bool); 4] = [(4, false), (4, true), (32, false), (32, true)];
/// Room for the test payload and a 96-byte trailer.
const BIG: usize = 512;

fn on(unit: usize, ecc: bool) -> Fake {
    Fake::medium(unit, ecc, BIG, BIG)
}

/// The words of a slot's last bytes (`from_end`: 4 is the last word).
fn tail_word(f: &Fake, slot: usize, from_end: usize) -> u32 {
    word_from_end(f.bytes(slot), from_end).unwrap()
}

#[test]
fn the_trailer_grows_with_the_unit_and_keeps_48_bytes_for_a_word() {
    assert_eq!(trailer_len(4), Some(TRAILER_LEN));
    assert_eq!(trailer_len(8), Some(56));
    assert_eq!(trailer_len(16), Some(64));
    assert_eq!(trailer_len(32), Some(96));
    for bad in [0, 1, 2, 3, 12, 64, 256] {
        assert_eq!(trailer_len(bad), None, "unit {bad}");
    }
}

#[test]
fn a_medium_with_an_unsupported_unit_refuses_the_save_untouched() {
    for unit in [2, 64] {
        let mut f = Fake::medium(unit, false, BIG, BIG);
        assert_eq!(sv(&mut f, &payload(3.0, 1)), Err(SaveError::TooLong));
        assert_eq!(f.ops, 0, "unit {unit}: nothing erased or written");
    }
}

#[test]
fn every_save_writes_format_3_with_its_marks_where_the_unit_puts_them() {
    for (unit, ecc) in MEDIA {
        let what = std::format!("unit {unit}, ecc {ecc}");
        let mut f = on(unit, ecc);
        sv(&mut f, &payload(3.0, 1)).unwrap();
        let tlen = trailer_len(unit).unwrap();
        assert_eq!(tail_word(&f, 0, 4), SLOT_MAGIC, "{what}");
        assert_eq!(tail_word(&f, 0, 8), FORMAT_VERSION, "{what}");
        assert_eq!(tail_word(&f, 0, 12), 1, "{what}: sequence");
        assert_eq!(tail_word(&f, 0, 20) as usize, tlen, "{what}");
        assert_eq!(tail_word(&f, 0, tlen), OPEN_MARK, "{what}");
        // The rest of the open mark's unit and of the body's rounding is
        // left erased.
        let b = f.bytes(0);
        let open_unit = &b[BIG - tlen + 4..BIG - tlen + unit];
        let padding = &b[BIG - tlen + unit..BIG - 44];
        assert!(
            open_unit.iter().chain(padding).all(|&x| x == 0xFF),
            "{what}"
        );
        assert_eq!(select(&f, LEGACY).format, Format::Slot, "{what}");
    }
}

#[test]
fn a_save_programs_whole_units_and_the_commit_last() {
    for (unit, ecc) in MEDIA {
        let mut f = on(unit, ecc);
        let p = payload(3.0, 1);
        let units = p
            .chunks(unit)
            .filter(|c| c.iter().any(|&b| b != 0xFF))
            .count();
        sv(&mut f, &p).unwrap();
        // Open mark, payload units, body units, then the words before the
        // commit when they have units of their own, the commit.
        let tail_units = (trailer_len(unit).unwrap() - unit) / unit;
        assert_eq!(f.ops, 1 + units + tail_units, "unit {unit}");
        // The slot is not current until the last operation completes.
        let total = f.ops;
        let mut g = on(unit, ecc).cut_at(total - 1, Tear::Before);
        assert!(sv(&mut g, &p).is_err());
        assert_eq!(select(&g.reboot(), LEGACY).format, Format::Nothing);
    }
}

/// Starting states of a medium: blank, one save, both slots written.
fn starts(unit: usize, ecc: bool) -> Vec<(&'static str, Fake, Option<Vec<u8>>)> {
    let blank = on(unit, ecc);
    let mut one = on(unit, ecc);
    let a = payload(15.0, 0);
    sv(&mut one, &a).unwrap();
    let mut two = one.reboot();
    let b = payload(16.0, 1);
    sv(&mut two, &b).unwrap();
    vec![
        ("blank", blank, None),
        ("one save", one, Some(a)),
        ("two saves", two, Some(b)),
    ]
}

#[test]
fn a_cut_save_on_every_medium_gives_the_old_table_or_the_new() {
    let new = payload(42.0, 2);
    for (unit, ecc) in MEDIA {
        for (label, start, old) in starts(unit, ecc) {
            let old = old.as_deref().map(tables);
            let total = ops_of_save(&start, &new);
            for op in 0..total {
                for tear in TEARS {
                    let what =
                        std::format!("unit {unit}, ecc {ecc}, {label}, cut at {op} ({tear:?})");
                    let mut f = start.reboot().cut_at(op, tear);
                    assert!(sv(&mut f, &new).is_err(), "{what}");
                    let boot = f.reboot();
                    assert_old_or_new(&boot, old.as_ref(), &tables(&new), &what);
                    let mut g = boot.reboot();
                    let after = payload(7.0, 0);
                    sv(&mut g, &after).unwrap_or_else(|e| panic!("{what}: {e:?}"));
                    assert_eq!(loaded(&g).1, tables(&after), "{what}: the save after");
                }
            }
        }
    }
}

#[test]
fn a_torn_flash_word_reads_as_an_invalid_slot_never_a_fault() {
    let old = payload(15.0, 0);
    let mut f = on(32, true);
    sv(&mut f, &old).unwrap();
    // The commit unit of the next save torn: slot 1 does not read at all.
    let total = ops_of_save(&f, &payload(2.5, 1));
    let mut g = f.reboot().cut_at(total - 1, Tear::B);
    assert!(sv(&mut g, &payload(2.5, 1)).is_err());
    let boot = g.reboot();
    assert_eq!(Flash::read(&boot, 1), None, "the torn word does not read");
    let sel = select(&boot, LEGACY);
    assert_eq!((sel.format, sel.slot, sel.seq), (Format::Slot, 0, 1));
    assert!(
        sel.other_incomplete,
        "reported as a save that did not complete"
    );
    assert_eq!(loaded(&boot).1, tables(&old));
    // The next save erases the torn slot and becomes current.
    let mut h = boot.reboot();
    let sel = sv(&mut h, &payload(3.5, 1)).unwrap();
    assert_eq!((sel.slot, sel.seq), (1, 2));
    // A torn slot 0 with nothing else: no table, no fault, a save works.
    let mut k = on(32, true).cut_at(1, Tear::C);
    assert!(sv(&mut k, &old).is_err());
    let boot = k.reboot();
    assert_eq!(select(&boot, LEGACY).format, Format::Nothing);
    // Nothing valid: the save takes slot 0 again, erasing the torn word.
    assert_eq!(sv(&mut boot.reboot(), &old).map(|s| s.slot), Ok(0));
}

#[test]
fn a_format_2_table_loads_and_the_next_save_writes_format_3_beside_it() {
    // A store of the firmware before ADR-0050 (the GEPRC's flash, the
    // Cube's FRAM): format 2 in slot 0.
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    write_slot(&mut f, 0, &old, LAYOUT, 7, 0);
    let sel = select(&f, LEGACY);
    assert_eq!((sel.format, sel.slot, sel.seq), (Format::Slot, 0, 7));
    assert_eq!(loaded(&f).1, tables(&old));
    // The next save goes to the other slot, format 3, numbered past it;
    // the format-2 slot stays as the fallback.
    let new = payload(42.0, 2);
    let sel = sv(&mut f, &new).unwrap();
    assert_eq!((sel.slot, sel.seq), (1, 8));
    assert_eq!(tail_word(&f, 1, 8), FORMAT_VERSION);
    assert_eq!(tail_word(&f, 0, 8), FORMAT_V2);
    f.slots[1][0] ^= 0x01;
    assert_eq!(
        loaded(&f).1,
        tables(&old),
        "format 2 still read as the fallback"
    );
    f.slots[1][0] ^= 0x01;
    // The save after that replaces the format-2 slot.
    let sel = sv(&mut f, &payload(43.0, 2)).unwrap();
    assert_eq!((sel.slot, sel.seq), (0, 9));
    assert_eq!(tail_word(&f, 0, 8), FORMAT_VERSION);
}

#[test]
fn a_cut_first_save_after_a_format_2_store_keeps_it() {
    let old = payload(15.0, 0);
    let mut start = Fake::blank();
    write_slot(&mut start, 0, &old, LAYOUT, 3, 0);
    sweep(&start, Some(&old), "format 2 in slot 0");
    let mut both = Fake::blank();
    write_slot(&mut both, 0, &payload(14.0, 0), LAYOUT, 2, 0);
    write_slot(&mut both, 1, &old, LAYOUT, 3, 0);
    sweep(&both, Some(&old), "format 2 in both slots");
}

#[test]
fn a_damaged_format_3_trailer_or_payload_is_not_valid() {
    for (unit, ecc) in [(4, false), (32, false)] {
        let p = payload(3.0, 1);
        let tlen = trailer_len(unit).unwrap();
        for from_end in [4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44] {
            let mut f = on(unit, ecc);
            sv(&mut f, &p).unwrap();
            f.slots[0][BIG - from_end] ^= 0x01;
            assert_ne!(
                select(&f, LEGACY).format,
                Format::Slot,
                "unit {unit}: bit flipped at -{from_end}"
            );
        }
        let mut f = on(unit, ecc);
        sv(&mut f, &p).unwrap();
        f.slots[0][SECOND + 3] ^= 0x80;
        assert_eq!(
            select(&f, LEGACY).format,
            Format::Nothing,
            "unit {unit}: payload"
        );
        assert!(tlen >= TRAILER_LEN);
    }
}

#[test]
fn a_format_3_trailer_length_no_unit_gives_is_not_valid() {
    let mut f = on(4, false);
    let p = payload(3.0, 1);
    sv(&mut f, &p).unwrap();
    // The same CRC rule over a trailer length no supported unit gives.
    let at = |from_end: usize| BIG - from_end;
    let mut d = [0u32; 7];
    for (k, x) in d.iter_mut().enumerate() {
        *x = tail_word(&f, 0, 44 - 4 * k);
    }
    for tlen in [44u32, 52, 60, 100] {
        let mut g = f.reboot();
        d[6] = tlen;
        let crc = trailer_crc(&g.slots[0][..d[0] as usize], &d, 1, FORMAT_VERSION);
        g.slots[0][at(20)..at(16)].copy_from_slice(&tlen.to_le_bytes());
        g.slots[0][at(16)..at(12)].copy_from_slice(&crc.to_le_bytes());
        assert_ne!(select(&g, LEGACY).format, Format::Slot, "length {tlen}");
    }
}

#[test]
fn a_cut_save_is_found_by_its_open_mark_on_every_unit() {
    for (unit, _) in MEDIA {
        let mut f = on(unit, false).cut_at(1, Tear::After);
        let _ = sv(&mut f, &payload(3.0, 1));
        assert!(cut_save(f.bytes(0)), "unit {unit}");
        assert!(!cut_save(&[0xFF; BIG]), "erased is not a cut save");
        assert!(!cut_save(&[0x5A; BIG]), "leftovers are not a cut save");
    }
}

#[test]
fn the_background_erase_clears_the_spare_slot_so_a_save_only_programs() {
    for (unit, ecc) in MEDIA {
        let what = std::format!("unit {unit}, ecc {ecc}");
        let mut f = on(unit, ecc);
        sv(&mut f, &payload(15.0, 0)).unwrap();
        sv(&mut f, &payload(16.0, 0)).unwrap(); // slot 1 current, slot 0 older
        assert_eq!(erase_spare(&mut f, LEGACY), Ok(Some(0)), "{what}");
        assert_eq!(
            erase_spare(&mut f, LEGACY),
            Ok(None),
            "{what}: already erased"
        );
        assert_eq!(loaded(&f).1, tables(&payload(16.0, 0)), "{what}");
        let erases = f.erases;
        let sel = sv(&mut f, &payload(17.0, 0)).unwrap();
        assert_eq!(
            (sel.slot, f.erases),
            (0, erases),
            "{what}: no erase in the save"
        );
    }
}

#[test]
fn a_cut_background_erase_keeps_the_table_and_the_save_still_works() {
    for (unit, ecc) in MEDIA {
        let mut start = on(unit, ecc);
        sv(&mut start, &payload(15.0, 0)).unwrap();
        sv(&mut start, &payload(16.0, 0)).unwrap();
        let cur = tables(&payload(16.0, 0));
        for tear in TEARS {
            let what = std::format!("unit {unit}, ecc {ecc}, {tear:?}");
            let mut f = start.reboot().cut_at(0, tear);
            let _ = erase_spare(&mut f, LEGACY);
            let boot = f.reboot();
            assert_eq!(loaded(&boot).1, cur, "{what}");
            let mut g = boot.reboot();
            let new = payload(17.0, 0);
            sv(&mut g, &new).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            assert_eq!(loaded(&g).1, tables(&new), "{what}");
        }
    }
}

#[test]
fn the_background_erase_leaves_what_only_the_operator_may_replace() {
    // Another program's data in the spare slot.
    let mut f = Fake::blank();
    sv(&mut f, &payload(15.0, 0)).unwrap();
    f.slots[1].fill(0x5A);
    assert_eq!(erase_spare(&mut f, LEGACY), Ok(None));
    // A newer format.
    let mut g = Fake::blank();
    sv(&mut g, &payload(15.0, 0)).unwrap();
    write_foreign(&mut g, 1, 4, 10);
    assert_eq!(erase_spare(&mut g, LEGACY), Ok(None));
    // An old single-slot store, and a store with nothing valid.
    let mut h = legacy_flash(&payload(15.0, 0));
    assert_eq!(erase_spare(&mut h, LEGACY), Ok(None));
    let mut k = Fake::blank();
    k.slots[0].fill(0x5A);
    assert_eq!(erase_spare(&mut k, LEGACY), Ok(None));
    assert_eq!(f.erases, [0, 0]);
    assert_eq!(g.erases, [0, 1], "only write_foreign's own erase");
    assert_eq!((h.erases, k.erases), ([0, 0], [0, 0]));
}

/// The F4 store's core record before and after it grew (DL124, DL-new):
/// 4096 B, then 5120 B, each followed by the 512 B OSD record.
const F4_4096: Layout = [Region::new(0, 4096), Region::new(4096, 512)];
const F4_5120: Layout = [Region::new(0, 5120), Region::new(5120, 512)];

/// The value of `name` in a core record, as the boot would load it.
fn value_in(record: &[u8], name: &str) -> Option<ParamValue> {
    let mut t = ParamSet::new(&DEFS);
    t.load(record).ok()?;
    t.get(t.index_of(&ParamId::from_name(name))?)
}

#[test]
fn a_slot_saved_with_the_smaller_core_record_loads_its_values_in_a_larger_build() {
    // A board saved by a build whose core record kept 4096 B.
    let mut f = Fake::sectors(16384, 16384);
    let old = payload_in(&F4_4096, 42.0, 2);
    save(&mut f, F15G_LAYOUT, &old, F4_4096, true).unwrap();
    // A build that keeps 5120 B reads it where the trailer places it, not
    // where its own room would: the values come back, not the defaults.
    let sel = select(&f, F15G_LAYOUT);
    assert_eq!(sel.format, Format::Slot);
    assert_eq!(sel.records, F4_4096);
    let (core, osd) = tables_in(f.bytes(sel.slot), &sel.records);
    assert_eq!(
        (&core, &osd),
        (&tables_in(&old, &F4_4096).0, &tables_in(&old, &F4_4096).1)
    );
    assert_eq!(
        value_in(&core, "RTL_RETURN_ALT"),
        Some(ParamValue::F32(42.0))
    );
    assert_eq!(value_in(&osd, "FS_ACTION"), Some(ParamValue::I32(2)));
    // Its first save writes the other slot with the larger record, and
    // the next boot reads that one.
    let new = payload_in(&F4_5120, 43.0, 0);
    save(&mut f, F15G_LAYOUT, &new, F4_5120, true).unwrap();
    let sel = select(&f, F15G_LAYOUT);
    assert_eq!(sel.records, F4_5120);
    let (core, osd) = tables_in(f.bytes(sel.slot), &sel.records);
    assert_eq!(
        value_in(&core, "RTL_RETURN_ALT"),
        Some(ParamValue::F32(43.0))
    );
    assert_eq!(value_in(&osd, "FS_ACTION"), Some(ParamValue::I32(0)));
}
