// SPDX-License-Identifier: BSD-3-Clause
//! Two-slot store behaviour, with a flash that loses power anywhere.
//!
//! This file holds the simulated medium and the helpers the tests share;
//! the tests are in `tests/`, one file per topic.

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

mod capacity;
mod carry;
mod cut;
mod format3;
mod growth;
mod older_firmware;
mod records;
mod validity;
