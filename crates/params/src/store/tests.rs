// SPDX-License-Identifier: GPL-3.0-or-later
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
    },
    ParamDef {
        name: "FS_ACTION",
        default: ParamValue::I32(1),
        min: 0.0,
        max: 2.0,
        disarmed_only: true,
        unit: "",
        doc: "test",
    },
];

/// Small enough to sweep every cut point of every starting state; the
/// real store is swept once in `every_cut_at_the_firmware_capacity`.
const CAP: usize = 192;
/// Where the second record (the OSD settings on the board) starts.
const SECOND: usize = 96;
/// A sector is larger than the slot; the rest stays erased.
const SECTOR: usize = 256;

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

/// Flash of two sectors that obeys NOR rules (programming only clears
/// bits, a word is programmed only when erased) and loses power at one
/// chosen operation.
#[derive(Clone)]
struct Fake {
    slots: [Vec<u8>; 2],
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
        Self {
            slots: [vec![0xFF; SECTOR], vec![0xFF; SECTOR]],
            ops: 0,
            cut: None,
            dead: false,
            rng: 0x1234_5678,
            erases: [0; 2],
        }
    }

    /// The same flash after a power cycle: whatever is in the cells stays.
    fn reboot(&self) -> Self {
        Self {
            slots: self.slots.clone(),
            erases: self.erases,
            ..Self::blank()
        }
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
    fn read(&self, slot: usize) -> &[u8] {
        self.slots.get(slot).map_or(&[], Vec::as_slice)
    }

    fn erase(&mut self, slot: usize) -> Result<(), FlashError> {
        let tear = self.step().map_err(|()| FlashError::Erase)?;
        self.erases[slot] += 1;
        let n = self.slots[slot].len();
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

    fn program(&mut self, slot: usize, offset: usize, word: u32) -> Result<(), FlashError> {
        let tear = self.step().map_err(|()| FlashError::Program)?;
        let cell = &mut self.slots[slot][offset..offset + 4];
        let old = u32::from_le_bytes([cell[0], cell[1], cell[2], cell[3]]);
        assert_eq!(
            old, ERASED,
            "programmed a word that was not erased (slot {slot}, offset {offset})"
        );
        // Bits of `word` not yet programmed when the power went.
        let pending = match tear {
            None | Some(Tear::After) => 0,
            Some(Tear::Before) => ERASED,
            Some(Tear::A) => 0xFFFF_0000,
            Some(Tear::B) => 0xAAAA_AAAA,
            Some(Tear::C) => 0x0000_FFFF,
        };
        cell.copy_from_slice(&(old & (word | pending)).to_le_bytes());
        match tear {
            None => Ok(()),
            Some(_) => Err(FlashError::Program),
        }
    }
}

/// A payload with two records: the test table with `alt` and a second
/// table (the OSD settings on the board) with `action`.
fn payload(alt: f32, action: i32) -> Vec<u32> {
    let mut b = [0xFFu8; CAP];
    let mut t = ParamSet::new(&DEFS);
    t.set(
        &ParamId::from_name("RTL_RETURN_ALT"),
        ParamValue::F32(alt),
        false,
    )
    .unwrap();
    let n = t.encode(&mut b[..SECOND]);
    assert!(n > 0);
    let mut s = ParamSet::new(&DEFS);
    s.set(
        &ParamId::from_name("FS_ACTION"),
        ParamValue::I32(action),
        false,
    )
    .unwrap();
    assert!(s.encode(&mut b[SECOND..]) > 0);
    b.chunks_exact(4)
        .map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
        .collect()
}

fn bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

/// A board with the single-slot store of F15g: the records at the start
/// of slot 0, no trailer.
fn legacy_flash(p: &[u32]) -> Fake {
    let mut f = Fake::blank();
    let b = bytes(p);
    f.slots[0][..b.len()].copy_from_slice(&b);
    f
}

/// The records the boot would load: the selected slot's payload.
fn loaded(f: &Fake) -> (Selection, Vec<u8>) {
    let sel = select(f, CAP);
    (sel, f.read(sel.slot)[..CAP].to_vec())
}

/// What a boot after a cut may find: the table current before the save,
/// or the new one, and nothing else.
fn assert_old_or_new(f: &Fake, old: Option<&[u32]>, new: &[u32], what: &str) {
    let (sel, got) = loaded(f);
    let new_b = bytes(new);
    let old_b = old.map(bytes);
    match sel.format {
        Format::Slot => assert!(
            got == new_b || old_b.as_ref() == Some(&got),
            "{what}: a slot was selected that is neither the old nor the new table ({sel:?})"
        ),
        Format::Legacy => {
            // Only the first record is checked by the format; it must be
            // one of the two whole tables' first record.
            let n = image_len(&got).unwrap();
            let same = |b: &Vec<u8>| b[..n] == got[..n];
            assert!(
                same(&new_b) || old_b.as_ref().is_some_and(same),
                "{what}: an old-format read that is neither table ({sel:?})"
            );
        }
        Format::Nothing => assert!(
            old.is_none(),
            "{what}: a valid table existed and the boot found none"
        ),
    }
}

/// Number of flash operations a save from this state takes.
fn ops_of_save(f: &Fake, p: &[u32]) -> usize {
    let mut g = f.reboot();
    save(&mut g, CAP, p).unwrap();
    g.ops
}

/// Cuts a save from `start` at every operation and every tear; the next
/// boot must find `old` or `new`, and a following save must succeed.
fn sweep(start: &Fake, old: Option<&[u32]>, label: &str) {
    let new = payload(42.0, 2);
    let after = payload(7.0, 0);
    let total = ops_of_save(start, &new);
    for op in 0..total {
        for tear in TEARS {
            let mut f = start.reboot().cut_at(op, tear);
            assert!(
                save(&mut f, CAP, &new).is_err(),
                "{label}: a cut save reported success"
            );
            let what = std::format!("{label}, cut at op {op} of {total} ({tear:?})");
            let boot = f.reboot();
            assert_old_or_new(&boot, old, &new, &what);
            // Saving again after the cut works and becomes current.
            let mut g = boot.reboot();
            let sel = save(&mut g, CAP, &after).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            assert_eq!(sel.format, Format::Slot, "{what}");
            assert_eq!(
                loaded(&g).1,
                bytes(&after),
                "{what}: the save after the cut"
            );
        }
    }
    // Uncut, the new table is current.
    let mut f = start.reboot();
    let sel = save(&mut f, CAP, &new).unwrap();
    assert_eq!(loaded(&f), (sel, bytes(&new)), "{label}: uncut save");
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
    assert_eq!(select(&f, CAP).format, Format::Legacy);
    sweep(&f, Some(&old), "old store, leftovers in slot 1");
}

#[test]
fn a_cut_save_after_one_save_keeps_it() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    save(&mut f, CAP, &old).unwrap();
    sweep(&f, Some(&old), "one slot written");
}

#[test]
fn a_cut_save_with_both_slots_written_keeps_the_newest() {
    let older = payload(5.0, 1);
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    save(&mut f, CAP, &older).unwrap();
    save(&mut f, CAP, &old).unwrap();
    assert_eq!(select(&f, CAP).seq, 2);
    sweep(&f, Some(&old), "both slots written");
    // And from slot 0 current as well (three saves).
    save(&mut f, CAP, &older).unwrap();
    assert_eq!(select(&f, CAP).slot, 0);
    sweep(&f, Some(&older), "both slots written, slot 0 newest");
}

#[test]
fn two_cut_saves_in_a_row_still_keep_the_old_table() {
    // Whatever the first cut left, a second save cut anywhere gives what
    // the first boot found, or the second save's table.
    let old = payload(15.0, 0);
    let first = payload(42.0, 2);
    let second = payload(7.0, 1);
    let mut start = Fake::blank();
    save(&mut start, CAP, &old).unwrap();
    let total = ops_of_save(&start, &first);
    for op1 in 0..total {
        for tear1 in TEARS {
            let mut f = start.reboot().cut_at(op1, tear1);
            let _ = save(&mut f, CAP, &first);
            let between = f.reboot();
            let (_, found) = loaded(&between);
            let found_words: Vec<u32> = found
                .chunks_exact(4)
                .map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
                .collect();
            let total2 = ops_of_save(&between, &second);
            for op2 in (0..total2).step_by(3) {
                for tear2 in [Tear::A, Tear::C] {
                    let mut g = between.reboot().cut_at(op2, tear2);
                    let _ = save(&mut g, CAP, &second);
                    let what = std::format!("cuts {op1} ({tear1:?}) then {op2} ({tear2:?})");
                    assert_old_or_new(&g.reboot(), Some(&found_words), &second, &what);
                }
            }
        }
    }
}

#[test]
fn every_cut_at_the_firmware_capacity() {
    // The board's payload: 2048 B core table + 512 B OSD record.
    const BOARD_CAP: usize = 2560;
    let mut old_b = vec![0xFFu8; BOARD_CAP];
    let mut new_b = vec![0xFFu8; BOARD_CAP];
    let mut t = ParamSet::new(&DEFS);
    assert!(t.encode(&mut old_b) > 0);
    t.set(&ParamId::from_name("FS_ACTION"), ParamValue::I32(2), false)
        .unwrap();
    assert!(t.encode(&mut new_b) > 0);
    // Fill the rest with a pattern, so every payload word is programmed.
    for (i, b) in new_b.iter_mut().enumerate().skip(64) {
        *b = u8::try_from(i % 251).unwrap();
    }
    let words = |b: &[u8]| -> Vec<u32> {
        b.chunks_exact(4)
            .map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]]))
            .collect()
    };
    let (old, new) = (words(&old_b), words(&new_b));
    let mut start = Fake::blank();
    start.slots = [vec![0xFF; 4096], vec![0xFF; 4096]];
    save(&mut start, BOARD_CAP, &old).unwrap();
    let mut probe = start.reboot();
    save(&mut probe, BOARD_CAP, &new).unwrap();
    let total = probe.ops;
    assert!(total > 600, "every word is programmed ({total} operations)");
    for op in 0..total {
        for tear in TEARS {
            let mut f = start.reboot().cut_at(op, tear);
            let _ = save(&mut f, BOARD_CAP, &new);
            let sel = select(&f, BOARD_CAP);
            let got = &f.read(sel.slot)[..BOARD_CAP];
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
    save(&mut f, CAP, &old).unwrap();
    assert!(
        !select(&f, CAP).other_incomplete,
        "the other slot is erased"
    );
    let mut g = f.reboot().cut_at(5, Tear::A);
    let _ = save(&mut g, CAP, &payload(2.5, 1));
    let sel = select(&g, CAP);
    assert_eq!((sel.format, sel.slot, sel.seq), (Format::Slot, 0, 1));
    assert!(sel.other_incomplete);
    // A complete save clears it: the other slot then holds the older table.
    let mut h = g.reboot();
    save(&mut h, CAP, &payload(2.0, 1)).unwrap();
    assert!(!select(&h, CAP).other_incomplete);
}

#[test]
fn the_first_save_after_an_old_store_keeps_it_as_the_fallback() {
    let old = payload(15.0, 0);
    let mut f = legacy_flash(&old);
    let sel = save(&mut f, CAP, &payload(42.0, 2)).unwrap();
    assert_eq!((sel.slot, sel.seq), (1, 1));
    assert_eq!(f.erases, [0, 1], "the old store is not erased");
    assert!(
        !sel.other_incomplete,
        "an old store is not an incomplete save"
    );
    assert_eq!(&f.read(0)[..CAP], &bytes(&old)[..]);
    // The next save goes to slot 0 and replaces the old store.
    let sel = save(&mut f, CAP, &payload(43.0, 2)).unwrap();
    assert_eq!((sel.slot, sel.seq, f.erases), (0, 2, [1, 1]));
}

#[test]
fn saves_alternate_between_the_slots() {
    let mut f = Fake::blank();
    for k in 1..=6u32 {
        let p = payload(f32::from(u8::try_from(k).unwrap()) + 2.0, 1);
        let sel = save(&mut f, CAP, &p).unwrap();
        assert_eq!(sel.seq, k);
        assert_eq!(sel.slot, usize::from(k % 2 == 0));
        assert_eq!(loaded(&f).1, bytes(&p));
    }
    assert_eq!(f.erases, [3, 3], "wear is shared");
}

#[test]
fn the_newest_sequence_wins_across_a_wrap() {
    assert!(newer(1, 0));
    assert!(newer(0, u32::MAX));
    assert!(!newer(u32::MAX, 0));
    assert!(!newer(5, 5));
    // A slot numbered u32::MAX followed by 0.
    let p = payload(9.0, 1);
    // Rewrite slot 0's trailer as sequence u32::MAX.
    let mut g = Fake::blank();
    write_slot(&mut g, 0, &payload(3.0, 1), u32::MAX);
    let sel = save(&mut g, CAP, &p).unwrap();
    assert_eq!((sel.slot, sel.seq), (1, 0));
    assert_eq!(loaded(&g).1, bytes(&p));
}

/// Writes a slot by hand with sequence `seq`.
fn write_slot(f: &mut Fake, slot: usize, p: &[u32], seq: u32) {
    f.erase(slot).unwrap();
    for (i, &w) in p.iter().enumerate() {
        f.program(slot, 4 * i, w).unwrap();
    }
    let len = u32::try_from(p.len() * 4).unwrap();
    f.program(slot, CAP, seq).unwrap();
    f.program(slot, CAP + 4, len).unwrap();
    f.program(slot, CAP + 8, trailer_crc(seq, len, p.iter().copied()))
        .unwrap();
    f.program(slot, CAP + 12, SLOT_MAGIC).unwrap();
}

#[test]
fn equal_sequence_numbers_choose_slot_0() {
    let mut f = Fake::blank();
    write_slot(&mut f, 0, &payload(3.0, 1), 4);
    write_slot(&mut f, 1, &payload(9.0, 1), 4);
    assert_eq!(select(&f, CAP).slot, 0);
}

#[test]
fn a_damaged_trailer_or_payload_is_not_valid() {
    let p = payload(3.0, 1);
    for (at, bit) in [
        (0, 0x01),
        (SECOND + 3, 0x80),
        (CAP, 0x01),
        (CAP + 4, 0x10),
        (CAP + 8, 0x02),
        (CAP + 12, 0x01),
    ] {
        let mut f = Fake::blank();
        write_slot(&mut f, 1, &p, 3);
        f.slots[1][at] ^= bit;
        assert_eq!(
            select(&f, CAP).format,
            Format::Nothing,
            "bit flipped at {at}"
        );
    }
}

#[test]
fn a_trailer_length_beyond_the_capacity_is_not_valid() {
    let mut f = Fake::blank();
    let p = payload(3.0, 1);
    write_slot(&mut f, 0, &p, 1);
    // Same CRC rule, but a length the payload cannot have.
    let len = u32::try_from(CAP + 4).unwrap();
    f.slots[0][CAP + 4..CAP + 8].copy_from_slice(&len.to_le_bytes());
    assert_eq!(
        select(&f, CAP).format,
        Format::Legacy,
        "the first record still reads"
    );
}

#[test]
fn a_short_or_missing_slot_is_never_valid_and_does_not_panic() {
    let mut f = Fake::blank();
    f.slots[1] = vec![0xFF; 7];
    assert_eq!(select(&f, CAP).format, Format::Nothing);
    let mut g = Fake::blank();
    write_slot(&mut g, 0, &payload(3.0, 1), 1);
    g.slots[1].clear();
    let sel = select(&g, CAP);
    assert_eq!((sel.format, sel.slot), (Format::Slot, 0));
    assert!(sel.other_incomplete, "a slot too short to hold a table");
}

#[test]
fn a_payload_longer_than_the_capacity_is_refused_untouched() {
    let mut f = Fake::blank();
    assert_eq!(
        save(&mut f, CAP, &[0; CAP / 4 + 1]),
        Err(SaveError::TooLong)
    );
    assert_eq!(save(&mut f, CAP + 2, &[0; 4]), Err(SaveError::TooLong));
    assert_eq!(f.ops, 0, "nothing erased");
}

#[test]
fn a_shorter_payload_is_valid_and_the_rest_reads_erased() {
    let mut f = Fake::blank();
    let p = payload(3.0, 1);
    let sel = save(&mut f, CAP, &p[..SECOND / 4]).unwrap();
    assert_eq!(sel.format, Format::Slot);
    assert!(f.read(0)[SECOND..CAP].iter().all(|&b| b == 0xFF));
}

#[test]
fn erased_words_are_not_programmed() {
    let mut f = Fake::blank();
    let mut p = vec![ERASED; CAP / 4];
    p[0] = 1;
    save(&mut f, CAP, &p).unwrap();
    assert_eq!(
        f.ops,
        1 + 1 + 4,
        "erase, one payload word, four trailer words"
    );
}

/// A flash whose programming silently does nothing.
struct Stuck(Fake);

impl Flash for Stuck {
    fn read(&self, slot: usize) -> &[u8] {
        self.0.read(slot)
    }
    fn erase(&mut self, slot: usize) -> Result<(), FlashError> {
        self.0.erase(slot)
    }
    fn program(&mut self, _: usize, _: usize, _: u32) -> Result<(), FlashError> {
        Ok(())
    }
}

#[test]
fn a_save_that_does_not_read_back_fails_and_keeps_the_old_table() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    save(&mut f, CAP, &old).unwrap();
    let mut s = Stuck(f.reboot());
    assert_eq!(save(&mut s, CAP, &payload(2.5, 1)), Err(SaveError::Verify));
    assert_eq!(loaded(&s.0).1, bytes(&old));
}

#[test]
fn flash_errors_are_reported_and_keep_the_old_table() {
    let old = payload(15.0, 0);
    let mut f = Fake::blank();
    save(&mut f, CAP, &old).unwrap();
    let mut e = f.reboot().cut_at(0, Tear::Before);
    assert_eq!(save(&mut e, CAP, &payload(2.5, 1)), Err(SaveError::Erase));
    let mut p = f.reboot().cut_at(3, Tear::B);
    assert_eq!(save(&mut p, CAP, &payload(2.5, 1)), Err(SaveError::Program));
    assert_eq!(loaded(&e.reboot()).1, bytes(&old));
    assert_eq!(loaded(&p.reboot()).1, bytes(&old));
}
