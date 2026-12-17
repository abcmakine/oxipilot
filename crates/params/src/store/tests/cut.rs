// SPDX-License-Identifier: BSD-3-Clause
//! A save cut by a power loss at any point gives the old table or the new
//! one, from blank flash, an old single-slot store or both slots written.

use super::*;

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
