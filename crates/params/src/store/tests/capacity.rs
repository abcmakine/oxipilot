// SPDX-License-Identifier: BSD-3-Clause
//! P1: the slot describes itself, so a build with another capacity or an
//! older or newer format reads it.

use super::*;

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
