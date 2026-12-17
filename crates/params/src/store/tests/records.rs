// SPDX-License-Identifier: BSD-3-Clause
//! P5: the records are checked before the erase, and at boot.

use super::*;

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
