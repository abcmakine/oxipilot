// SPDX-License-Identifier: BSD-3-Clause
//! The carried save request: written once, encoded in place or copied in,
//! refused when garbage or too long, keeping whether the operator asked.

use super::*;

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
