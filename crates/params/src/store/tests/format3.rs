// SPDX-License-Identifier: BSD-3-Clause
//! ADR-0050 PS1: the program unit, format 3 and the background erase, on
//! every medium.

use super::*;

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
