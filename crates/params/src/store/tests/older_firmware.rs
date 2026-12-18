// SPDX-License-Identifier: BSD-3-Clause
//! P2: a Save under older firmware is the newest state, told apart by the
//! fingerprint of slot 0.

use super::*;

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
