// SPDX-License-Identifier: BSD-3-Clause
//! Which slot is valid: sequence numbers, damaged or short slots, payload
//! length, erased words, and a medium that fails or does not read back.

use super::*;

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
