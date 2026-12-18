// SPDX-License-Identifier: BSD-3-Clause
//! Damaged, corrupt and short frames, and the CRC.

use super::*;

#[test]
fn corrupt_frame_is_skipped_and_later_ones_are_read() {
    let s = full_step();
    let a = write_step_bytes(&s);
    let mut log = Vec::new();
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    // Flip a bit in the payload of the middle frame.
    log[a.len() + 20] ^= 0x10;

    let mut f = Frames::new(&log);
    let read: Vec<_> = f.by_ref().collect();
    assert_eq!(read.len(), 2);
    assert_eq!((f.damaged(), f.erased()), (a.len(), 0));
    for c in read {
        assert_eq!(LoggedStep::decode(c.payload).unwrap(), s);
    }
}

#[test]
fn the_unwritten_end_of_a_storage_unit_is_not_damage() {
    // Two units as a download gives them: frames, then the bytes of the
    // unit no frame fitted into, still erased.
    let a = write_step_bytes(&full_step());
    let mut log = Vec::new();
    for padding in [37usize, 3] {
        log.extend_from_slice(&a);
        log.extend_from_slice(&a);
        log.resize(log.len() + padding, 0xFF);
    }
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 4);
    assert_eq!((f.damaged(), f.erased()), (0, 40));
}

#[test]
fn erased_bytes_inside_a_damaged_stretch_are_damage() {
    // A frame whose bytes were lost to a bad page: part reads as 0xFF,
    // part as something else. None of it is the end of a unit.
    let a = write_step_bytes(&full_step());
    let mut log = a.clone();
    log.extend_from_slice(&a);
    log.extend_from_slice(&a);
    for b in &mut log[a.len() + 10..a.len() + 30] {
        *b = 0xFF;
    }
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 2);
    assert_eq!((f.damaged(), f.erased()), (a.len(), 0));

    // Padding, then a broken frame: the padding is still padding, what
    // follows the first byte that is not erased is damage to the end of
    // the gap, erased-looking bytes included.
    let mut log = a.clone();
    log.extend_from_slice(&[0xFF; 8]);
    log.extend_from_slice(&[0x00, 0xFF, 0xFF]);
    log.extend_from_slice(&a);
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 2);
    assert_eq!((f.damaged(), f.erased()), (3, 8));
}

#[test]
fn half_written_last_frame_does_not_panic() {
    let a = write_step_bytes(&full_step());
    let mut log = a.clone();
    log.extend_from_slice(&a[..a.len() / 2]);
    let mut f = Frames::new(&log);
    assert_eq!(f.by_ref().count(), 1);
    assert_eq!((f.damaged(), f.erased()), (a.len() / 2, 0));
}

#[test]
fn small_buffer_returns_an_error_and_does_not_panic() {
    let s = full_step();
    for cap in [0, 5, FRAME_OVERHEAD, 40] {
        let mut buf = alloc::vec![0u8; cap];
        assert_eq!(
            write_step(s.t, &s.inputs(), &mut buf),
            Err(EncodeError::BufferTooSmall),
            "capacity {cap}"
        );
    }
}

#[test]
fn crc32_known_value() {
    // The IEEE CRC-32 check value.
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
}

// ------------------------------------------------- step blocks (ADR-0013)
