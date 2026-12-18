// SPDX-License-Identifier: BSD-3-Clause
//! Flights in the storage ring.

use super::*;

#[test]
fn a_new_flight_reads_back_frame_for_frame() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    assert_eq!(w.flight(), 1);
    for k in 0..20u8 {
        let input = k % 2 == 0;
        let f = frame_of(if input { kind::BLOCK } else { kind::OUTPUTS }, k, 600);
        assert_eq!(w.append(&f, input).unwrap(), Appended::Written);
    }
    let mut s = w.into_inner();
    let back = kinds(&read_flight(&mut s, 1));
    assert_eq!(back.len(), 20);
    assert_eq!(back.iter().filter(|&&k| k == kind::BLOCK).count(), 10);
}

#[test]
fn a_long_flight_keeps_its_start_and_its_end_with_inputs_off() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    let block = frame_of(kind::BLOCK, 1, 1000);
    let mut k = 0u8;
    while w.inputs_on() {
        w.append(&block, true).unwrap();
        w.append(&frame_of(kind::OUTPUTS, k, 200), false).unwrap();
        k = k.wrapping_add(1);
    }
    // Long after: outputs only, numbered so the end can be recognised.
    let dropped_at_switch = w.inputs_dropped();
    for i in 0..400u32 {
        assert_eq!(w.append(&block, true).unwrap(), Appended::InputsOff);
        let f = frame_of(kind::OUTPUTS, (i % 251) as u8, 200);
        assert_eq!(w.append(&f, false).unwrap(), Appended::Written);
    }
    assert_eq!(w.inputs_dropped(), dropped_at_switch + 400);
    let mut s = w.into_inner();
    let bytes = read_flight(&mut s, 1);
    let frames: Vec<_> = Frames::new(&bytes).collect();
    // The start is intact: the first frame is the first block.
    assert_eq!(frames[0].kind, kind::BLOCK);
    // The switch is marked, and the last frame is the last output written.
    assert!(frames.iter().any(|f| f.kind == kind::NOTE
        && decode_note(f.payload).unwrap().0 == NoteReason::InputsOff as u8));
    let last = frames.last().unwrap();
    assert_eq!(last.kind, kind::OUTPUTS);
    assert_eq!(last.payload[0], (399 % 251) as u8);
}

#[test]
fn the_next_flight_erases_the_oldest_never_itself() {
    let mut s = new_mem();
    // Each flight: 10 frames of ~1.5 KB, two per unit, 5 units; the ring
    // has 16, so the fourth flight must erase units of the first.
    for expected in 1..=4u32 {
        let mut w = FlightWriter::open(s, 2).unwrap().unwrap();
        assert_eq!(w.flight(), expected, "flight numbers grow across boots");
        for _ in 0..10 {
            assert_eq!(
                w.append(&frame_of(kind::BLOCK, 7, 1500), true).unwrap(),
                Appended::Written
            );
        }
        s = w.into_inner();
    }
    assert_eq!(
        kinds(&read_flight(&mut s, 4)).len(),
        10,
        "the current flight is whole"
    );
    assert_eq!(
        kinds(&read_flight(&mut s, 2)).len(),
        10,
        "a newer old flight is untouched"
    );
    let mut f1 = [(0, 0); 32];
    let n1 = flight_units(&mut s, 1, &mut f1).unwrap();
    let mut f2 = [(0, 0); 32];
    let n2 = flight_units(&mut s, 2, &mut f2).unwrap();
    assert!(
        n1 < n2 || n1 == 0,
        "oldest erased first: f1 {n1} units, f2 {n2}"
    );
}

#[test]
fn a_frame_larger_than_a_unit_is_refused_not_split() {
    let mut w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    assert_eq!(
        w.append(&frame_of(kind::BLOCK, 0, 5000), true).unwrap(),
        Appended::TooLarge
    );
}

#[test]
fn unit_heads_name_flight_and_sequence() {
    let w = FlightWriter::open(new_mem(), 2).unwrap().unwrap();
    let mut s = w.into_inner();
    let h = read_head(&mut s, 4096, 0).unwrap().unwrap();
    assert_eq!((h.flight, h.seq, h.tail), (1, 0, false));
    assert!(read_head(&mut s, 4096, 1).unwrap().is_none());
}

// ------------------------------------------------------------ log download
