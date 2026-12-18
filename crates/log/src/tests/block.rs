// SPDX-License-Identifier: BSD-3-Clause
//! IMU blocks (several steps in one frame).

use super::*;

fn imu_only(us: u64) -> LoggedStep {
    LoggedStep {
        t: ts(us),
        imu: alloc::vec![imu(us)],
        ..LoggedStep::default()
    }
}

fn block_of(steps: &[LoggedStep]) -> Vec<u8> {
    let mut b = BlockWriter::<8192>::new();
    for s in steps {
        b.push(s.t, &s.inputs()).unwrap();
    }
    b.finish().to_vec()
}

#[test]
fn a_block_gives_back_every_step_exactly() {
    let mut full = full_step();
    full.t = ts(10_000);
    let steps = [
        imu_only(9_000),
        full,
        LoggedStep {
            t: ts(11_000),
            ..LoggedStep::default()
        },
        imu_only(12_000),
    ];
    let bytes = block_of(&steps);
    let f = single_frame(&bytes);
    assert_eq!(f.kind, kind::BLOCK);
    assert_eq!(decode_block(f.payload).unwrap(), steps.to_vec());
}

#[test]
fn both_clip_flags_survive_a_block_and_a_step_frame() {
    // Schema 25 wrote `gyro_clipped` in STEP frames only; a replay from
    // blocks (the board's normal mode) lost it.
    let clipped = |us: u64, g: bool, a: bool| LoggedStep {
        t: ts(us),
        imu: alloc::vec![ImuSample {
            gyro_clipped: g,
            accel_clipped: a,
            ..imu(us)
        }],
        ..LoggedStep::default()
    };
    let steps = [
        clipped(1000, true, false),
        clipped(2000, false, true),
        clipped(3000, true, true),
        clipped(4000, false, false),
    ];
    let bytes = block_of(&steps);
    assert_eq!(
        decode_block(single_frame(&bytes).payload).unwrap(),
        steps.to_vec()
    );
    for s in &steps {
        let bytes = write_step_bytes(s);
        let f = single_frame(&bytes);
        assert_eq!(LoggedStep::decode(f.payload).unwrap(), *s);
    }
}

#[test]
fn an_imu_flags_byte_with_an_unknown_bit_is_refused() {
    let bytes = block_of(&[imu_only(1000)]);
    let f = single_frame(&bytes);
    let mut payload = f.payload.to_vec();
    // An IMU-only step: the item's flags byte is the payload's last.
    let last = payload.len() - 1;
    assert_eq!(payload[last], 0);
    payload[last] = 0x04;
    assert!(decode_block(&payload).is_err());
}

#[test]
fn a_block_is_smaller_than_one_frame_per_step() {
    let steps: Vec<LoggedStep> = (1..=50).map(|k| imu_only(1000 * k)).collect();
    let framed: usize = steps.iter().map(|s| write_step_bytes(s).len()).sum();
    let block = block_of(&steps).len();
    assert!(
        block * 10 < framed * 6,
        "block {block} B vs frames {framed} B"
    );
}

#[test]
fn a_full_block_refuses_a_step_and_stays_valid() {
    let mut b = BlockWriter::<120>::new();
    let mut k = 1;
    while b.push(ts(1000 * k), &imu_only(1000 * k).inputs()).is_ok() {
        k += 1;
    }
    let pushed = b.steps();
    let frame = b.finish().to_vec();
    let steps = decode_block(single_frame(&frame).payload).unwrap();
    assert_eq!(steps.len(), pushed as usize);
    assert_eq!(b.steps(), 0, "finish starts a new block");
}

#[test]
fn time_going_backwards_is_refused_in_a_block() {
    let mut b = BlockWriter::<512>::new();
    b.push(ts(2000), &imu_only(2000).inputs()).unwrap();
    assert!(b.push(ts(1000), &imu_only(1000).inputs()).is_err());
    assert_eq!(b.steps(), 1);
}

#[test]
fn an_empty_block_writes_nothing() {
    assert!(BlockWriter::<64>::new().finish().is_empty());
}

// ------------------------------------------- flight logs on storage (ADR-0013)
