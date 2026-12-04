// SPDX-License-Identifier: BSD-3-Clause
//! The header and its parameter table in `PARAMS` frames.

use super::*;
use crate::{
    DecodeError, Frames, LoggedStep, MAX_FIRMWARE_FRAME, RECOMMENDED_BUF, crc32, reads_schema,
};
use alloc::vec::Vec;
use core_types::ResetCause;

fn header(vehicle: Vehicle, params: Params) -> LogHeader {
    LogHeader {
        loop_rate_hz: 1000.0,
        rng_seed: 0xDEAD_BEEF_0042,
        vehicle,
        compliance: ComplianceConfig::regulated(),
        params,
        reset_cause: ResetCause::Watchdog,
        board_outputs: 4,
        board_functions: [1, 4, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 33],
        platform_fault: true,
    }
}

fn hex() -> Vehicle {
    Vehicle::Multirotor(core_vehicle::MultirotorParams::reference_on(
        core_vehicle::Frame::HexX,
    ))
}

/// The header's frames, each as its own byte vector.
fn frames_of(h: &LogHeader) -> Vec<Vec<u8>> {
    let mut v = Vec::new();
    let mut buf = [0u8; RECOMMENDED_BUF];
    write_header_frames(h, &mut buf, |f| v.push(f.to_vec())).unwrap();
    v
}

fn payload(frame: &[u8]) -> &[u8] {
    &frame[5..frame.len() - 4]
}

/// Reads frames that are given as payloads (kind first).
fn read(frames: &[(u8, Vec<u8>)]) -> Result<ReadHeader, DecodeError> {
    read_header(&mut frames.iter().map(|(kind, payload)| crate::Frame {
        kind: *kind,
        payload,
    }))
}

fn parts(h: &LogHeader) -> Vec<(u8, Vec<u8>)> {
    frames_of(h)
        .iter()
        .map(|f| (f[2], payload(f).to_vec()))
        .collect()
}

#[test]
fn header_round_trips_through_its_frames() {
    let h = header(hex(), Params::DEFAULT);
    let bytes: Vec<u8> = frames_of(&h).concat();
    let mut frames = Frames::new(&bytes);
    assert_eq!(read_header(&mut frames), Ok((h, UnknownParams::default())));
    assert!(frames.next().is_none(), "the header reads to its end");
    assert_eq!((frames.damaged(), frames.erased()), (0, 0));
}

#[test]
fn a_plane_header_round_trips_with_its_airframe() {
    for a in &core_vehicle::airframe::AIRFRAMES {
        let v = Vehicle::from_plane(core_vehicle::PlaneParams::reference_on(a)).unwrap();
        let h = header(v, Params::DEFAULT);
        let frames = frames_of(&h);
        assert!(
            frames.iter().all(|f| f.len() <= MAX_FIRMWARE_FRAME),
            "{}",
            a.name
        );
        let bytes: Vec<u8> = frames.concat();
        let read = read_header(&mut Frames::new(&bytes)).map(|(h, _)| h);
        assert_eq!(read, Ok(h), "{}", a.name);
    }
}

#[test]
fn no_header_frame_grows_with_the_parameter_count() {
    // The firmware writes every frame through its buffer: a frame that
    // does not fit leaves the flight log without a header.
    let h = header(hex(), Params::DEFAULT);
    let frames = frames_of(&h);
    assert_eq!(frames.len(), 1 + h.param_frames());
    assert_eq!(frames[0][2], kind::HEADER);
    for f in &frames {
        assert!(
            f.len() <= MAX_FIRMWARE_FRAME,
            "a {} B header frame does not fit the firmware's {MAX_FIRMWARE_FRAME} B",
            f.len()
        );
    }
    for f in &frames[1..] {
        assert_eq!(f[2], kind::PARAMS);
        assert!(f.len() <= MAX_PARAMS_FRAME);
    }
    // Every frame but the last is full: one more parameter adds bytes to
    // the last frame or one more frame, never a larger frame.
    for f in &frames[1..frames.len() - 1] {
        assert_eq!(
            usize::from(u16::from_le_bytes([f[7], f[8]])),
            PARAMS_PER_FRAME
        );
    }
}

#[test]
fn a_different_schema_version_is_refused() {
    let mut p = parts(&header(hex(), Params::DEFAULT));
    p[0].1[4] = p[0].1[4].wrapping_add(1); // the version field
    assert_eq!(read(&p), Err(DecodeError::BadHeader));
}

#[test]
fn a_header_without_all_its_params_frames_is_no_header() {
    let full = parts(&header(hex(), Params::DEFAULT));
    // The last part lost.
    assert_eq!(read(&full[..full.len() - 1]), Err(DecodeError::BadHeader));
    // A part lost in the middle: the next one is not the next part.
    let mut gap = full.clone();
    gap.remove(1);
    assert_eq!(read(&gap), Err(DecodeError::BadHeader));
    // A step record where a part should be.
    let mut cut = full.clone();
    cut[2] = (kind::STEP, Vec::new());
    assert_eq!(read(&cut), Err(DecodeError::BadHeader));
    // A part with no header waiting for it.
    let mut r = HeaderReader::new();
    assert_eq!(r.params(&full[1].1), Err(DecodeError::BadHeader));
}

#[test]
fn params_frames_of_another_table_are_refused() {
    // The same header frame layout with another table's parts: the CRC
    // the header names does not match them.
    let mine = parts(&header(hex(), Params::DEFAULT));
    let mut other = Params::DEFAULT;
    other.rate.rp_p = 0.25;
    let theirs = parts(&header(hex(), other));
    assert_ne!(mine[0], theirs[0], "two tables, two header frames");
    let mut mixed = theirs.clone();
    mixed[0] = mine[0].clone();
    assert_eq!(read(&mixed), Err(DecodeError::BadHeader));
}

/// The parts of a header whose table has a non-default `RATE_RP_P` and the
/// name `STAB_TILT_MAX` replaced by `name`, the header's CRC made to match.
fn parts_naming(name: &str) -> Vec<(u8, Vec<u8>)> {
    let mut params = Params::DEFAULT;
    params.rate.rp_p = 0.25;
    let mut p = parts(&header(hex(), params));
    let old = ParamId::from_name("STAB_TILT_MAX");
    let crc_was = {
        let mut c = !0u32;
        for (_, b) in &p[1..] {
            c = crate::crc32_update(c, &b[4..]);
        }
        !c
    };
    let part = p
        .iter_mut()
        .skip(1)
        .find(|(_, b)| b.windows(16).any(|w| w == old.as_bytes()))
        .unwrap();
    let at = part
        .1
        .windows(16)
        .position(|w| w == old.as_bytes())
        .unwrap();
    part.1[at..at + 16].copy_from_slice(ParamId::from_name(name).as_bytes());
    let entries: Vec<u8> = p[1..].iter().flat_map(|(_, b)| b[4..].to_vec()).collect();
    let crc_now = crc32(&entries);
    let h = &mut p[0].1;
    let at = h
        .windows(4)
        .position(|w| w == crc_was.to_le_bytes())
        .unwrap();
    h[at..at + 4].copy_from_slice(&crc_now.to_le_bytes());
    p
}

#[test]
fn a_log_naming_a_parameter_this_build_lacks_decodes_and_says_so() {
    let (h, unknown) = read(&parts_naming("OLD_TILT_MAX")).unwrap();
    assert_eq!(unknown.count, 1);
    assert_eq!(unknown.first[0], Some(ParamId::from_name("OLD_TILT_MAX")));
    assert_eq!(unknown.first[1], None);
    // The known values are the log's; the missing one is this build's default.
    assert_eq!(h.params.rate.rp_p, 0.25);
    assert_eq!(
        h.params.stabilize.tilt_max_deg,
        Params::DEFAULT.stabilize.tilt_max_deg
    );
}

#[test]
fn a_log_value_its_parameter_refuses_is_a_decode_error() {
    // RATE_RP_P's name moved onto the entry of STAB_TILT_MAX (35, above
    // RATE_RP_P's maximum 0.6): the name is known, the value is not valid.
    assert_eq!(read(&parts_naming("RATE_RP_P")), Err(DecodeError::BadParam));
}

/// A log written by the build before the table left the header (schema
/// 31, commit 502ff7a): a header with the table inline (`RATE_RP_P` 0.25,
/// seed 0x31), then one `STEP` record.
const SCHEMA_31_LOG: &[u8] = include_bytes!("../../tests/data/schema31.oxl");

#[test]
fn a_schema_31_log_still_reads() {
    let mut frames = Frames::new(SCHEMA_31_LOG);
    let first = frames.next().unwrap();
    assert_eq!(first.kind, kind::HEADER);
    assert_eq!(LogHeader::schema_of(first.payload), Some(31));
    assert!(reads_schema(31));
    let (h, unknown) = decode_whole_header(first.payload).unwrap();
    assert_eq!(unknown.count, 0);
    assert_eq!(h.rng_seed, 0x31);
    assert_eq!(h.params.rate.rp_p, 0.25);
    assert_eq!(h.board_outputs, 4);
    // Its records are this build's.
    let step = frames.next().unwrap();
    assert_eq!(step.kind, kind::STEP);
    assert!(LoggedStep::decode(step.payload).is_ok());
    assert!(frames.next().is_none());
    assert_eq!(frames.damaged(), 0);
    // `read_header` reads it too, and stands at the step.
    let mut frames = Frames::new(SCHEMA_31_LOG);
    assert_eq!(read_header(&mut frames).map(|(h, _)| h.rng_seed), Ok(0x31));
    assert_eq!(frames.next().map(|f| f.kind), Some(kind::STEP));
}
