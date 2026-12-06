// SPDX-License-Identifier: BSD-3-Clause
//! Input-complete binary flight log (ADR-0006).
//!
//! The log carries enough **input** to run the core again: in the header the
//! `Autopilot` configuration (loop frequency, RNG seed, vehicle parameters,
//! the fixed compliance decision),
//! and at every step the time given to `step()` and the whole of `Inputs`.
//! `Outputs` is a separate record and can be thinned out; replay uses it only
//! for comparison.
//!
//! # Frame
//!
//! ```text
//! A5 4C | kind: u8 | length: u16 LE | payload | CRC-32 (kind+length+payload) LE
//! ```
//!
//! After a crash the log can be corrupt (a half-written last record, a
//! corrupted flash page). The decoder skips a corrupt frame, looks for the
//! next sync bytes and reports the number of bytes it skipped
//! ([`Frames::damaged`]); a single corrupt page does not make the rest of the
//! log unreadable.
//!
//! A log read back from flash is not one run of frames: a frame never
//! crosses an erase unit ([`store`]), so each unit ends in bytes that were
//! never written (`0xFF`). Those are counted apart ([`Frames::erased`]) and
//! are not damage.
//!
//! # Allocation
//!
//! Encoding is `no_std` and allocation-free: the caller gives a buffer.
//! Decoding step records into owned vectors ([`LoggedStep`]) is only for host
//! tools and is behind the `alloc` feature.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

#[cfg(any(feature = "alloc", test))]
extern crate alloc;
#[cfg(test)]
extern crate std;

pub mod block;
pub mod download;
pub mod header;
#[cfg(feature = "nn")]
pub mod nn_tail;
pub mod pace;
pub mod store;
pub mod wire;

use core_types::{Inputs, Outputs, Timestamp};
use wire::{Reader, Wire, Writer};

pub use header::{
    HeaderReader, LogHeader, MAX_PARAMS_FRAME, PARAMS_PER_FRAME, ReadHeader, SPLIT_PARAMS_SINCE,
    decode_whole_header, read_header, write_header, write_header_frames, write_params,
};
pub use wire::{DecodeError, UnknownParams};

/// Log schema version. Increased on every backward-incompatible change in the encoding.
/// 33: the header's parameter table moved into `PARAMS` frames
/// ([`header`]); the other records are schema 31's.
#[cfg(not(feature = "nn"))]
pub const SCHEMA_VERSION: u16 = 33;
/// 34: schema 33 with the neural-network door (ADR-0054), only in a build
/// with the `nn` feature: a `STEP` payload may end with
/// `Inputs::nn_result`, an `OUTPUTS` payload with the ports' status
/// ([`nn_tail`]). Without them the records are schema 33's, which such a
/// build also reads (32 was the door with the table inline).
#[cfg(feature = "nn")]
pub const SCHEMA_VERSION: u16 = 34;

/// The schema without the neural-network door, read by a build with it.
#[cfg(feature = "nn")]
pub const SCHEMA_VERSION_WITHOUT_NN: u16 = 33;

/// The last schema with the parameter table inline in the header (the
/// records are this build's otherwise), still read.
pub const SCHEMA_VERSION_INLINE_PARAMS: u16 = 31;

/// The firmware's buffer for one `OUTPUTS` record (both log modes encode
/// the outputs through it); a test keeps the largest record within it.
/// It was 300 bytes, which a step with a full event queue of long events
/// overflowed (that record was dropped); 512 holds the largest.
#[cfg(not(feature = "nn"))]
pub const MAX_OUTPUTS_FRAME: usize = 512;
/// As without the door, and the ports' status (5 x 20 B, ADR-0054).
#[cfg(feature = "nn")]
pub const MAX_OUTPUTS_FRAME: usize = 640;

/// The first four bytes of the header record.
pub const MAGIC: [u8; 4] = *b"OXIL";

/// Frame sync bytes.
pub const SYNC: [u8; 2] = [0xA5, 0x4C];

/// Sync + kind + length + CRC: the frame bytes other than the payload.
pub const FRAME_OVERHEAD: usize = 2 + 1 + 2 + 4;

/// The recommended buffer size for a single frame. An `Outputs` record is
/// ~800 bytes; the typical sensor payload in one step is far below that.
pub const RECOMMENDED_BUF: usize = 4096;
/// The largest frame the firmware passes through its log ring; a test
/// keeps every record the firmware writes below it. Up to schema 32 the
/// header with the whole parameter table was the largest and this grew
/// with the table (2048, 3072, 4096 B; 5120 with the network door, the
/// stopgap of ADR-0052 FW5); since schema 33 the table is in `PARAMS`
/// frames ([`MAX_PARAMS_FRAME`]) and the largest is an `OUTPUTS` record
/// ([`MAX_OUTPUTS_FRAME`]), whatever the parameter count.
pub const MAX_FIRMWARE_FRAME: usize = MAX_OUTPUTS_FRAME;

/// Record kinds. The numbers are part of the schema.
pub mod kind {
    /// [`crate::LogHeader`].
    pub const HEADER: u8 = 0;
    /// The time and `Inputs` of a `step()` call.
    pub const STEP: u8 = 1;
    /// The `Outputs` of that step (for comparison; can be thinned out).
    pub const OUTPUTS: u8 = 2;
    /// Consecutive steps in one frame, lossless (ADR-0013, [`crate::block`]).
    pub const BLOCK: u8 = 3;
    /// A logger note: inputs off, frames dropped (ADR-0013).
    pub const NOTE: u8 = 4;
    /// A part of the header's parameter table, right after the header
    /// (schema 33, [`crate::header`]).
    pub const PARAMS: u8 = 5;
}

/// Encoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EncodeError {
    /// The buffer cannot hold the record.
    BufferTooSmall,
    /// The payload or a slice exceeds the schema limit (`u16`).
    TooLarge,
}

/// Whether this build reads a log of schema `v`: its own, and schema 31
/// (the table inline in the header).
#[cfg(not(feature = "nn"))]
#[must_use]
pub const fn reads_schema(v: u16) -> bool {
    v == SCHEMA_VERSION || v == SCHEMA_VERSION_INLINE_PARAMS
}

/// Whether this build reads a log of schema `v`: its own, the one without
/// the door (whose records simply carry no tail), and both of these with
/// the table inline in the header (32, 31).
#[cfg(feature = "nn")]
#[must_use]
pub const fn reads_schema(v: u16) -> bool {
    v == SCHEMA_VERSION
        || v == SCHEMA_VERSION_WITHOUT_NN
        || v == 32
        || v == SCHEMA_VERSION_INLINE_PARAMS
}

/// Writes a step record (`t` and the whole of `Inputs`) into `out`.
///
/// # Errors
///
/// `BufferTooSmall` if the buffer is too small; `TooLarge` if a slice exceeds
/// 65535 elements.
pub fn write_step(t: Timestamp, input: &Inputs<'_>, out: &mut [u8]) -> Result<usize, EncodeError> {
    let lens = [
        input.imu.len(),
        input.mag.len(),
        input.baro.len(),
        input.gnss.len(),
        input.airspeed.len(),
        input.range.len(),
        input.battery.len(),
        input.commands.len(),
        input.params.len(),
        input.mission.map_or(0, <[_]>::len),
        input.fence.map_or(0, <[_]>::len),
        input.esc_rpm.len(),
    ];
    if lens.iter().any(|&n| u16::try_from(n).is_err()) {
        return Err(EncodeError::TooLarge);
    }
    write_frame(kind::STEP, out, |w| {
        t.put(w);
        put_slice(w, input.imu);
        put_slice(w, input.mag);
        put_slice(w, input.baro);
        put_slice(w, input.gnss);
        put_slice(w, input.airspeed);
        put_slice(w, input.range);
        input.rc.put(w);
        put_slice(w, input.commands);
        put_slice(w, input.params);
        input.remote_id.put(w);
        // The plans' tag: bit 0 a mission, bit 1 a fence plan (ADR-0057
        // NP6; a log without a fence plan reads as before it).
        (u8::from(input.mission.is_some()) | u8::from(input.fence.is_some()) << 1).put(w);
        if let Some(items) = input.mission {
            put_slice(w, items);
        }
        if let Some(items) = input.fence {
            put_slice(w, items);
        }
        input.motor_outputs_held.put(w);
        input.system_overloaded.put(w);
        put_slice(w, input.battery);
        put_slice(w, input.esc_rpm);
        input.gcs_heartbeat.put(w);
        // Schema 31: the network's result, only when there is one (the
        // record is otherwise schema 31's).
        #[cfg(feature = "nn")]
        if let Some(r) = input.nn_result {
            r.put(w);
        }
    })
}

/// Why the logger wrote a note.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum NoteReason {
    /// The flight ran out of room for inputs; outputs continue (ADR-0013).
    InputsOff = 1,
    /// The queue to the storage was full; `count` frames were lost.
    Dropped = 2,
}

/// Writes a `NOTE` frame (`reason`, `count`).
///
/// # Errors
/// [`EncodeError::BufferTooSmall`] when `out` is too small.
pub fn write_note(reason: NoteReason, count: u32, out: &mut [u8]) -> Result<usize, EncodeError> {
    write_frame(kind::NOTE, out, |w| {
        (reason as u8).put(w);
        count.put(w);
    })
}

/// Decodes a `NOTE` payload into `(reason code, count)`.
///
/// # Errors
/// A truncated or longer payload.
pub fn decode_note(payload: &[u8]) -> Result<(u8, u32), DecodeError> {
    let mut r = Reader::new(payload);
    let v = (u8::get(&mut r)?, u32::get(&mut r)?);
    r.finish()?;
    Ok(v)
}

/// Writes an `Outputs` record into `out`.
///
/// # Errors
///
/// [`EncodeError::BufferTooSmall`] if the buffer is too small.
pub fn write_outputs(o: &Outputs, out: &mut [u8]) -> Result<usize, EncodeError> {
    write_frame(kind::OUTPUTS, out, |w| {
        o.put(w);
        #[cfg(feature = "nn")]
        nn_tail::put(w, o);
    })
}

/// Decodes the payload of an `Outputs` record.
///
/// # Errors
///
/// A corrupt payload or one that does not match the schema.
pub fn decode_outputs(payload: &[u8]) -> Result<Outputs, DecodeError> {
    let mut r = Reader::new(payload);
    let o = Outputs::get(&mut r)?;
    #[cfg(feature = "nn")]
    let o = nn_tail::get(&mut r, o)?;
    r.finish()?;
    Ok(o)
}

fn put_slice<T: Wire>(w: &mut Writer<'_>, s: &[T]) {
    // The length was checked at the start of write_step.
    u16::try_from(s.len()).unwrap_or(u16::MAX).put(w);
    for v in s {
        v.put(w);
    }
}

pub(crate) fn write_frame(
    kind: u8,
    out: &mut [u8],
    f: impl FnOnce(&mut Writer<'_>),
) -> Result<usize, EncodeError> {
    let cap = out
        .len()
        .checked_sub(FRAME_OVERHEAD)
        .ok_or(EncodeError::BufferTooSmall)?;
    let n = {
        let mut w = Writer::new(&mut out[5..5 + cap]);
        f(&mut w);
        if w.overflowed() {
            return Err(EncodeError::BufferTooSmall);
        }
        w.len()
    };
    let len = u16::try_from(n).map_err(|_| EncodeError::TooLarge)?;
    out[..2].copy_from_slice(&SYNC);
    out[2] = kind;
    out[3..5].copy_from_slice(&len.to_le_bytes());
    let crc = crc32(&out[2..5 + n]);
    out[5 + n..9 + n].copy_from_slice(&crc.to_le_bytes());
    Ok(n + FRAME_OVERHEAD)
}

/// CRC-32 (IEEE 802.3, reflected 0xEDB88320), from a 1 KB table built at
/// compile time.
#[must_use]
pub fn crc32(data: &[u8]) -> u32 {
    // Table-driven (1 KB, built at compile time): the bitwise form cost
    // ~230 cycles per byte on the F405, ~0.5 ms per log block in the
    // control loop (measured); a table lookup is one step per byte.
    let mut crc = !0u32;
    for &b in data {
        crc = CRC32_TABLE[usize::from(crc.to_le_bytes()[0] ^ b)] ^ (crc >> 8);
    }
    !crc
}

/// One more piece of a CRC-32 computed in parts: start from `!0`, feed
/// every piece, and invert at the end ([`crc32`] of the whole). Apart from
/// [`crc32`], which is on the control step's path, so that path is not
/// moved.
pub(crate) fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc = CRC32_TABLE[usize::from(crc.to_le_bytes()[0] ^ b)] ^ (crc >> 8);
    }
    crc
}

/// CRC-32 (IEEE, reflected, polynomial 0xEDB88320) per low byte.
static CRC32_TABLE: [u32; 256] = {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        #[allow(clippy::cast_possible_truncation, reason = "i < 256")]
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
};

/// A validated frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Frame<'a> {
    /// Record kind ([`kind`]).
    pub kind: u8,
    /// The payload whose CRC was validated.
    pub payload: &'a [u8],
}

/// Iterates over the frames in a log byte sequence; skips what is not a
/// frame and counts it: erased flash apart from damage.
pub struct Frames<'a> {
    buf: &'a [u8],
    pos: usize,
    erased: usize,
    damaged: usize,
    /// A byte that is not erased flash was skipped since the last valid
    /// frame: the rest of this gap is damage whatever its value.
    gap_damaged: bool,
}

impl<'a> Frames<'a> {
    /// A new iterator.
    #[must_use]
    pub const fn new(buf: &'a [u8]) -> Self {
        Self {
            buf,
            pos: 0,
            erased: 0,
            damaged: 0,
            gap_damaged: false,
        }
    }

    /// Bytes skipped so far because they belong to no valid frame and are
    /// not erased flash.
    ///
    /// If it is not zero, the log is corrupt or incomplete; replay reports
    /// this and does not pass silently.
    #[must_use]
    pub const fn damaged(&self) -> usize {
        self.damaged
    }

    /// Erased bytes (`0xFF`) skipped so far: the unwritten end of a storage
    /// unit in a log read back from flash ([`store`]). Not damage.
    ///
    /// Only a run of `0xFF` that starts where a frame ended (or at the
    /// start of the bytes) counts. A `0xFF` after a byte that was neither a
    /// frame nor erased is part of the damage: flash does not go back to
    /// erased in the middle of written bytes.
    #[must_use]
    pub const fn erased(&self) -> usize {
        self.erased
    }

    /// Skips `n` bytes that belong to no frame.
    fn skip(&mut self, n: usize) {
        for _ in 0..n {
            let Some(&b) = self.buf.get(self.pos) else {
                return;
            };
            if b == 0xFF && !self.gap_damaged {
                self.erased += 1;
            } else {
                self.damaged += 1;
                self.gap_damaged = true;
            }
            self.pos += 1;
        }
    }
}

impl<'a> Iterator for Frames<'a> {
    type Item = Frame<'a>;

    fn next(&mut self) -> Option<Frame<'a>> {
        loop {
            let rest = self.buf.get(self.pos..)?;
            if rest.len() < FRAME_OVERHEAD {
                self.skip(rest.len());
                return None;
            }
            if rest[..2] != SYNC {
                self.skip(1);
                continue;
            }
            let len = usize::from(u16::from_le_bytes([rest[3], rest[4]]));
            let end = len + FRAME_OVERHEAD;
            let Some(frame) = rest.get(..end) else {
                // An incomplete frame or a corrupt length field.
                self.skip(1);
                continue;
            };
            let mut stored = [0u8; 4];
            stored.copy_from_slice(&frame[5 + len..]);
            if crc32(&frame[2..5 + len]) != u32::from_le_bytes(stored) {
                self.skip(1);
                continue;
            }
            self.pos += end;
            self.gap_damaged = false;
            return Some(Frame {
                kind: frame[2],
                payload: &frame[5..5 + len],
            });
        }
    }
}

#[cfg(any(feature = "alloc", test))]
mod owned {
    use super::{DecodeError, Inputs, Reader, Timestamp, Wire};
    use alloc::vec::Vec;
    use core_types::{
        AirspeedSample, BaroSample, BatterySample, EscRpmSample, FenceItem, GnssFix, ImuSample,
        MagSample, MissionItem, ParamUpdate, RangeSample, RcInput, RemoteIdReport, StampedCommand,
    };

    /// A decoded step record: the owned counterpart of `Inputs`.
    #[derive(Clone, PartialEq, Debug, Default)]
    pub struct LoggedStep {
        /// The time given to `step()`.
        pub t: Timestamp,
        /// IMU samples.
        pub imu: Vec<ImuSample>,
        /// Magnetometer samples.
        pub mag: Vec<MagSample>,
        /// Barometer samples.
        pub baro: Vec<BaroSample>,
        /// GNSS fixes.
        pub gnss: Vec<GnssFix>,
        /// Airspeed samples.
        pub airspeed: Vec<AirspeedSample>,
        /// Range samples.
        pub range: Vec<RangeSample>,
        /// The RC frame.
        pub rc: Option<RcInput>,
        /// Commands.
        pub commands: Vec<StampedCommand>,
        /// Parameter changes.
        pub params: Vec<ParamUpdate>,
        /// Remote ID transmitter report.
        pub remote_id: Option<RemoteIdReport>,
        /// Mission upload (`Some(vec![])` clears).
        pub mission: Option<Vec<MissionItem>>,
        /// Fence plan (`Some(vec![])` clears; ADR-0057 NP6).
        pub fence: Option<Vec<FenceItem>>,
        /// The platform held the motor outputs (schema 13).
        pub motor_outputs_held: bool,
        /// The platform's control loop was overloaded (schema 14).
        pub system_overloaded: bool,
        /// Battery monitor samples (schema 16).
        pub battery: Vec<BatterySample>,
        /// ESC motor speed replies (schema 20).
        pub esc_rpm: Vec<EscRpmSample>,
        /// A ground-station heartbeat arrived (schema 22).
        pub gcs_heartbeat: bool,
        /// A neural network's result (schema 32, ADR-0054).
        #[cfg(feature = "nn")]
        pub nn_result: Option<core_types::nn::NnResult>,
    }

    impl LoggedStep {
        /// Decodes the payload of a step record.
        ///
        /// # Errors
        ///
        /// A corrupt payload or one that does not match the schema.
        pub fn decode(payload: &[u8]) -> Result<Self, DecodeError> {
            let mut r = Reader::new(payload);
            let plans: u8;
            let s = Self {
                t: Wire::get(&mut r)?,
                imu: get_vec(&mut r)?,
                mag: get_vec(&mut r)?,
                baro: get_vec(&mut r)?,
                gnss: get_vec(&mut r)?,
                airspeed: get_vec(&mut r)?,
                range: get_vec(&mut r)?,
                rc: Wire::get(&mut r)?,
                commands: get_vec(&mut r)?,
                params: get_vec(&mut r)?,
                remote_id: Wire::get(&mut r)?,
                mission: match u8::get(&mut r)? {
                    t if t > 3 => return Err(DecodeError::BadTag(t)),
                    t => {
                        plans = t;
                        if t & 1 == 0 {
                            None
                        } else {
                            Some(get_vec(&mut r)?)
                        }
                    }
                },
                fence: if plans & 2 == 0 {
                    None
                } else {
                    Some(get_vec(&mut r)?)
                },
                motor_outputs_held: Wire::get(&mut r)?,
                system_overloaded: Wire::get(&mut r)?,
                battery: get_vec(&mut r)?,
                esc_rpm: get_vec(&mut r)?,
                gcs_heartbeat: Wire::get(&mut r)?,
                #[cfg(feature = "nn")]
                nn_result: if r.at_end() {
                    None
                } else {
                    Some(Wire::get(&mut r)?)
                },
            };
            r.finish()?;
            Ok(s)
        }

        /// The input to give to `step()`.
        #[must_use]
        pub fn inputs(&self) -> Inputs<'_> {
            Inputs {
                imu: &self.imu,
                mag: &self.mag,
                baro: &self.baro,
                gnss: &self.gnss,
                airspeed: &self.airspeed,
                range: &self.range,
                battery: &self.battery,
                rc: self.rc,
                commands: &self.commands,
                params: &self.params,
                remote_id: self.remote_id,
                mission: self.mission.as_deref(),
                fence: self.fence.as_deref(),
                motor_outputs_held: self.motor_outputs_held,
                system_overloaded: self.system_overloaded,
                esc_rpm: &self.esc_rpm,
                gcs_heartbeat: self.gcs_heartbeat,
                #[cfg(feature = "nn")]
                nn_result: self.nn_result,
            }
        }
    }

    fn get_vec<T: Wire>(r: &mut Reader<'_>) -> Result<Vec<T>, DecodeError> {
        let n = usize::from(u16::get(r)?);
        let mut v = Vec::with_capacity(n);
        for _ in 0..n {
            v.push(T::get(r)?);
        }
        Ok(v)
    }
}

pub use block::BlockWriter;
#[cfg(any(feature = "alloc", test))]
pub use block::decode_block;
#[cfg(any(feature = "alloc", test))]
pub use owned::LoggedStep;

#[cfg(test)]
mod tests;
