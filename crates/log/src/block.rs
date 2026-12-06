// SPDX-License-Identifier: BSD-3-Clause
//! Step blocks (ADR-0013): many `step()` records in one frame, lossless.
//!
//! A `STEP` frame costs 9 bytes of framing per step and stores every time
//! as a full `u64` and every empty input list as a two-byte length. A
//! `BLOCK` frame carries consecutive steps with one sync, length and CRC:
//!
//! ```text
//! t0: u64 µs                       time of the first step
//! per step:
//!   dt: varint µs                  since the previous step (0 for the first)
//!   mask: u16                      which inputs are present (bits below)
//!   for each present list: count varint, then the items
//!   (bits 11, motor outputs held, 12, system overloaded, and 15, a
//!   ground-station heartbeat, have no payload: the bit is the value;
//!   bit 13, battery samples, and bit 14, ESC rpm replies, are lists
//!   written last, in that order)
//!   IMU items: t as a zigzag varint relative to the step time, then id,
//!              gyro, accel and temperature as in `STEP`, then one flags
//!              byte (schema 26): bit 0 `gyro_clipped`, bit 1
//!              `accel_clipped`, the other bits zero; other items exactly
//!              as in `STEP`
//! ```
//!
//! Sample values are written unchanged, so a replay from blocks is exactly
//! the replay from `STEP` frames. Frames end a block whenever an `OUTPUTS`
//! record follows, which then belongs to the block's last step.

use core_types::{ImuSample, Inputs, Timestamp};

#[cfg(any(feature = "alloc", test))]
use crate::wire::{DecodeError, Reader};
use crate::wire::{Wire, Writer};
use crate::{EncodeError, FRAME_OVERHEAD, SYNC, crc32, kind};

const IMU: u16 = 1 << 0;
const MAG: u16 = 1 << 1;
const BARO: u16 = 1 << 2;
const GNSS: u16 = 1 << 3;
const AIRSPEED: u16 = 1 << 4;
const RANGE: u16 = 1 << 5;
const COMMANDS: u16 = 1 << 6;
const PARAMS: u16 = 1 << 7;
const MISSION: u16 = 1 << 8;
const RC: u16 = 1 << 9;
const REMOTE_ID: u16 = 1 << 10;
/// `Inputs::motor_outputs_held` (schema 13); no payload.
const HELD: u16 = 1 << 11;
/// `Inputs::system_overloaded` (schema 14); no payload.
const OVERLOADED: u16 = 1 << 12;
/// `Inputs::battery` (schema 16); a list, written after the others.
const BATTERY: u16 = 1 << 13;
/// `Inputs::esc_rpm` (schema 20); a list, written after the battery.
const ESC_RPM: u16 = 1 << 14;
/// `Inputs::gcs_heartbeat` (schema 22); no payload. The last free bit:
/// another input needs a wider mask (a schema change).
const GCS_HEARTBEAT: u16 = 1 << 15;

/// IMU item flags byte (schema 26): `ImuSample::gyro_clipped`.
const IMU_GYRO_CLIPPED: u8 = 1 << 0;
/// IMU item flags byte (schema 26): `ImuSample::accel_clipped`.
const IMU_ACCEL_CLIPPED: u8 = 1 << 1;

pub(crate) fn put_varint(w: &mut Writer<'_>, mut v: u64) {
    loop {
        #[allow(clippy::cast_possible_truncation, reason = "low 7 bits")]
        let b = (v & 0x7F) as u8;
        v >>= 7;
        if v == 0 {
            w.bytes(&[b]);
            return;
        }
        w.bytes(&[b | 0x80]);
    }
}

#[cfg(any(feature = "alloc", test))]
pub(crate) fn get_varint(r: &mut Reader<'_>) -> Result<u64, DecodeError> {
    let mut v = 0u64;
    for shift in (0..64).step_by(7) {
        let b = r.bytes(1)?[0];
        v |= u64::from(b & 0x7F) << shift;
        if b & 0x80 == 0 {
            return Ok(v);
        }
    }
    Err(DecodeError::BadTag(0xFF))
}

const fn zigzag(v: i64) -> u64 {
    #[allow(clippy::cast_sign_loss, reason = "zigzag encoding")]
    let z = ((v << 1) ^ (v >> 63)) as u64;
    z
}

#[cfg(any(feature = "alloc", test))]
const fn unzigzag(z: u64) -> i64 {
    #[allow(clippy::cast_possible_wrap, reason = "zigzag decoding")]
    let v = ((z >> 1) as i64) ^ -((z & 1) as i64);
    v
}

fn mask_of(i: &Inputs<'_>) -> u16 {
    let mut m = 0;
    for (bit, empty) in [
        (IMU, i.imu.is_empty()),
        (MAG, i.mag.is_empty()),
        (BARO, i.baro.is_empty()),
        (GNSS, i.gnss.is_empty()),
        (AIRSPEED, i.airspeed.is_empty()),
        (RANGE, i.range.is_empty()),
        (COMMANDS, i.commands.is_empty()),
        (PARAMS, i.params.is_empty()),
        (MISSION, i.mission.is_none()),
        (RC, i.rc.is_none()),
        (REMOTE_ID, i.remote_id.is_none()),
        (HELD, !i.motor_outputs_held),
        (OVERLOADED, !i.system_overloaded),
        (BATTERY, i.battery.is_empty()),
        (ESC_RPM, i.esc_rpm.is_empty()),
        (GCS_HEARTBEAT, !i.gcs_heartbeat),
    ] {
        if !empty {
            m |= bit;
        }
    }
    m
}

fn put_list<T: Wire>(w: &mut Writer<'_>, items: &[T]) {
    put_varint(w, items.len() as u64);
    for v in items {
        v.put(w);
    }
}

fn put_imu(w: &mut Writer<'_>, t: Timestamp, s: &ImuSample) {
    #[allow(clippy::cast_possible_wrap, reason = "µs timestamps fit i64")]
    let d = s.t.as_micros() as i64 - t.as_micros() as i64;
    put_varint(w, zigzag(d));
    s.id.put(w);
    s.gyro_rps.put(w);
    s.accel_mps2.put(w);
    s.temp_c.put(w);
    // Until schema 25 the flag was not written here (a replay from blocks
    // lost the gyro's clip); one byte carries both since 26.
    let flags = if s.gyro_clipped { IMU_GYRO_CLIPPED } else { 0 }
        | if s.accel_clipped {
            IMU_ACCEL_CLIPPED
        } else {
            0
        };
    flags.put(w);
}

/// Builds `BLOCK` frames step by step in its own `N`-byte buffer (the
/// frame budget). After [`Self::finish`] it starts a new block.
pub struct BlockWriter<const N: usize> {
    out: [u8; N],
    /// Payload bytes written (after the 5-byte frame head).
    n: usize,
    last_t: Option<Timestamp>,
    steps: u32,
}

impl<const N: usize> Default for BlockWriter<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> BlockWriter<N> {
    /// An empty block.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            out: [0; N],
            n: 0,
            last_t: None,
            steps: 0,
        }
    }

    /// Steps in the block.
    #[must_use]
    pub const fn steps(&self) -> u32 {
        self.steps
    }

    /// Appends one step. On `Err` the block is unchanged (full: finish it
    /// and start a new one).
    ///
    /// # Errors
    /// [`EncodeError::BufferTooSmall`] when the step does not fit;
    /// [`EncodeError::TooLarge`] when time went backwards or the block
    /// would exceed the frame length limit.
    pub fn push(&mut self, t: Timestamp, i: &Inputs<'_>) -> Result<(), EncodeError> {
        // Nor for a fence plan (ADR-0057 NP6): such a step, as rare as a
        // plan upload, goes in a `STEP` frame.
        if i.fence.is_some() {
            return Err(EncodeError::TooLarge);
        }
        // A block's mask has no free bit for a network's result: such a
        // step goes in a `STEP` frame (ADR-0054; the firmware's writer
        // does that in stage NNb).
        #[cfg(feature = "nn")]
        if i.nn_result.is_some() {
            return Err(EncodeError::TooLarge);
        }
        let cap = self
            .out
            .len()
            .checked_sub(FRAME_OVERHEAD)
            .ok_or(EncodeError::BufferTooSmall)?
            .min(usize::from(u16::MAX));
        let start = 5 + self.n;
        let room = cap.saturating_sub(self.n);
        let mut w = Writer::new(&mut self.out[start..start + room]);
        match self.last_t {
            None => t.as_micros().put(&mut w),
            Some(prev) if t >= prev => put_varint(&mut w, t.as_micros() - prev.as_micros()),
            Some(_) => return Err(EncodeError::TooLarge),
        }
        if self.last_t.is_none() {
            put_varint(&mut w, 0);
        }
        mask_of(i).put(&mut w);
        if !i.imu.is_empty() {
            put_varint(&mut w, i.imu.len() as u64);
            for s in i.imu {
                put_imu(&mut w, t, s);
            }
        }
        for (present, list) in [
            (!i.mag.is_empty(), Some(Lists::Mag(i.mag))),
            (!i.baro.is_empty(), Some(Lists::Baro(i.baro))),
            (!i.gnss.is_empty(), Some(Lists::Gnss(i.gnss))),
            (!i.airspeed.is_empty(), Some(Lists::Airspeed(i.airspeed))),
            (!i.range.is_empty(), Some(Lists::Range(i.range))),
            (!i.commands.is_empty(), Some(Lists::Commands(i.commands))),
            (!i.params.is_empty(), Some(Lists::Params(i.params))),
        ] {
            if let (true, Some(l)) = (present, list) {
                l.put(&mut w);
            }
        }
        if let Some(m) = i.mission {
            put_list(&mut w, m);
        }
        if let Some(rc) = i.rc {
            rc.put(&mut w);
        }
        if let Some(r) = i.remote_id {
            r.put(&mut w);
        }
        if !i.battery.is_empty() {
            put_list(&mut w, i.battery);
        }
        if !i.esc_rpm.is_empty() {
            put_list(&mut w, i.esc_rpm);
        }
        if w.overflowed() {
            return Err(EncodeError::BufferTooSmall);
        }
        self.n += w.len();
        self.last_t = Some(t);
        self.steps += 1;
        Ok(())
    }

    /// Closes the block: the encoded frame (empty when there were no
    /// steps). The writer then starts a new block.
    pub fn finish(&mut self) -> &[u8] {
        if self.steps == 0 {
            return &[];
        }
        let n = self.n;
        self.n = 0;
        self.last_t = None;
        self.steps = 0;
        self.out[..2].copy_from_slice(&SYNC);
        self.out[2] = kind::BLOCK;
        // `push` keeps `n` within `u16`.
        self.out[3..5].copy_from_slice(&u16::try_from(n).unwrap_or(u16::MAX).to_le_bytes());
        let crc = crc32(&self.out[2..5 + n]);
        self.out[5 + n..9 + n].copy_from_slice(&crc.to_le_bytes());
        &self.out[..n + FRAME_OVERHEAD]
    }
}

/// The non-IMU lists, written exactly as in `STEP` frames.
enum Lists<'a> {
    Mag(&'a [core_types::MagSample]),
    Baro(&'a [core_types::BaroSample]),
    Gnss(&'a [core_types::GnssFix]),
    Airspeed(&'a [core_types::AirspeedSample]),
    Range(&'a [core_types::RangeSample]),
    Commands(&'a [core_types::StampedCommand]),
    Params(&'a [core_types::ParamUpdate]),
}

impl Lists<'_> {
    fn put(&self, w: &mut Writer<'_>) {
        match self {
            Self::Mag(s) => put_list(w, s),
            Self::Baro(s) => put_list(w, s),
            Self::Gnss(s) => put_list(w, s),
            Self::Airspeed(s) => put_list(w, s),
            Self::Range(s) => put_list(w, s),
            Self::Commands(s) => put_list(w, s),
            Self::Params(s) => put_list(w, s),
        }
    }
}

#[cfg(any(feature = "alloc", test))]
pub use decode::decode_block;

#[cfg(any(feature = "alloc", test))]
mod decode {
    use alloc::vec::Vec;

    use core_types::{ImuSample, Timestamp, Vec3};

    use super::{
        AIRSPEED, BARO, BATTERY, COMMANDS, ESC_RPM, GCS_HEARTBEAT, GNSS, HELD, IMU,
        IMU_ACCEL_CLIPPED, IMU_GYRO_CLIPPED, MAG, MISSION, OVERLOADED, PARAMS, RANGE, RC,
        REMOTE_ID, get_varint, unzigzag,
    };
    use crate::LoggedStep;
    use crate::wire::{DecodeError, Reader, Wire};

    fn get_list<T: Wire>(r: &mut Reader<'_>) -> Result<Vec<T>, DecodeError> {
        let n = usize::try_from(get_varint(r)?).map_err(|_| DecodeError::Truncated)?;
        let mut v = Vec::with_capacity(n.min(256));
        for _ in 0..n {
            v.push(T::get(r)?);
        }
        Ok(v)
    }

    /// Every step of a `BLOCK` payload, in order.
    ///
    /// # Errors
    /// Truncated or malformed payload.
    pub fn decode_block(payload: &[u8]) -> Result<Vec<LoggedStep>, DecodeError> {
        let mut r = Reader::new(payload);
        let mut t = u64::get(&mut r)?;
        let mut steps = Vec::new();
        while r.finish().is_err() {
            t = t
                .checked_add(get_varint(&mut r)?)
                .ok_or(DecodeError::Truncated)?;
            let step_t = Timestamp::from_micros(t);
            // Every bit of the mask is in use (schema 22), so none is
            // unknown; an older schema is refused at the header.
            let mask = u16::get(&mut r)?;
            let mut s = LoggedStep {
                t: step_t,
                ..LoggedStep::default()
            };
            if mask & IMU != 0 {
                let n = get_varint(&mut r)?;
                for _ in 0..n {
                    let d = unzigzag(get_varint(&mut r)?);
                    let st = t.checked_add_signed(d).ok_or(DecodeError::Truncated)?;
                    let id = Wire::get(&mut r)?;
                    let gyro_rps = Vec3::get(&mut r)?;
                    let accel_mps2 = Vec3::get(&mut r)?;
                    let temp_c = f32::get(&mut r)?;
                    let flags = u8::get(&mut r)?;
                    if flags & !(IMU_GYRO_CLIPPED | IMU_ACCEL_CLIPPED) != 0 {
                        return Err(DecodeError::BadTag(flags));
                    }
                    s.imu.push(ImuSample {
                        t: Timestamp::from_micros(st),
                        id,
                        gyro_rps,
                        accel_mps2,
                        temp_c,
                        gyro_clipped: flags & IMU_GYRO_CLIPPED != 0,
                        accel_clipped: flags & IMU_ACCEL_CLIPPED != 0,
                    });
                }
            }
            if mask & MAG != 0 {
                s.mag = get_list(&mut r)?;
            }
            if mask & BARO != 0 {
                s.baro = get_list(&mut r)?;
            }
            if mask & GNSS != 0 {
                s.gnss = get_list(&mut r)?;
            }
            if mask & AIRSPEED != 0 {
                s.airspeed = get_list(&mut r)?;
            }
            if mask & RANGE != 0 {
                s.range = get_list(&mut r)?;
            }
            if mask & COMMANDS != 0 {
                s.commands = get_list(&mut r)?;
            }
            if mask & PARAMS != 0 {
                s.params = get_list(&mut r)?;
            }
            if mask & MISSION != 0 {
                s.mission = Some(get_list(&mut r)?);
            }
            if mask & RC != 0 {
                s.rc = Some(Wire::get(&mut r)?);
            }
            if mask & REMOTE_ID != 0 {
                s.remote_id = Some(Wire::get(&mut r)?);
            }
            s.motor_outputs_held = mask & HELD != 0;
            s.system_overloaded = mask & OVERLOADED != 0;
            s.gcs_heartbeat = mask & GCS_HEARTBEAT != 0;
            if mask & BATTERY != 0 {
                s.battery = get_list(&mut r)?;
            }
            if mask & ESC_RPM != 0 {
                s.esc_rpm = get_list(&mut r)?;
            }
            steps.push(s);
        }
        Ok(steps)
    }
}
