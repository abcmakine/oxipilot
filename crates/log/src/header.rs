// SPDX-License-Identifier: BSD-3-Clause
//! The log header and its parameter table (schema 33).
//!
//! Up to schema 32 the `HEADER` frame carried the whole parameter table
//! (21 B a parameter), so the largest frame the firmware passes through its
//! buffers grew with every parameter (2048, 3072, 4096 B...). From schema 33
//! the table is written apart: the `HEADER` frame names how many entries
//! the table has and their CRC, and the entries follow it at once in
//! `PARAMS` frames of at most [`PARAMS_PER_FRAME`] entries each:
//!
//! ```text
//! HEADER  magic "OXIL" | schema: u16 | loop rate | seed | vehicle |
//!         compliance | param_count: u16 | params_crc: u32 |
//!         reset cause | board outputs | board functions | platform fault
//! PARAMS  first: u16 (index of its first entry) | n: u16 | n x (name, value)
//! ```
//!
//! `params_crc` is the CRC-32 of the entry bytes of all `PARAMS` frames in
//! order: a header is whole only when the count and the CRC match, so a
//! lost or foreign `PARAMS` frame leaves the log without a header (as a
//! damaged header frame did before), and two starts with different tables
//! never have the same `HEADER` frame. The frame size no longer depends on
//! the number of parameters.
//!
//! A log of schema 31 (and 32, the neural-network door) still reads: its
//! table is inline in the `HEADER` frame, where `param_count` stands now.

use crate::wire::{self, DecodeError, Reader, UnknownParams, Wire, Writer};
use crate::{EncodeError, MAGIC, SCHEMA_VERSION, crc32_update, kind, reads_schema, write_frame};
use core_autopilot::params::Params;
use core_types::{ComplianceConfig, ParamId, ParamValue};
use core_vehicle::Vehicle;
use oxi_params::Table as _;

/// The first schema whose header carries the parameter table in `PARAMS`
/// frames; the ones before it carry it inline.
pub const SPLIT_PARAMS_SINCE: u16 = 33;

/// Parameter entries in one `PARAMS` frame: 23 x 21 B + 4 B + 9 B of frame
/// = 496 B at most, within the 512 B of a step block or an `OUTPUTS` record.
pub const PARAMS_PER_FRAME: usize = 23;

/// The largest `PARAMS` frame: the entries, `first` and `n`, the framing.
/// A name is 16 bytes, a value at most 5 (a tag and four bytes).
pub const MAX_PARAMS_FRAME: usize = PARAMS_PER_FRAME * (16 + 5) + 4 + crate::FRAME_OVERHEAD;

/// The first record of the log: everything needed to rebuild the core in the same form.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LogHeader {
    /// Nominal frequency of the control loop, Hz.
    pub loop_rate_hz: f32,
    /// The RNG seed of the core.
    pub rng_seed: u64,
    /// The vehicle plug-in and its parameters.
    pub vehicle: Vehicle,
    /// Compliance module configuration (geofence, Remote ID policy).
    pub compliance: ComplianceConfig,
    /// Parameter values at start-up (in the `PARAMS` frames since
    /// schema 33).
    pub params: Params,
    /// Why the processor started (blocks arming after a fault reset).
    pub reset_cause: core_types::ResetCause,
    /// Outputs the board drives (0: not known).
    pub board_outputs: u8,
    /// The board file's default function of each output (0: not given;
    /// `Config::board_functions`, ADR-0048). Schema 28 (24..27: the frame
    /// positions of eight outputs).
    pub board_functions: [u16; core_autopilot::params::OUTPUTS],
    /// The platform found a fault at boot; arming is refused
    /// (`Config::platform_fault`). Schema 12.
    pub platform_fault: bool,
}

impl LogHeader {
    /// The schema version a header payload names, whatever it is (`None`:
    /// not a header, the magic bytes are missing). For a reader to say
    /// which version it refuses.
    #[must_use]
    pub fn schema_of(payload: &[u8]) -> Option<u16> {
        let mut r = Reader::new(payload);
        if r.bytes(4).ok()? != MAGIC {
            return None;
        }
        u16::get(&mut r).ok()
    }

    /// How many `PARAMS` frames follow this header's frame.
    #[must_use]
    pub const fn param_frames(&self) -> usize {
        Params::DEFS.len().div_ceil(PARAMS_PER_FRAME)
    }
}

/// The table's entry count as the header names it.
fn entry_count() -> u16 {
    u16::try_from(Params::DEFS.len()).unwrap_or(u16::MAX)
}

/// One entry: the name and the value at start-up (the default when the
/// table has none).
fn put_entry(p: &Params, i: usize, w: &mut Writer<'_>) {
    if let Some(d) = Params::DEFS.get(i) {
        ParamId::from_name(d.param.name).put(w);
        p.get(i).unwrap_or(d.param.default).put(w);
    }
}

/// The CRC-32 of every entry's bytes, in order: what the `PARAMS` frames
/// carry after their `first` and `n`.
fn table_crc(p: &Params) -> u32 {
    let mut crc = !0u32;
    for i in 0..Params::DEFS.len() {
        let mut b = [0u8; 32];
        let mut w = Writer::new(&mut b);
        put_entry(p, i, &mut w);
        let n = w.len();
        crc = crc32_update(crc, &b[..n]);
    }
    !crc
}

/// Writes the `HEADER` frame into `out`; returns the number of bytes
/// written. The parameter table follows in [`LogHeader::param_frames`]
/// `PARAMS` frames ([`write_params`]), written right after it; or write
/// the whole header with [`write_header_frames`].
///
/// # Errors
///
/// [`EncodeError::BufferTooSmall`] if the buffer is too small.
pub fn write_header(h: &LogHeader, out: &mut [u8]) -> Result<usize, EncodeError> {
    let crc = table_crc(&h.params);
    write_frame(kind::HEADER, out, |w| {
        w.bytes(&MAGIC);
        SCHEMA_VERSION.put(w);
        h.loop_rate_hz.put(w);
        h.rng_seed.put(w);
        h.vehicle.put(w);
        h.compliance.put(w);
        entry_count().put(w);
        crc.put(w);
        h.reset_cause.put(w);
        h.board_outputs.put(w);
        h.board_functions.put(w);
        h.platform_fault.put(w);
    })
}

/// Writes the `PARAMS` frame number `frame` (from 0) of the table `p` into
/// `out`; `Ok(0)` past the last one.
///
/// # Errors
///
/// [`EncodeError::BufferTooSmall`] if the buffer is too small
/// ([`MAX_PARAMS_FRAME`] always holds one).
pub fn write_params(p: &Params, frame: usize, out: &mut [u8]) -> Result<usize, EncodeError> {
    let first = frame.saturating_mul(PARAMS_PER_FRAME);
    let total = Params::DEFS.len();
    if first >= total {
        return Ok(0);
    }
    let n = (total - first).min(PARAMS_PER_FRAME);
    write_frame(kind::PARAMS, out, |w| {
        u16::try_from(first).unwrap_or(u16::MAX).put(w);
        u16::try_from(n).unwrap_or(u16::MAX).put(w);
        for i in first..first + n {
            put_entry(p, i, w);
        }
    })
}

/// Writes the whole header, its `HEADER` frame and then its `PARAMS`
/// frames, one at a time through `buf`, handing each to `emit`.
///
/// # Errors
///
/// [`EncodeError::BufferTooSmall`] if `buf` cannot hold one of them (the
/// frames before it were emitted).
pub fn write_header_frames(
    h: &LogHeader,
    buf: &mut [u8],
    mut emit: impl FnMut(&[u8]),
) -> Result<(), EncodeError> {
    let n = write_header(h, buf)?;
    emit(&buf[..n]);
    for k in 0..h.param_frames() {
        let n = write_params(&h.params, k, buf)?;
        emit(&buf[..n]);
    }
    Ok(())
}

/// A header being read: its frame arrived, its table has not all yet.
#[derive(Clone, Copy, Debug)]
struct Pending {
    header: LogHeader,
    count: u16,
    expected_crc: u32,
    crc: u32,
    seen: u16,
    unknown: UnknownParams,
}

/// Reads a header from its frames: the `HEADER` frame, then (schema 33 and
/// later) the `PARAMS` frames that follow it. No allocation.
///
/// Give it every `HEADER` frame ([`header`](Self::header)) and every
/// `PARAMS` frame ([`params`](Self::params)); each returns the header once
/// it is whole. A log of schema 31 or 32 is whole at its `HEADER` frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct HeaderReader {
    pending: Option<Pending>,
}

/// A whole header and the parameters it names that this build lacks
/// (ADR-0043: their values are dropped; a log with any is not re-run
/// bit-exact).
pub type ReadHeader = (LogHeader, UnknownParams);

impl HeaderReader {
    /// No header read.
    #[must_use]
    pub const fn new() -> Self {
        Self { pending: None }
    }

    /// A header frame arrived and waits for its `PARAMS` frames.
    #[must_use]
    pub const fn waiting(&self) -> bool {
        self.pending.is_some()
    }

    /// A `HEADER` payload. A header read before and not whole is dropped.
    ///
    /// # Errors
    ///
    /// A schema this build does not read, or missing magic bytes:
    /// [`DecodeError::BadHeader`]; a table value its parameter refuses:
    /// [`DecodeError::BadParam`]; a truncated or longer payload.
    pub fn header(&mut self, payload: &[u8]) -> Result<Option<ReadHeader>, DecodeError> {
        self.pending = None;
        let mut unknown = UnknownParams::default();
        let mut r = Reader::new(payload);
        if r.bytes(4)? != MAGIC {
            return Err(DecodeError::BadHeader);
        }
        let v = u16::get(&mut r)?;
        if !reads_schema(v) {
            return Err(DecodeError::BadHeader);
        }
        let loop_rate_hz = Wire::get(&mut r)?;
        let rng_seed = Wire::get(&mut r)?;
        let vehicle = Wire::get(&mut r)?;
        let compliance = Wire::get(&mut r)?;
        let (params, split) = if v < SPLIT_PARAMS_SINCE {
            (wire::get_params(&mut r, &mut unknown)?, None)
        } else {
            let count = u16::get(&mut r)?;
            let crc = u32::get(&mut r)?;
            (Params::DEFAULT, Some((count, crc)))
        };
        let header = LogHeader {
            loop_rate_hz,
            rng_seed,
            vehicle,
            compliance,
            params,
            reset_cause: Wire::get(&mut r)?,
            board_outputs: Wire::get(&mut r)?,
            board_functions: Wire::get(&mut r)?,
            platform_fault: Wire::get(&mut r)?,
        };
        r.finish()?;
        match split {
            Some((count, expected_crc)) if count > 0 => {
                self.pending = Some(Pending {
                    header,
                    count,
                    expected_crc,
                    crc: !0,
                    seen: 0,
                    unknown,
                });
                Ok(None)
            }
            // No entries: the CRC of no bytes.
            Some((_, crc)) if crc != 0 => Err(DecodeError::BadHeader),
            _ => Ok(Some((header, unknown))),
        }
    }

    /// A `PARAMS` payload: the next part of the waiting header's table.
    ///
    /// # Errors
    ///
    /// No header waits, or the frame is not the next part of its table, or
    /// the whole table's CRC differs: [`DecodeError::BadHeader`] (the
    /// header is dropped); a value its parameter refuses:
    /// [`DecodeError::BadParam`].
    pub fn params(&mut self, payload: &[u8]) -> Result<Option<ReadHeader>, DecodeError> {
        let Some(mut p) = self.pending.take() else {
            return Err(DecodeError::BadHeader);
        };
        let mut r = Reader::new(payload);
        let first = u16::get(&mut r)?;
        let n = u16::get(&mut r)?;
        if first != p.seen || n == 0 || u32::from(p.seen) + u32::from(n) > u32::from(p.count) {
            return Err(DecodeError::BadHeader);
        }
        for _ in 0..n {
            let id = ParamId::get(&mut r)?;
            let v = ParamValue::get(&mut r)?;
            wire::set_param(&mut p.header.params, id, v, &mut p.unknown)?;
        }
        r.finish()?;
        p.crc = crc32_update(p.crc, payload.get(4..).unwrap_or(&[]));
        p.seen += n;
        if p.seen < p.count {
            self.pending = Some(p);
            return Ok(None);
        }
        if !p.crc != p.expected_crc {
            return Err(DecodeError::BadHeader);
        }
        Ok(Some((p.header, p.unknown)))
    }
}

/// Reads the header at the start of `frames`: its `HEADER` frame and the
/// `PARAMS` frames that follow it; `frames` then stands at the first frame
/// after the header.
///
/// # Errors
///
/// The first frame is not a header, or the header is not whole:
/// [`DecodeError::BadHeader`]; otherwise as [`HeaderReader`].
pub fn read_header<'a>(
    frames: &mut impl Iterator<Item = crate::Frame<'a>>,
) -> Result<ReadHeader, DecodeError> {
    let mut reader = HeaderReader::new();
    let first = frames.next().ok_or(DecodeError::BadHeader)?;
    if first.kind != kind::HEADER {
        return Err(DecodeError::BadHeader);
    }
    if let Some(h) = reader.header(first.payload)? {
        return Ok(h);
    }
    for f in frames {
        if f.kind != kind::PARAMS {
            break;
        }
        if let Some(h) = reader.params(f.payload)? {
            return Ok(h);
        }
    }
    Err(DecodeError::BadHeader)
}

/// Decodes a header that is whole in its one frame: a schema 31 or 32 log,
/// or a table with no entries. For a header followed by `PARAMS` frames,
/// see [`HeaderReader`] or [`read_header`].
///
/// # Errors
///
/// As [`HeaderReader::header`]; a header that waits for `PARAMS` frames:
/// [`DecodeError::BadHeader`].
pub fn decode_whole_header(payload: &[u8]) -> Result<ReadHeader, DecodeError> {
    HeaderReader::new()
        .header(payload)?
        .ok_or(DecodeError::BadHeader)
}

#[cfg(test)]
mod tests;
