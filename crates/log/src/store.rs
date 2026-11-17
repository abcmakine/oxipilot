// SPDX-License-Identifier: GPL-3.0-or-later
//! Flight logs on a block storage (ADR-0013): the writer policy and the
//! reader, over the HAL's `Storage` (`Region::Log`), for any medium that
//! erases in blocks (SPI NOR, internal flash; an SD backend fits too).
//!
//! The region is a ring of erase **units**. Each unit starts with a 16-byte
//! head (`OXLU`, flight number, sequence number, flags); log frames follow
//! and never cross a unit (the rest of a unit stays erased, `0xFF`, which a
//! frame reader skips).
//!
//! - Every boot is a new **flight**, number = highest found + 1. It starts in
//!   the unit after the previous flight's last one, so the **oldest flights
//!   are erased first** (never the current flight).
//! - A flight writes everything until only `tail_units` units are left
//!   before it would reach its own first unit. Then it keeps **inputs off**
//!   and writes the remaining frames (outputs, notes) into those last units
//!   as a ring: the start of the flight (replayable) and its end (a crash)
//!   are both kept. Every tail unit starts with a `NOTE` (inputs off, and
//!   how many input frames were dropped so far).
//! - Writing goes through an I/O task; the control loop never calls this.

use oxi_hal::storage::{Region, Storage};

use crate::{FRAME_OVERHEAD, NoteReason, write_note};

/// Magic of a unit head.
pub const UNIT_MAGIC: [u8; 4] = *b"OXLU";
/// Bytes of a unit head.
pub const UNIT_HEAD: u32 = 16;
/// Head flag: the unit belongs to the outputs-only tail ring.
const FLAG_TAIL: u8 = 1;

/// A unit head as stored.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct UnitHead {
    /// Flight number (1, 2, ...).
    pub flight: u32,
    /// Order of the unit within its flight (0, 1, ...; keeps growing in the
    /// tail ring).
    pub seq: u32,
    /// Part of the outputs-only tail.
    pub tail: bool,
}

fn encode_head(h: UnitHead) -> [u8; UNIT_HEAD as usize] {
    let mut b = [0xFF; UNIT_HEAD as usize];
    b[..4].copy_from_slice(&UNIT_MAGIC);
    b[4..8].copy_from_slice(&h.flight.to_le_bytes());
    b[8..12].copy_from_slice(&h.seq.to_le_bytes());
    b[12] = if h.tail { FLAG_TAIL } else { 0 };
    b
}

fn decode_head(b: &[u8; UNIT_HEAD as usize]) -> Option<UnitHead> {
    if b[..4] != UNIT_MAGIC {
        return None;
    }
    Some(UnitHead {
        flight: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        seq: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
        tail: b[12] & FLAG_TAIL != 0,
    })
}

/// Reads the head of unit `u` (None: erased or not a log unit).
///
/// # Errors
/// The storage's read error.
pub fn read_head<S: Storage>(
    s: &mut S,
    unit_size: u32,
    u: u32,
) -> Result<Option<UnitHead>, S::Error> {
    let mut b = [0u8; UNIT_HEAD as usize];
    s.read(Region::Log, u * unit_size, &mut b)?;
    Ok(decode_head(&b))
}

/// What happened to an appended frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Appended {
    /// Written.
    Written,
    /// Not written: an input frame after the flight ran out of room for
    /// inputs (counted).
    InputsOff,
    /// Not written: the frame is larger than a unit can hold.
    TooLarge,
}

/// The writer of the current flight.
pub struct FlightWriter<S: Storage> {
    s: S,
    unit_size: u32,
    units: u32,
    tail_units: u32,
    flight: u32,
    first: u32,
    cur: u32,
    pos: u32,
    seq: u32,
    /// `Some(start)` once inputs are off: the tail ring is
    /// `start .. start + tail_len` (mod `units`).
    tail: Option<(u32, u32)>,
    inputs_dropped: u32,
}

impl<S: Storage> FlightWriter<S> {
    /// Opens a new flight on `s`: scans the unit heads, picks the next
    /// flight number and erases its first unit. `tail_units` units are kept
    /// for the outputs-only end of a long flight (at least 1).
    ///
    /// # Errors
    /// The storage's errors; a region smaller than `tail_units + 2` units
    /// is refused as [`None`] in the result.
    pub fn open(mut s: S, tail_units: u32) -> Result<Option<Self>, S::Error> {
        let unit_size = s.erase_size(Region::Log);
        if unit_size <= UNIT_HEAD {
            return Ok(None);
        }
        let units = s.capacity(Region::Log) / unit_size;
        let tail_units = tail_units.max(1);
        if units < tail_units + 2 {
            return Ok(None);
        }
        // The last unit written: highest flight, then highest sequence.
        let mut last: Option<(u32, u32, u32)> = None;
        for u in 0..units {
            if let Some(h) = read_head(&mut s, unit_size, u)? {
                let newer = last.is_none_or(|(f, q, _)| (h.flight, h.seq) > (f, q));
                if newer {
                    last = Some((h.flight, h.seq, u));
                }
            }
        }
        let (flight, first) = match last {
            Some((f, _, u)) => (f.wrapping_add(1).max(1), (u + 1) % units),
            None => (1, 0),
        };
        let mut w = Self {
            s,
            unit_size,
            units,
            tail_units,
            flight,
            first,
            cur: first,
            pos: UNIT_HEAD,
            seq: 0,
            tail: None,
            inputs_dropped: 0,
        };
        w.start_unit(false)?;
        Ok(Some(w))
    }

    /// This flight's number.
    #[must_use]
    pub const fn flight(&self) -> u32 {
        self.flight
    }

    /// Whether inputs are still being logged.
    #[must_use]
    pub const fn inputs_on(&self) -> bool {
        self.tail.is_none()
    }

    /// Input frames not written since inputs went off.
    #[must_use]
    pub const fn inputs_dropped(&self) -> u32 {
        self.inputs_dropped
    }

    /// The storage back (for reading after the flight).
    pub fn into_inner(self) -> S {
        self.s
    }

    /// The storage, for reading the log while no frame is appended (a
    /// download session, [`crate::download`]); writing through it would
    /// break this flight.
    pub const fn storage_mut(&mut self) -> &mut S {
        &mut self.s
    }

    fn start_unit(&mut self, tail: bool) -> Result<(), S::Error> {
        let off = self.cur * self.unit_size;
        self.s.erase(Region::Log, off, self.unit_size)?;
        let head = encode_head(UnitHead {
            flight: self.flight,
            seq: self.seq,
            tail,
        });
        self.s.write(Region::Log, off, &head)?;
        self.pos = UNIT_HEAD;
        Ok(())
    }

    /// Moves to the next unit; returns whether inputs just went off.
    fn next_unit(&mut self) -> Result<bool, S::Error> {
        self.seq = self.seq.wrapping_add(1);
        let switched = match self.tail {
            Some((start, len)) => {
                let i = (self.cur + self.units - start) % self.units;
                self.cur = (start + (i + 1) % len) % self.units;
                false
            }
            None => {
                let used = (self.cur + self.units - self.first) % self.units + 1;
                if used + self.tail_units >= self.units {
                    // The rest of the ring, up to this flight's first unit.
                    let start = (self.cur + 1) % self.units;
                    self.tail = Some((start, self.units - used));
                    self.cur = start;
                    true
                } else {
                    self.cur = (self.cur + 1) % self.units;
                    false
                }
            }
        };
        self.start_unit(self.tail.is_some())?;
        Ok(switched)
    }

    /// Appends one encoded frame; `input` marks frames needed for replay
    /// (header, steps, blocks), which stop once the flight is out of room
    /// for them.
    ///
    /// # Errors
    /// The storage's errors.
    pub fn append(&mut self, frame: &[u8], input: bool) -> Result<Appended, S::Error> {
        let Ok(len) = u32::try_from(frame.len()) else {
            return Ok(Appended::TooLarge);
        };
        if len > self.unit_size - UNIT_HEAD {
            return Ok(Appended::TooLarge);
        }
        if input && self.tail.is_some() {
            self.inputs_dropped = self.inputs_dropped.saturating_add(1);
            return Ok(Appended::InputsOff);
        }
        if self.pos + len > self.unit_size {
            let _ = self.next_unit()?;
            // Every tail unit starts with the note, so the end of the log
            // explains itself even after the tail ring wrapped.
            if self.tail.is_some() {
                let mut note = [0u8; 16 + FRAME_OVERHEAD];
                if let Ok(n) = write_note(NoteReason::InputsOff, self.inputs_dropped, &mut note) {
                    self.write_here(&note[..n])?;
                }
            }
            if input && self.tail.is_some() {
                self.inputs_dropped = self.inputs_dropped.saturating_add(1);
                return Ok(Appended::InputsOff);
            }
        }
        self.write_here(frame)?;
        Ok(Appended::Written)
    }

    fn write_here(&mut self, frame: &[u8]) -> Result<(), S::Error> {
        let off = self.cur * self.unit_size + self.pos;
        self.s.write(Region::Log, off, frame)?;
        // Frames never exceed a unit (checked in `append`).
        self.pos += u32::try_from(frame.len()).unwrap_or(0);
        Ok(())
    }
}

/// Units of `flight` in the order they were written (full part, then the
/// tail ring oldest first), as `(unit index, head)`; up to `out.len()`.
///
/// # Errors
/// The storage's read errors.
pub fn flight_units<S: Storage>(
    s: &mut S,
    flight: u32,
    out: &mut [(u32, u32)],
) -> Result<usize, S::Error> {
    let unit_size = s.erase_size(Region::Log);
    let units = s.capacity(Region::Log) / unit_size.max(1);
    let mut n = 0;
    for u in 0..units {
        if let Some(h) = read_head(s, unit_size, u)?
            && h.flight == flight
            && n < out.len()
        {
            out[n] = (h.seq, u);
            n += 1;
        }
    }
    out[..n].sort_unstable();
    Ok(n)
}
