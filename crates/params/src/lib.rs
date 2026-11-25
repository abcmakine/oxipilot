// SPDX-License-Identifier: BSD-3-Clause
//! Parameter table and persistent storage format.
//!
//! A table is a fixed list of definitions ([`ParamDef`], `&'static`) plus a
//! value array of the same length ([`ParamSet`]): no allocation, no global
//! state, `Copy`. The autopilot owns one set; its definitions are the
//! schema.
//!
//! Changes enter the core through `Inputs::params` and are therefore in the
//! log (ADR-0006): replay knows which value was active at every step.
//! A change is applied only when the id is known, the type matches exactly
//! (no silent conversion: a gain rounded to an integer changes the flight)
//! and the value is finite and in range; some parameters can only change
//! while disarmed.
//!
//! [`ParamSet::encode`] / [`ParamSet::load`] are the storage format the
//! platform writes to flash: names are stored with the values, so a table
//! that gained or lost parameters still loads what it recognises. The
//! magic carries the format version; a parameter whose unit or encoding
//! changed says in its [`Convert`] how a value saved in an older format
//! reads in the new one (DL69).
//! [`store`] keeps those images power-safe in two flash slots (ADR-0034).
//!
//! [`table`] is the newer way (ADR-0043): parameters declared beside the
//! module that reads them as typed groups ([`group!`]), composed into a
//! table at compile time ([`table!`]) that encodes and loads the same
//! image. [`ParamSet`] stays for the tables not moved yet.

#![no_std]
#![forbid(clippy::mem_forget)]

pub use core_types::{ParamId, ParamValue};

#[doc(hidden)]
pub use table::{__check_group, __count, __def, __flatten, __sort};
pub use table::{Def, Field, Flags, Group, Table};

/// One parameter's schema.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParamDef {
    /// Name, at most 16 ASCII characters (MAVLink `param_id`).
    pub name: &'static str,
    /// Default value; also fixes the type.
    pub default: ParamValue,
    /// Lowest allowed value (numeric types).
    pub min: f32,
    /// Highest allowed value (numeric types).
    pub max: f32,
    /// Only changeable while disarmed.
    pub disarmed_only: bool,
    /// Unit, for ground stations and documentation.
    pub unit: &'static str,
    /// One-line description.
    pub doc: &'static str,
    /// How a value saved before this parameter's unit or encoding last
    /// changed is read ([`Convert::Same`] for nearly all).
    pub convert: Convert,
}

/// How [`ParamSet::load`] reads a value saved in an image of an older
/// storage format, for a parameter whose unit or encoding changed with a
/// later format. Values in an image of format `before` or newer load as
/// they are.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Convert {
    /// Unchanged since the first format.
    Same,
    /// The integer encoding changed with format `before`: an older value
    /// `old` loads as `new` for each `(old, new)` pair; an older value not
    /// listed is skipped (the parameter keeps its current value).
    Remap {
        /// First format that stores the new encoding.
        before: u8,
        /// `(old, new)` pairs.
        map: &'static [(i32, i32)],
    },
    /// The unit changed with format `before`: an older value `x` loads as
    /// `x * scale + offset`.
    Linear {
        /// First format that stores the new unit.
        before: u8,
        /// Factor from the old unit to the new.
        scale: f32,
        /// Offset added after the factor, in the new unit.
        offset: f32,
    },
}

impl Convert {
    /// The value `v` saved in storage format `format`, in today's unit or
    /// encoding; `None` if it has no counterpart (skipped on load).
    #[must_use]
    pub fn apply(self, format: u8, v: ParamValue) -> Option<ParamValue> {
        match (self, v) {
            (Self::Remap { before, map }, ParamValue::I32(x)) if format < before => map
                .iter()
                .find(|(old, _)| *old == x)
                .map(|(_, new)| ParamValue::I32(*new)),
            (
                Self::Linear {
                    before,
                    scale,
                    offset,
                },
                ParamValue::F32(x),
            ) if format < before => Some(ParamValue::F32(x * scale + offset)),
            (Self::Remap { before, .. } | Self::Linear { before, .. }, _) if format < before => {
                None
            }
            _ => Some(v),
        }
    }
}

/// Why a change was refused.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ParamError {
    /// No parameter with that name.
    Unknown,
    /// The value's type differs from the definition's.
    TypeMismatch,
    /// Not finite or outside `min..=max`.
    OutOfRange,
    /// The parameter can only change while disarmed.
    NotWhileArmed,
    /// The parameter is not changeable by name ([`Flags::READ_ONLY`]).
    ReadOnly,
}

/// Storage decoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StorageError {
    /// Missing magic, wrong version or truncated data.
    BadFormat,
    /// Checksum mismatch.
    BadChecksum,
}

/// Storage format this build writes: the last byte of the magic, an
/// ASCII digit. 1 until 2026-11-24; 2 since the PX4 units and encodings
/// of DL69 (a format-1 image is converted on load, [`Convert`]).
pub const STORAGE_FORMAT: u8 = 2;
/// Storage magic and format version (`OXP` and [`STORAGE_FORMAT`]).
pub const STORAGE_MAGIC: [u8; 4] = [b'O', b'X', b'P', b'0' + STORAGE_FORMAT];
/// Oldest storage format [`ParamSet::load`] still reads.
pub const STORAGE_FORMAT_OLDEST: u8 = 1;
/// Bytes per stored entry: name (16) + type tag (1) + value (4).
pub const ENTRY_LEN: usize = 21;
/// Header (magic + count) and trailer (CRC-32) bytes.
pub const STORAGE_OVERHEAD: usize = 4 + 2 + 4;

/// Values of a parameter table.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParamSet<const N: usize> {
    defs: &'static [ParamDef; N],
    values: [ParamValue; N],
}

impl<const N: usize> ParamSet<N> {
    /// All parameters at their defaults.
    #[must_use]
    pub const fn new(defs: &'static [ParamDef; N]) -> Self {
        let mut values = [ParamValue::Bool(false); N];
        let mut i = 0;
        while i < N {
            values[i] = defs[i].default;
            i += 1;
        }
        Self { defs, values }
    }

    /// Definitions (schema).
    #[must_use]
    pub const fn defs(&self) -> &'static [ParamDef; N] {
        self.defs
    }

    /// Number of parameters.
    #[must_use]
    pub const fn len(&self) -> usize {
        N
    }

    /// Whether the table is empty.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        N == 0
    }

    /// Index of `id`.
    #[must_use]
    pub fn index_of(&self, id: &ParamId) -> Option<usize> {
        let name = id.as_str()?;
        self.defs.iter().position(|d| d.name == name)
    }

    /// Value at `index`.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<ParamValue> {
        self.values.get(index).copied()
    }

    /// Value of an `F32` parameter (the definition's default if `index` is
    /// not an `F32`; that is a table bug caught by tests).
    #[must_use]
    pub fn f32(&self, index: usize) -> f32 {
        match (self.values.get(index), self.defs.get(index)) {
            (Some(ParamValue::F32(v)), _) => *v,
            (
                _,
                Some(ParamDef {
                    default: ParamValue::F32(v),
                    ..
                }),
            ) => *v,
            _ => 0.0,
        }
    }

    /// Value of an `I32` parameter (see [`f32`](Self::f32)).
    #[must_use]
    pub fn i32(&self, index: usize) -> i32 {
        match self.values.get(index) {
            Some(ParamValue::I32(v)) => *v,
            _ => 0,
        }
    }

    /// Value of a `Bool` parameter (see [`f32`](Self::f32)).
    #[must_use]
    pub fn bool(&self, index: usize) -> bool {
        matches!(self.values.get(index), Some(ParamValue::Bool(true)))
    }

    /// Validates and applies a change; returns the index.
    ///
    /// # Errors
    /// See [`ParamError`]. A refused change leaves the table untouched.
    pub fn set(
        &mut self,
        id: &ParamId,
        value: ParamValue,
        armed: bool,
    ) -> Result<usize, ParamError> {
        let i = self.index_of(id).ok_or(ParamError::Unknown)?;
        let d = &self.defs[i];
        check(d, value)?;
        if armed && d.disarmed_only {
            return Err(ParamError::NotWhileArmed);
        }
        self.values[i] = value;
        Ok(i)
    }

    /// Bytes [`encode`](Self::encode) needs.
    #[must_use]
    pub const fn encoded_len(&self) -> usize {
        STORAGE_OVERHEAD + N * ENTRY_LEN
    }

    /// Writes the storage image; returns its length, `0` if `out` is too
    /// small.
    #[must_use]
    pub fn encode(&self, out: &mut [u8]) -> usize {
        let n = self.encoded_len();
        let (Some(buf), Ok(count)) = (out.get_mut(..n), u16::try_from(N)) else {
            return 0;
        };
        buf[..4].copy_from_slice(&STORAGE_MAGIC);
        buf[4..6].copy_from_slice(&count.to_le_bytes());
        for (k, (d, v)) in self.defs.iter().zip(self.values.iter()).enumerate() {
            let e = &mut buf[6 + k * ENTRY_LEN..6 + (k + 1) * ENTRY_LEN];
            e[..16].copy_from_slice(ParamId::from_name(d.name).as_bytes());
            let (tag, raw) = value_bytes(*v);
            e[16] = tag;
            e[17..21].copy_from_slice(&raw);
        }
        let crc = crc32(&buf[..n - 4]);
        buf[n - 4..n].copy_from_slice(&crc.to_le_bytes());
        n
    }

    /// Loads a storage image over the current values. An image of an
    /// older format has each value converted as its definition's
    /// [`Convert`] says. Unknown names, values without a counterpart in
    /// the new encoding and values that fail validation are skipped (they
    /// keep their current value); returns `(applied, skipped)`.
    ///
    /// # Errors
    /// Malformed image or checksum mismatch; the table is then untouched.
    pub fn load(&mut self, image: &[u8]) -> Result<(usize, usize), StorageError> {
        let n = image_len(image)?;
        let format = image[3].wrapping_sub(b'0');
        let data = &image[..n];
        let count = usize::from(u16::from_le_bytes([image[4], image[5]]));
        let (mut applied, mut skipped) = (0, 0);
        for k in 0..count {
            let e = &data[6 + k * ENTRY_LEN..6 + (k + 1) * ENTRY_LEN];
            let mut name = [0u8; 16];
            name.copy_from_slice(&e[..16]);
            let raw = [e[17], e[18], e[19], e[20]];
            let id = ParamId::from_bytes(name);
            let ok = value_from_bytes(e[16], raw)
                .and_then(
                    |v| match self.index_of(&id).and_then(|i| self.defs.get(i)) {
                        Some(d) => d.convert.apply(format, v),
                        None => Some(v),
                    },
                )
                .is_some_and(|v| self.set(&id, v, false).is_ok());
            if ok {
                applied += 1;
            } else {
                skipped += 1;
            }
        }
        Ok((applied, skipped))
    }
}

fn check(d: &ParamDef, v: ParamValue) -> Result<(), ParamError> {
    #[allow(clippy::cast_precision_loss, reason = "ranges are small")]
    let x = match (d.default, v) {
        (ParamValue::Bool(_), ParamValue::Bool(_)) => return Ok(()),
        (ParamValue::I32(_), ParamValue::I32(i)) => i as f32,
        (ParamValue::F32(_), ParamValue::F32(f)) => f,
        _ => return Err(ParamError::TypeMismatch),
    };
    if x.is_finite() && x >= d.min && x <= d.max {
        Ok(())
    } else {
        Err(ParamError::OutOfRange)
    }
}

fn value_bytes(v: ParamValue) -> (u8, [u8; 4]) {
    match v {
        ParamValue::Bool(b) => (0, u32::from(b).to_le_bytes()),
        ParamValue::I32(i) => (1, i.to_le_bytes()),
        ParamValue::F32(f) => (2, f.to_le_bytes()),
    }
}

fn value_from_bytes(tag: u8, raw: [u8; 4]) -> Option<ParamValue> {
    match tag {
        0 => Some(ParamValue::Bool(u32::from_le_bytes(raw) != 0)),
        1 => Some(ParamValue::I32(i32::from_le_bytes(raw))),
        2 => Some(ParamValue::F32(f32::from_le_bytes(raw))),
        _ => None,
    }
}

/// Length of the storage image at the start of `image` (magic, count,
/// entries, CRC-32), checked; bytes after it are not looked at.
///
/// # Errors
/// Missing magic or truncated ([`StorageError::BadFormat`]), checksum
/// mismatch ([`StorageError::BadChecksum`]).
pub fn image_len(image: &[u8]) -> Result<usize, StorageError> {
    let formats = b'0' + STORAGE_FORMAT_OLDEST..=b'0' + STORAGE_FORMAT;
    if image.len() < STORAGE_OVERHEAD
        || image[..3] != STORAGE_MAGIC[..3]
        || !formats.contains(&image[3])
    {
        return Err(StorageError::BadFormat);
    }
    let count = usize::from(u16::from_le_bytes([image[4], image[5]]));
    let n = STORAGE_OVERHEAD + count * ENTRY_LEN;
    let data = image.get(..n).ok_or(StorageError::BadFormat)?;
    let stored = u32::from_le_bytes([data[n - 4], data[n - 3], data[n - 2], data[n - 1]]);
    if crc32(&data[..n - 4]) != stored {
        return Err(StorageError::BadChecksum);
    }
    Ok(n)
}

/// CRC-32 (IEEE, reflected, polynomial 0xEDB88320).
#[must_use]
pub fn crc32(data: &[u8]) -> u32 {
    !crc32_update(0xFFFF_FFFF, data)
}

/// Feeds `data` into a running CRC-32 register `c` (start at
/// `0xFFFF_FFFF`, invert at the end, as [`crc32`] does).
#[must_use]
pub fn crc32_update(mut c: u32, data: &[u8]) -> u32 {
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    c
}

pub mod store;

mod macros;
pub mod table;

#[cfg(test)]
mod tests;
