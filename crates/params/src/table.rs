// SPDX-License-Identifier: BSD-3-Clause
//! Groups and tables (ADR-0043): parameters declared beside the module that
//! reads them, composed into one table at compile time.
//!
//! A **group** is a plain struct of typed values (`f32`, `i32`, `bool`)
//! written with [`group!`](crate::group): each field carries its MAVLink
//! name, default, range, unit, [`Flags`] and, from its `///` comment, its
//! description. The macro implements [`Group`].
//!
//! A **table** is a struct of groups written with
//! [`table!`](crate::table): the macro concatenates the groups'
//! definitions into one flat list, sorts a name index at compile time and
//! implements [`Table`], whose [`encode`](Table::encode) and
//! [`load`](Table::load) write and read the same storage image as
//! [`ParamSet`](crate::ParamSet) (names and values, [`STORAGE_FORMAT`]).
//!
//! The checks that need a whole group or table (a name longer than 16
//! characters, a default outside its range, two parameters with one name)
//! are `const` evaluations the macros emit: a mistake fails the build.
//! There is no registry and no global: a table is a value, two autopilots
//! hold two of them.

use core::cmp::Ordering;

use core_types::{ParamId, ParamValue};

use crate::{
    ENTRY_LEN, ParamDef, ParamError, STORAGE_MAGIC, STORAGE_OVERHEAD, StorageError, check, crc32,
    image_len, value_bytes, value_from_bytes,
};

/// Properties of a parameter beyond its value and range, as bits.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Flags(u16);

impl Flags {
    /// No flag.
    pub const NONE: Self = Self(0);
    /// Only changeable while disarmed ([`ParamDef::disarmed_only`] is set
    /// from it).
    pub const DISARMED_ONLY: Self = Self(1 << 0);
    /// Not changeable by name and not loaded from storage: the owning code
    /// writes it (a value the board decides, a status).
    pub const READ_ONLY: Self = Self(1 << 1);
    /// Takes effect at the next boot (for the ground station).
    pub const REBOOT_REQUIRED: Self = Self(1 << 2);
    /// Vehicle class tag (DL71): a multirotor parameter.
    pub const MULTIROTOR: Self = Self(1 << 8);
    /// Vehicle class tag (DL71): a plane (fixed-wing) parameter.
    pub const PLANE: Self = Self(1 << 9);
    /// Vehicle class tag (DL71): a rover parameter.
    pub const ROVER: Self = Self(1 << 10);
    /// Vehicle class tag (DL71): a boat parameter.
    pub const BOAT: Self = Self(1 << 11);
    /// The class bits; none set means every class.
    pub const CLASSES: Self = Self(0x0F00);

    /// Both sets of bits.
    #[must_use]
    pub const fn with(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Every bit of `other` is set.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// The raw bits.
    #[must_use]
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// Only the vehicle class bits ([`Self::CLASSES`]).
    #[must_use]
    pub const fn class(self) -> Self {
        Self(self.0 & Self::CLASSES.0)
    }

    /// The vehicle class as a word, for the parameter page and the ground
    /// station: `common` without a class bit (every class), the class's
    /// name with one, `several` with more than one.
    #[must_use]
    pub const fn class_name(self) -> &'static str {
        let c = self.class();
        if c.0 == 0 {
            "common"
        } else if c.0 == Self::MULTIROTOR.0 {
            "multirotor"
        } else if c.0 == Self::PLANE.0 {
            "plane"
        } else if c.0 == Self::ROVER.0 {
            "rover"
        } else if c.0 == Self::BOAT.0 {
            "boat"
        } else {
            "several"
        }
    }
}

/// One parameter's definition in a group: the schema [`ParamSet`]
/// (crate::ParamSet) also uses, the group's name and the flags.
///
/// Without the crate's `meta` feature `param.doc` is empty: descriptions
/// are for the ground station's metadata and the book, not for the
/// vehicle (the MAVLink parameter protocol never sends them).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Def {
    /// Name, default, range, unit, description, storage conversion.
    pub param: ParamDef,
    /// Human name of the group that declares it (the station's section).
    pub group: &'static str,
    /// Properties.
    pub flags: Flags,
}

/// A value type a group field can have: `f32`, `i32` or `bool`.
pub trait Field: Copy {
    /// As a tagged value.
    fn into_value(self) -> ParamValue;
    /// From a tagged value of the same type; `None` for another type.
    fn from_value(v: ParamValue) -> Option<Self>;
}

impl Field for f32 {
    fn into_value(self) -> ParamValue {
        ParamValue::F32(self)
    }
    fn from_value(v: ParamValue) -> Option<Self> {
        match v {
            ParamValue::F32(x) => Some(x),
            _ => None,
        }
    }
}

impl Field for i32 {
    fn into_value(self) -> ParamValue {
        ParamValue::I32(self)
    }
    fn from_value(v: ParamValue) -> Option<Self> {
        match v {
            ParamValue::I32(x) => Some(x),
            _ => None,
        }
    }
}

impl Field for bool {
    fn into_value(self) -> ParamValue {
        ParamValue::Bool(self)
    }
    fn from_value(v: ParamValue) -> Option<Self> {
        match v {
            ParamValue::Bool(x) => Some(x),
            _ => None,
        }
    }
}

/// A group of parameters: a struct of typed values with their definitions
/// in field order. Written by [`group!`](crate::group).
pub trait Group: Copy {
    /// Human name of the group (the station's section).
    const NAME: &'static str;
    /// The group's vehicle class tag (DL71, ADR-0052): one class bit of
    /// [`Flags`], or [`Flags::NONE`] for a group every class reads. Every
    /// field's flags carry it.
    const CLASS: Flags;
    /// Definitions in field order.
    const DEFS: &'static [Def];
    /// Every field at its default.
    const DEFAULT: Self;

    /// Value of field `i` (field order); `None` past the last field.
    fn get(&self, i: usize) -> Option<ParamValue>;

    /// Stores `v` in field `i` when its type matches; `false` otherwise.
    /// Range and flags are the caller's to check against `DEFS[i]`
    /// ([`Table::set`] does).
    fn put(&mut self, i: usize, v: ParamValue) -> bool;
}

/// A table of parameters: a struct of groups, one flat index over their
/// fields in declaration order and a name index. Written by
/// [`table!`](crate::table).
pub trait Table {
    /// Definitions, the groups' in declaration order.
    const DEFS: &'static [Def];
    /// Indices into [`DEFS`](Self::DEFS) sorted by name (byte order).
    const INDEX: &'static [u16];

    /// Value at flat index `i`; `None` past the end.
    fn get(&self, i: usize) -> Option<ParamValue>;

    /// Stores `v` at flat index `i` when its type matches, unchecked
    /// otherwise (see [`Group::put`]).
    fn put(&mut self, i: usize, v: ParamValue) -> bool;

    /// Number of parameters.
    #[must_use]
    fn len(&self) -> usize {
        Self::DEFS.len()
    }

    /// Whether the table is empty.
    #[must_use]
    fn is_empty(&self) -> bool {
        Self::DEFS.is_empty()
    }

    /// Definition at flat index `i`.
    #[must_use]
    fn def(&self, i: usize) -> Option<&'static Def> {
        Self::DEFS.get(i)
    }

    /// Flat index of `id` (a binary search over [`INDEX`](Self::INDEX)).
    #[must_use]
    fn index_of(&self, id: &ParamId) -> Option<usize> {
        let name = id.as_str()?;
        let k = Self::INDEX
            .binary_search_by(|&i| {
                Self::DEFS
                    .get(usize::from(i))
                    .map_or(Ordering::Less, |d| d.param.name.cmp(name))
            })
            .ok()?;
        Self::INDEX.get(k).map(|&i| usize::from(i))
    }

    /// Validates and applies a change by name; returns the flat index.
    /// The same rules as [`ParamSet::set`](crate::ParamSet::set), and a
    /// [`Flags::READ_ONLY`] parameter is refused.
    ///
    /// # Errors
    /// See [`ParamError`]. A refused change leaves the table untouched.
    fn set(&mut self, id: &ParamId, value: ParamValue, armed: bool) -> Result<usize, ParamError> {
        let i = self.index_of(id).ok_or(ParamError::Unknown)?;
        let d = Self::DEFS.get(i).ok_or(ParamError::Unknown)?;
        if d.flags.contains(Flags::READ_ONLY) {
            return Err(ParamError::ReadOnly);
        }
        check(&d.param, value)?;
        if armed && d.param.disarmed_only {
            return Err(ParamError::NotWhileArmed);
        }
        if self.put(i, value) {
            Ok(i)
        } else {
            Err(ParamError::TypeMismatch)
        }
    }

    /// Bytes [`encode`](Self::encode) needs.
    #[must_use]
    fn encoded_len(&self) -> usize {
        STORAGE_OVERHEAD + Self::DEFS.len() * ENTRY_LEN
    }

    /// Writes the storage image, byte for byte the format of
    /// [`ParamSet::encode`](crate::ParamSet::encode); returns its length,
    /// `0` if `out` is too small.
    #[must_use]
    fn encode(&self, out: &mut [u8]) -> usize {
        let n = self.encoded_len();
        let (Some(buf), Ok(count)) = (out.get_mut(..n), u16::try_from(Self::DEFS.len())) else {
            return 0;
        };
        buf[..4].copy_from_slice(&STORAGE_MAGIC);
        buf[4..6].copy_from_slice(&count.to_le_bytes());
        for (k, (d, e)) in Self::DEFS
            .iter()
            .zip(buf[6..].chunks_exact_mut(ENTRY_LEN))
            .enumerate()
        {
            let Some(v) = self.get(k) else {
                return 0;
            };
            e[..16].copy_from_slice(ParamId::from_name(d.param.name).as_bytes());
            let (tag, raw) = value_bytes(v);
            e[16] = tag;
            e[17..21].copy_from_slice(&raw);
        }
        let crc = crc32(&buf[..n - 4]);
        buf[n - 4..n].copy_from_slice(&crc.to_le_bytes());
        n
    }

    /// Loads a storage image over the current values, as
    /// [`ParamSet::load`](crate::ParamSet::load) does: names are looked up,
    /// an older format's values are converted, unknown names, values that
    /// fail validation and [`Flags::READ_ONLY`] parameters are skipped.
    /// Returns `(applied, skipped)`.
    ///
    /// # Errors
    /// Malformed image or checksum mismatch; the table is then untouched.
    fn load(&mut self, image: &[u8]) -> Result<(usize, usize), StorageError> {
        let n = image_len(image)?;
        let format = image[3].wrapping_sub(b'0');
        let entries = image[6..n - 4].chunks_exact(ENTRY_LEN);
        let (mut applied, mut skipped) = (0, 0);
        for e in entries {
            let mut name = [0u8; 16];
            name.copy_from_slice(&e[..16]);
            let id = ParamId::from_bytes(name);
            let ok = value_from_bytes(e[16], [e[17], e[18], e[19], e[20]])
                .and_then(
                    |v| match self.index_of(&id).and_then(|i| Self::DEFS.get(i)) {
                        Some(d) => d.param.convert.apply(format, v),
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

// ---- Compile-time helpers of the macros. ----
//
// They run in `const` items the macros emit; a `panic!` here is a build
// error at the declaration, never a run-time panic.

/// A definition that is only ever overwritten (the fill of
/// [`__flatten`]'s array).
const PLACEHOLDER: Def = Def {
    param: ParamDef {
        name: "",
        default: ParamValue::Bool(false),
        min: 0.0,
        max: 1.0,
        disarmed_only: false,
        unit: "",
        doc: "",
        convert: crate::Convert::Same,
    },
    group: "",
    flags: Flags::NONE,
};

/// Builds one field's definition (used by `group!`).
#[doc(hidden)]
#[must_use]
#[allow(
    clippy::too_many_arguments,
    reason = "one argument per field of the grammar"
)]
pub const fn __def(
    group: &'static str,
    name: &'static str,
    default: ParamValue,
    range: [f32; 2],
    unit: &'static str,
    flags: Flags,
    doc: &'static str,
    convert: crate::Convert,
) -> Def {
    Def {
        param: ParamDef {
            name,
            default,
            min: range[0],
            max: range[1],
            disarmed_only: flags.contains(Flags::DISARMED_ONLY),
            unit,
            doc: doc.trim_ascii(),
            convert,
        },
        group,
        flags,
    }
}

/// `a` and `b` hold the same bytes.
const fn same(a: &str, b: &str) -> bool {
    matches!(cmp(a, b), Ordering::Equal)
}

/// Byte order of two names, as `str`'s `Ord`.
const fn cmp(a: &str, b: &str) -> Ordering {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    let mut i = 0;
    while i < a.len() && i < b.len() {
        if a[i] < b[i] {
            return Ordering::Less;
        }
        if a[i] > b[i] {
            return Ordering::Greater;
        }
        i += 1;
    }
    if a.len() < b.len() {
        Ordering::Less
    } else if a.len() > b.len() {
        Ordering::Greater
    } else {
        Ordering::Equal
    }
}

/// Checks a group's definitions; a failed check stops the build.
#[doc(hidden)]
pub const fn __check_group(defs: &[Def]) {
    let mut i = 0;
    while i < defs.len() {
        let d = &defs[i].param;
        let name = d.name.as_bytes();
        assert!(
            !name.is_empty() && name.len() <= 16,
            "parameter name empty or longer than 16 characters"
        );
        let mut k = 0;
        while k < name.len() {
            assert!(
                name[k].is_ascii_alphanumeric() || name[k] == b'_',
                "parameter name not in A-Z, a-z, 0-9, _"
            );
            k += 1;
        }
        assert!(
            d.min <= d.max,
            "parameter range empty (min above max, or NaN)"
        );
        let x = match d.default {
            ParamValue::F32(x) => x,
            #[allow(clippy::cast_precision_loss, reason = "ranges are small")]
            ParamValue::I32(x) => x as f32,
            ParamValue::Bool(b) => {
                if b {
                    1.0
                } else {
                    0.0
                }
            }
        };
        assert!(
            x.is_finite() && x >= d.min && x <= d.max,
            "parameter default outside its range"
        );
        let mut j = 0;
        while j < i {
            assert!(
                !same(defs[j].param.name, d.name),
                "two parameters of the group share a name"
            );
            j += 1;
        }
        i += 1;
    }
}

/// Number of definitions in `groups`.
#[doc(hidden)]
#[must_use]
pub const fn __count(groups: &[&[Def]]) -> usize {
    let mut n = 0;
    let mut g = 0;
    while g < groups.len() {
        n += groups[g].len();
        g += 1;
    }
    n
}

/// The groups' definitions in one array, in order.
#[doc(hidden)]
#[must_use]
pub const fn __flatten<const N: usize>(groups: &[&[Def]]) -> [Def; N] {
    assert!(__count(groups) == N, "table length differs from its groups");
    let mut out = [PLACEHOLDER; N];
    let mut n = 0;
    let mut g = 0;
    while g < groups.len() {
        let mut i = 0;
        while i < groups[g].len() {
            out[n] = groups[g][i];
            n += 1;
            i += 1;
        }
        g += 1;
    }
    out
}

/// Indices of `defs` sorted by name (heapsort: `n log n` steps at
/// compile time); two equal names stop the build.
#[doc(hidden)]
#[must_use]
pub const fn __sort<const N: usize>(defs: &[Def; N]) -> [u16; N] {
    assert!(N <= u16::MAX as usize, "table longer than 65535 parameters");
    let mut ix = [0u16; N];
    let mut i = 0;
    while i < N {
        #[allow(clippy::cast_possible_truncation, reason = "N checked above")]
        {
            ix[i] = i as u16;
        }
        i += 1;
    }
    // Build a max-heap, then move the largest to the end, N - 1 times.
    let mut start = N / 2;
    while start > 0 {
        start -= 1;
        sift_down(&mut ix, defs, start, N);
    }
    let mut end = N;
    while end > 1 {
        end -= 1;
        let t = ix[0];
        ix[0] = ix[end];
        ix[end] = t;
        sift_down(&mut ix, defs, 0, end);
    }
    let mut k = 1;
    while k < N {
        assert!(
            !same(
                defs[ix[k - 1] as usize].param.name,
                defs[ix[k] as usize].param.name
            ),
            "two parameters of the table share a name"
        );
        k += 1;
    }
    ix
}

/// The name at `a` sorts before the name at `b`.
const fn less<const N: usize>(defs: &[Def; N], a: u16, b: u16) -> bool {
    matches!(
        cmp(defs[a as usize].param.name, defs[b as usize].param.name),
        Ordering::Less
    )
}

const fn sift_down<const N: usize>(
    ix: &mut [u16; N],
    defs: &[Def; N],
    mut root: usize,
    end: usize,
) {
    loop {
        let mut child = 2 * root + 1;
        if child >= end {
            return;
        }
        if child + 1 < end && less(defs, ix[child], ix[child + 1]) {
            child += 1;
        }
        if less(defs, ix[root], ix[child]) {
            let t = ix[root];
            ix[root] = ix[child];
            ix[child] = t;
            root = child;
        } else {
            return;
        }
    }
}
