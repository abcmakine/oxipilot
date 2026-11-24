// SPDX-License-Identifier: BSD-3-Clause
//! The word image of a plain message type (ADR-0031, decision 4 as amended
//! 2026-11-20).
//!
//! A message that crosses a core is stored in the bus as 32-bit words held
//! in atomics, so that a reader racing the writer can never cause a data
//! race; a torn copy is detected by the bus's sequence check and thrown
//! away. This crate is the conversion between a message type and those
//! words, written in safe Rust: field by field with `f32::to_bits` /
//! `from_bits`, integer conversions, and two words for a 64-bit value. No
//! transmute, no byte view of memory, no padding question: the image is
//! defined by the fields, not by the layout.
//!
//! - [`Field`] is the conversion itself (any `Copy` value made of fields:
//!   primitives, `Option`, arrays, tuples, and derived types). It writes to
//!   a [`Sink`] and reads from a [`Source`] word by word, so the bus stores
//!   straight into its atomics and loads straight out of them: there is no
//!   intermediate copy of the image. Its word count is [`Field::WORDS`].
//! - Small values share words. A value of at most 32 bits that is not a
//!   whole word (`bool` 1 bit, `u8`/`i8` 8, `u16`/`i16` 16, a fieldless
//!   enum's tag, and any struct, enum, array or `Option` built only of such
//!   values that fits in 32 bits) declares its width in [`Field::BITS`];
//!   consecutive such fields are packed into one word, low bits first, and
//!   a field that would cross a word boundary starts the next word. Whole
//!   words (`u32`, `i32`, `f32`, `char`, 64-bit values, larger composites)
//!   start on a word boundary.
//! - [`Plain`] is what the bus asks of a topic's message type: a `Field`
//!   whose word image has a concrete array type, [`Plain::Words`], so that
//!   the bus can size its storage on stable Rust (no `generic_const_exprs`).
//!   `#[derive(Plain)]` writes both impls for a struct or an enum without
//!   generic parameters.
//!
//! Decoding is fallible: an enum tag with no variant, an integer word with
//! bits outside its type, an `Option` tag that is neither 0 nor 1, a set
//! bit in a word's unused part all give `None`, never an invalid value.
//! The only bits not checked are whole words past the end of a shorter enum
//! variant (or of a `None`): they are not part of that value's image, and a
//! writer that stores in place does not touch them.
//!
//! ```
//! use oxi_plain::Plain;
//!
//! #[derive(Clone, Copy, PartialEq, Debug, Plain)]
//! struct Sample {
//!     t_us: u64,
//!     ok: bool,
//!     level: u8,
//!     value: f32,
//! }
//!
//! let s = Sample { t_us: 7, ok: true, level: 3, value: 1.5 };
//! let w: [u32; 4] = s.to_words();
//! assert_eq!(w[2], 1 | 3 << 1, "ok and level share a word");
//! assert_eq!(Sample::from_words(&w), Some(s));
//!
//! let mut bad = w;
//! bad[2] |= 1 << 9; // a bit no field uses
//! assert_eq!(Sample::from_words(&bad), None);
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Writes the [`Field`] and [`Plain`] impls of a struct or enum.
///
/// Every field must implement [`Field`]. A struct's image is its fields'
/// images in declaration order, small fields packed (see the crate
/// documentation); an enum's is a tag (the variant's declaration index, in
/// as few bits as the variant count needs) followed by the variant's
/// fields, laid out like a struct's after the tag. Generic types and unions
/// are refused.
pub use oxi_plain_derive::Plain;

/// Where an image is written: 32-bit words addressed by index.
///
/// Implemented for `[u32]` and `[u32; K]`; the bus implements it for its
/// atomic words. A write past the end is dropped (the derive and the bus
/// always pass enough).
pub trait Sink {
    /// Stores `word` at index `at`.
    fn set(&mut self, at: usize, word: u32);
}

/// Where an image is read from.
pub trait Source {
    /// The word at index `at`, or `None` past the end.
    fn word(&self, at: usize) -> Option<u32>;
}

impl Sink for [u32] {
    #[inline(always)]
    fn set(&mut self, at: usize, word: u32) {
        if let Some(d) = self.get_mut(at) {
            *d = word;
        }
    }
}

impl Source for [u32] {
    #[inline(always)]
    fn word(&self, at: usize) -> Option<u32> {
        self.get(at).copied()
    }
}

impl<const K: usize> Sink for [u32; K] {
    #[inline(always)]
    fn set(&mut self, at: usize, word: u32) {
        self.as_mut_slice().set(at, word);
    }
}

impl<const K: usize> Source for [u32; K] {
    #[inline(always)]
    fn word(&self, at: usize) -> Option<u32> {
        self.as_slice().word(at)
    }
}

/// A value that converts to and from a fixed number of 32-bit words.
///
/// The conversion is a pure function of the value (no layout, no padding,
/// no pointer): `get(put(v)) == Some(v)` for every `v`, and `get` returns
/// `None` for a word pattern no value maps to.
///
/// A type with `BITS > 0` is *small*: it has `WORDS == 1`, its packed
/// form is [`pack`](Self::pack) (a value below `2^BITS`), and standing
/// alone its word is that packed form with the bits above `BITS` zero.
pub trait Field: Copy {
    /// Number of words in the image when the value stands on its own.
    const WORDS: usize;

    /// For a small value, its width in bits (1..=32); 0 for a value that
    /// occupies whole words.
    const BITS: u32 = 0;

    /// A fingerprint of the image's shape ([`schema`]): the primitive
    /// types, field and variant names, array lengths and nesting, in
    /// order. Two builds that agree on it lay the type's image out the
    /// same way; a moved, renamed, retyped or added field changes it. The
    /// `Shm` lane of the bus folds it into the shared region's layout hash
    /// (ADR-0031 P6).
    const SCHEMA: u64;

    /// Writes the image into words `at..at + WORDS` of `dst`.
    fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize);

    /// Reads a value back from words `at..at + WORDS` of `src`; `None` if
    /// the words are no valid image or `src` is too short.
    fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self>;

    /// The packed form of a small value (below `2^BITS`); 0 otherwise.
    #[inline(always)]
    fn pack(&self) -> u32 {
        0
    }

    /// A small value from its packed form (the caller passes only the low
    /// `BITS` bits); `None` if they stand for no value, and always `None`
    /// for a type that is not small.
    #[inline(always)]
    fn unpack(bits: u32) -> Option<Self> {
        let _ = bits;
        None
    }
}

/// A message type that may cross a core: a [`Field`] whose image has a
/// concrete array type.
///
/// Implement it with `#[derive(Plain)]`; the derive sets
/// `Words = [u32; <Self as Field>::WORDS]`.
pub trait Plain: Field {
    /// The image as an array, `[u32; Self::WORDS]`.
    type Words: WordArray;

    /// The image of `self`; words a shorter variant does not use are zero.
    #[inline(always)]
    fn to_words(&self) -> Self::Words {
        let mut w = <Self::Words as WordArray>::ZERO;
        self.put(w.as_mut(), 0);
        w
    }

    /// The value an image stands for, or `None` if it stands for none.
    #[inline(always)]
    fn from_words(words: &Self::Words) -> Option<Self> {
        Self::get(words.as_ref(), 0)
    }
}

mod sealed {
    /// Only `[u32; K]` is a word array.
    pub trait Sealed {}
}

/// `[u32; K]`, for any `K`: the shape of [`Plain::Words`].
pub trait WordArray: Copy + AsRef<[u32]> + AsMut<[u32]> + sealed::Sealed + 'static {
    /// `K`.
    const LEN: usize;
    /// All words zero.
    const ZERO: Self;
}

impl<const K: usize> sealed::Sealed for [u32; K] {}

impl<const K: usize> WordArray for [u32; K] {
    const LEN: usize = K;
    const ZERO: Self = [0; K];
}

/// The layout rules and the packing helpers the derive's code calls.
///
/// A field list is laid out from a starting bit: a small field (`BITS >
/// 0`) goes at the current bit unless it would cross a word boundary, then
/// at the next word; any other field starts at the next word boundary. All
/// positions are constants, so the generated code has no run-time offset
/// arithmetic; the [`Packer`] and [`Unpacker`] hold the one word being
/// filled in a register and touch each word of the image once.
pub mod layout {
    use super::{Field, Sink, Source};

    /// A field's shape: `(BITS, WORDS)`.
    pub type Shape = (u32, usize);

    /// The shape of `T`.
    #[must_use]
    pub const fn shape<T: Field>() -> Shape {
        (T::BITS, T::WORDS)
    }

    const fn round_up(bit: usize) -> usize {
        bit.div_ceil(32) * 32
    }

    /// Where a field of shape `s` starts when the previous one ended at `bit`.
    const fn place(bit: usize, s: Shape) -> usize {
        if s.0 > 0 {
            let room = 32 - (bit % 32);
            if (s.0 as usize) > room {
                round_up(bit)
            } else {
                bit
            }
        } else {
            round_up(bit)
        }
    }

    /// The bit after a field of shape `s` placed at `start`.
    const fn after(start: usize, s: Shape) -> usize {
        if s.0 > 0 {
            start + s.0 as usize
        } else {
            start + s.1 * 32
        }
    }

    /// The starting bit of each field, from bit `first` on.
    #[must_use]
    pub const fn starts<const N: usize>(first: usize, fields: [Shape; N]) -> [usize; N] {
        let mut out = [0; N];
        let mut bit = first;
        let mut i = 0;
        while i < N {
            let s = place(bit, fields[i]);
            out[i] = s;
            bit = after(s, fields[i]);
            i += 1;
        }
        out
    }

    /// The bit after the last field, from bit `first` on.
    #[must_use]
    pub const fn end(first: usize, fields: &[Shape]) -> usize {
        let mut bit = first;
        let mut i = 0;
        while i < fields.len() {
            bit = after(place(bit, fields[i]), fields[i]);
            i += 1;
        }
        bit
    }

    /// Words needed to hold bits `0..end`.
    #[must_use]
    pub const fn words(end: usize) -> usize {
        end.div_ceil(32)
    }

    /// The width of a list that is small as a whole (every field small and
    /// the whole within 32 bits, and at least one bit); 0 otherwise.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "checked to be at most 32 first"
    )]
    pub const fn packed(first: usize, fields: &[Shape]) -> u32 {
        let mut i = 0;
        while i < fields.len() {
            if fields[i].0 == 0 {
                return 0;
            }
            i += 1;
        }
        let e = end(first, fields);
        if e == 0 || e > 32 { 0 } else { e as u32 }
    }

    /// The larger of two word counts (an enum's widest variant).
    #[must_use]
    pub const fn max(a: usize, b: usize) -> usize {
        if a > b { a } else { b }
    }

    /// An enum's width: the widest variant if every variant is small, else 0.
    #[must_use]
    pub const fn all_or_none(variants: &[u32]) -> u32 {
        let mut widest = 0;
        let mut i = 0;
        while i < variants.len() {
            if variants[i] == 0 {
                return 0;
            }
            if variants[i] > widest {
                widest = variants[i];
            }
            i += 1;
        }
        widest
    }

    /// Bits for a tag of `variants` values (at least 1).
    #[must_use]
    pub const fn tag_bits(variants: usize) -> u32 {
        let mut b = 1;
        while b < 32 && (1usize << b) < variants {
            b += 1;
        }
        b
    }

    /// The low `bits` bits set.
    #[inline(always)]
    #[must_use]
    pub const fn mask(bits: u32) -> u32 {
        if bits >= 32 {
            u32::MAX
        } else {
            (1u32 << bits) - 1
        }
    }

    /// `v` moved up to bit `bit` of its word (the bit's position modulo 32).
    #[inline(always)]
    #[must_use]
    #[allow(clippy::cast_possible_truncation, reason = "below 32")]
    pub const fn shifted(v: u32, bit: usize) -> u32 {
        v.wrapping_shl((bit % 32) as u32)
    }

    /// The `bits` bits of `w` from bit `bit` (modulo 32) on.
    #[inline(always)]
    #[must_use]
    #[allow(clippy::cast_possible_truncation, reason = "below 32")]
    pub const fn bits_at(w: u32, bit: usize, bits: u32) -> u32 {
        w.wrapping_shr((bit % 32) as u32) & mask(bits)
    }

    /// No bit of `w` at or above `end` is set.
    #[inline(always)]
    #[must_use]
    #[allow(clippy::cast_possible_truncation, reason = "below 32")]
    pub const fn clear_from(w: u32, end: usize) -> bool {
        end >= 32 || w.wrapping_shr(end as u32) == 0
    }

    /// Fills an image from word `base` on: small fields are collected in
    /// one word and stored when the next word starts (or at
    /// [`finish`](Self::finish)), others are written in place.
    pub struct Packer {
        base: usize,
        index: usize,
        acc: u32,
        open: bool,
    }

    impl Packer {
        /// A packer for an image starting at word `base`.
        #[inline(always)]
        #[must_use]
        pub const fn new(base: usize) -> Self {
            Self {
                base,
                index: 0,
                acc: 0,
                open: false,
            }
        }

        #[inline(always)]
        fn flush<S: Sink + ?Sized>(&self, dst: &mut S) {
            if self.open {
                dst.set(self.index, self.acc);
            }
        }

        /// Adds `v` (below `2^bits` for its width) at bit `bit`.
        #[inline(always)]
        pub fn raw<S: Sink + ?Sized>(&mut self, dst: &mut S, bit: usize, v: u32) {
            let index = self.base.wrapping_add(bit / 32);
            if !self.open || index != self.index {
                self.flush(dst);
                self.index = index;
                self.acc = 0;
                self.open = true;
            }
            self.acc |= shifted(v, bit);
        }

        /// Adds field `v` at bit `bit` (its place from [`starts`]).
        #[inline(always)]
        pub fn field<S: Sink + ?Sized, T: Field>(&mut self, dst: &mut S, v: &T, bit: usize) {
            if T::BITS > 0 {
                self.raw(dst, bit, v.pack());
            } else {
                v.put(dst, self.base.wrapping_add(bit / 32));
            }
        }

        /// Stores the word being filled, if any.
        #[inline(always)]
        pub fn finish<S: Sink + ?Sized>(self, dst: &mut S) {
            self.flush(dst);
        }
    }

    /// Reads an image from word `base` on: each word holding small fields
    /// is loaded once, and its bits no field claimed must be zero.
    pub struct Unpacker {
        base: usize,
        index: usize,
        word: u32,
        used: u32,
        open: bool,
    }

    impl Unpacker {
        /// An unpacker for an image starting at word `base`.
        #[inline(always)]
        #[must_use]
        pub const fn new(base: usize) -> Self {
            Self {
                base,
                index: 0,
                word: 0,
                used: 0,
                open: false,
            }
        }

        #[inline(always)]
        const fn check(&self) -> Option<()> {
            if self.word & !self.used == 0 {
                Some(())
            } else {
                None
            }
        }

        /// The `bits` bits at bit `bit`.
        #[inline(always)]
        pub fn raw<S: Source + ?Sized>(&mut self, src: &S, bit: usize, bits: u32) -> Option<u32> {
            let index = self.base.wrapping_add(bit / 32);
            if !self.open || index != self.index {
                self.check()?;
                self.word = src.word(index)?;
                self.index = index;
                self.used = 0;
                self.open = true;
            }
            self.used |= shifted(mask(bits), bit);
            Some(bits_at(self.word, bit, bits))
        }

        /// The field at bit `bit` (its place from [`starts`]).
        #[inline(always)]
        pub fn field<S: Source + ?Sized, T: Field>(&mut self, src: &S, bit: usize) -> Option<T> {
            if T::BITS > 0 {
                T::unpack(self.raw(src, bit, T::BITS)?)
            } else {
                T::get(src, self.base.wrapping_add(bit / 32))
            }
        }

        /// `Some` if the last word read has no unclaimed bit set.
        #[inline(always)]
        pub const fn finish(self) -> Option<()> {
            self.check()
        }
    }
}

use layout::shifted;

/// Standing alone, a small value's word is its packed form.
#[inline(always)]
fn put_small<T: Field, S: Sink + ?Sized>(v: &T, dst: &mut S, at: usize) {
    dst.set(at, v.pack());
}

/// A small value from a whole word: bits above its width must be zero.
#[inline(always)]
fn get_small<T: Field, S: Source + ?Sized>(src: &S, at: usize) -> Option<T> {
    let w = src.word(at)?;
    if layout::clear_from(w, T::BITS as usize) {
        T::unpack(w)
    } else {
        None
    }
}

/// Implements `Field` and `Plain` for a small primitive.
macro_rules! small {
    ($($t:ty, $bits:expr => |$v:ident| $to:expr, |$b:ident| $from:expr;)*) => {$(
        impl Field for $t {
            const WORDS: usize = 1;
            const BITS: u32 = $bits;
            const SCHEMA: u64 = schema::named(stringify!($t));
            #[inline(always)]
            fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize) {
                put_small(self, dst, at);
            }
            #[inline(always)]
            fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self> {
                get_small(src, at)
            }
            #[inline(always)]
            fn pack(&self) -> u32 {
                let $v = *self;
                $to
            }
            #[inline(always)]
            #[allow(
                clippy::cast_possible_truncation,
                reason = "the caller passes only the low BITS bits"
            )]
            fn unpack($b: u32) -> Option<Self> {
                $from
            }
        }
        impl Plain for $t {
            type Words = [u32; 1];
        }
    )*};
}

small! {
    bool, 1 => |v| u32::from(v), |b| Some(b & 1 == 1);
    u8, 8 => |v| u32::from(v), |b| Some(b as u8);
    i8, 8 => |v| u32::from(v.cast_unsigned()), |b| Some((b as u8).cast_signed());
    u16, 16 => |v| u32::from(v), |b| Some(b as u16);
    i16, 16 => |v| u32::from(v.cast_unsigned()), |b| Some((b as u16).cast_signed());
}

/// Implements `Field` and `Plain` for a type held in one whole word.
macro_rules! one_word {
    ($($t:ty => |$v:ident| $to:expr, |$w:ident| $from:expr;)*) => {$(
        impl Field for $t {
            const WORDS: usize = 1;
            const SCHEMA: u64 = schema::named(stringify!($t));
            #[inline(always)]
            fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize) {
                let $v = *self;
                dst.set(at, $to);
            }
            #[inline(always)]
            fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self> {
                let $w = src.word(at)?;
                $from
            }
        }
        impl Plain for $t {
            type Words = [u32; 1];
        }
    )*};
}

one_word! {
    u32 => |v| v, |w| Some(w);
    i32 => |v| v.cast_unsigned(), |w| Some(w.cast_signed());
    f32 => |v| v.to_bits(), |w| Some(f32::from_bits(w));
    char => |v| u32::from(v), |w| char::from_u32(w);
}

/// Implements `Field` and `Plain` for a type held in two words (low first).
macro_rules! two_words {
    ($($t:ty => |$v:ident| $to:expr, |$x:ident| $from:expr;)*) => {$(
        impl Field for $t {
            const WORDS: usize = 2;
            const SCHEMA: u64 = schema::named(stringify!($t));
            #[inline(always)]
            #[allow(
                clippy::cast_possible_truncation,
                reason = "the low word is the value's low 32 bits on purpose"
            )]
            fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize) {
                let $v = *self;
                let x: u64 = $to;
                dst.set(at, x as u32);
                dst.set(at.wrapping_add(1), (x >> 32) as u32);
            }
            #[inline(always)]
            fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self> {
                let lo = src.word(at)?;
                let hi = src.word(at.wrapping_add(1))?;
                let $x = (u64::from(hi) << 32) | u64::from(lo);
                $from
            }
        }
        impl Plain for $t {
            type Words = [u32; 2];
        }
    )*};
}

two_words! {
    u64 => |v| v, |x| Some(x);
    i64 => |v| v.cast_unsigned(), |x| Some(x.cast_signed());
    // Two words on every target, so a 32-bit and a 64-bit build agree;
    // a value that does not fit this target's `usize` is no value.
    usize => |v| v as u64, |x| usize::try_from(x).ok();
    isize => |v| (v as i64).cast_unsigned(), |x| isize::try_from(x.cast_signed()).ok();
}

impl Field for () {
    const WORDS: usize = 0;
    const SCHEMA: u64 = schema::named("()");
    #[inline(always)]
    fn put<S: Sink + ?Sized>(&self, _: &mut S, _: usize) {}
    #[inline(always)]
    fn get<S: Source + ?Sized>(_: &S, _: usize) -> Option<Self> {
        Some(())
    }
}

/// A tag (0 `None`, 1 `Some`) and then the value. When the value is small
/// and narrower than 32 bits, the tag is bit 0 and the value sits above it,
/// so the whole is small; a `None`'s value bits are zero. Otherwise the tag
/// is a word and the value's image follows it; a `None` does not write the
/// value's words and they are not read.
impl<T: Field> Field for Option<T> {
    const BITS: u32 = if T::BITS > 0 && T::BITS < 32 {
        T::BITS + 1
    } else {
        0
    };
    const WORDS: usize = if Self::BITS > 0 { 1 } else { 1 + T::WORDS };
    const SCHEMA: u64 = schema::mix(schema::named("Option"), T::SCHEMA);

    #[inline(always)]
    fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize) {
        if Self::BITS > 0 {
            put_small(self, dst, at);
        } else {
            match self {
                None => dst.set(at, 0),
                Some(v) => {
                    dst.set(at, 1);
                    v.put(dst, at.wrapping_add(1));
                }
            }
        }
    }

    #[inline(always)]
    fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self> {
        if Self::BITS > 0 {
            get_small(src, at)
        } else {
            match src.word(at)? {
                0 => Some(None),
                1 => Some(Some(T::get(src, at.wrapping_add(1))?)),
                _ => None,
            }
        }
    }

    #[inline(always)]
    fn pack(&self) -> u32 {
        match self {
            None => 0,
            Some(v) => 1 | shifted(v.pack(), 1),
        }
    }

    #[inline(always)]
    fn unpack(bits: u32) -> Option<Self> {
        if Self::BITS == 0 {
            return None;
        }
        let v = bits >> 1;
        if bits & 1 == 0 {
            if v == 0 { Some(None) } else { None }
        } else {
            Some(Some(T::unpack(v)?))
        }
    }
}

/// Small elements share words: `32 / BITS` of them per word, low first;
/// if all of them fit in one word the array itself is small. Other
/// elements' images follow one another.
impl<T: Field, const K: usize> Field for [T; K] {
    #[allow(
        clippy::cast_possible_truncation,
        reason = "checked to be at most 32 first"
    )]
    const BITS: u32 = if T::BITS > 0 && K > 0 && K <= 32 && K * (T::BITS as usize) <= 32 {
        (K * T::BITS as usize) as u32
    } else {
        0
    };
    const WORDS: usize = if T::BITS > 0 {
        K.div_ceil(Self::PER_WORD)
    } else {
        K * T::WORDS
    };
    const SCHEMA: u64 = schema::mix(schema::mix(schema::named("array"), T::SCHEMA), K as u64);

    #[inline(always)]
    fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize) {
        if T::BITS > 0 {
            let mut i = 0usize;
            let mut word = 0usize;
            while i < K {
                let mut acc = 0u32;
                let mut e = 0usize;
                while e < Self::PER_WORD && i < K {
                    if let Some(v) = self.get(i) {
                        acc |= shifted(v.pack(), e.wrapping_mul(T::BITS as usize));
                    }
                    e = e.wrapping_add(1);
                    i = i.wrapping_add(1);
                }
                dst.set(at.wrapping_add(word), acc);
                word = word.wrapping_add(1);
            }
        } else {
            // Wrapping: the offset of an element is below the image's
            // length, a constant that fits; a check here would be a panic
            // path per element under `overflow-checks`.
            let mut w = at;
            for v in self {
                v.put(dst, w);
                w = w.wrapping_add(T::WORDS);
            }
        }
    }

    /// Without `unsafe` and without a default `T`, an array of `T` can only
    /// be built from a value in hand: the first element decoded fills the
    /// array, the others overwrite their places. Every element is decoded
    /// at one place in the code, so the element's decoder is there once.
    #[inline(always)]
    fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self> {
        let mut out: Option<[T; K]> = None;
        if T::BITS > 0 {
            let mut i = 0usize;
            let mut word = 0usize;
            while i < K {
                let w = src.word(at.wrapping_add(word))?;
                let mut e = 0usize;
                while e < Self::PER_WORD && i < K {
                    let bit = e.wrapping_mul(T::BITS as usize);
                    fill(&mut out, i, T::unpack(layout::bits_at(w, bit, T::BITS))?);
                    e = e.wrapping_add(1);
                    i = i.wrapping_add(1);
                }
                if !layout::clear_from(w, e.wrapping_mul(T::BITS as usize)) {
                    return None;
                }
                word = word.wrapping_add(1);
            }
        } else {
            let mut w = at;
            for i in 0..K {
                fill(&mut out, i, T::get(src, w)?);
                w = w.wrapping_add(T::WORDS);
            }
        }
        finish_array(out)
    }

    #[inline(always)]
    fn pack(&self) -> u32 {
        let mut acc = 0;
        let mut bit = 0usize;
        for v in self {
            acc |= shifted(v.pack(), bit);
            bit = bit.wrapping_add(T::BITS as usize);
        }
        acc
    }

    #[inline(always)]
    fn unpack(bits: u32) -> Option<Self> {
        if Self::BITS == 0 {
            return None;
        }
        let mut out: Option<[T; K]> = None;
        let mut bit = 0usize;
        for i in 0..K {
            fill(&mut out, i, T::unpack(layout::bits_at(bits, bit, T::BITS))?);
            bit = bit.wrapping_add(T::BITS as usize);
        }
        finish_array(out)
    }
}

/// Puts element `i` of an array being decoded; the first one fills it.
#[inline(always)]
fn fill<T: Copy, const K: usize>(out: &mut Option<[T; K]>, i: usize, v: T) {
    match out {
        None => *out = Some([v; K]),
        Some(a) => {
            if let Some(o) = a.get_mut(i) {
                *o = v;
            }
        }
    }
}

/// The decoded array; an empty one needs no element.
#[inline(always)]
fn finish_array<T: Copy, const K: usize>(out: Option<[T; K]>) -> Option<[T; K]> {
    match out {
        Some(a) => Some(a),
        None => <[T; K]>::try_from(&[][..]).ok(),
    }
}

/// Helper constant of the array impl.
trait PerWord {
    /// Small elements per word (1 for others, unused).
    const PER_WORD: usize;
}

impl<T: Field, const K: usize> PerWord for [T; K] {
    const PER_WORD: usize = if T::BITS > 0 {
        32 / T::BITS as usize
    } else {
        1
    };
}

/// Implements `Field` for a tuple: laid out like a struct with the members
/// as its fields.
macro_rules! tuple {
    ($($n:tt $t:ident),+) => {
        impl<$($t: Field),+> Field for ($($t,)+) {
            const WORDS: usize = layout::words(layout::end(0, &[$(layout::shape::<$t>()),+]));
            const BITS: u32 = layout::packed(0, &[$(layout::shape::<$t>()),+]);
            const SCHEMA: u64 = {
                let h = schema::named("tuple");
                $( let h = schema::mix(h, $t::SCHEMA); )+
                h
            };
            #[inline(always)]
            fn put<S: Sink + ?Sized>(&self, dst: &mut S, at: usize) {
                let starts = const { layout::starts(0, [$(layout::shape::<$t>()),+]) };
                let mut p = layout::Packer::new(at);
                $( p.field(dst, &self.$n, starts[$n]); )+
                p.finish(dst);
            }
            #[inline(always)]
            fn get<S: Source + ?Sized>(src: &S, at: usize) -> Option<Self> {
                let starts = const { layout::starts(0, [$(layout::shape::<$t>()),+]) };
                let mut r = layout::Unpacker::new(at);
                let v = ($(r.field::<S, $t>(src, starts[$n])?,)+);
                r.finish()?;
                Some(v)
            }
            #[inline(always)]
            fn pack(&self) -> u32 {
                let starts = const { layout::starts(0, [$(layout::shape::<$t>()),+]) };
                0 $(| shifted(self.$n.pack(), starts[$n]))+
            }
            #[inline(always)]
            fn unpack(bits: u32) -> Option<Self> {
                if Self::BITS == 0 {
                    return None;
                }
                let starts = const { layout::starts(0, [$(layout::shape::<$t>()),+]) };
                Some(($($t::unpack(layout::bits_at(bits, starts[$n], $t::BITS))?,)+))
            }
        }
    };
}

tuple!(0 A);
tuple!(0 A, 1 B);
tuple!(0 A, 1 B, 2 C);
tuple!(0 A, 1 B, 2 C, 3 D);

/// The shape fingerprint behind [`Field::SCHEMA`]: FNV-1a (64 bit) over
/// names and numbers, in `const fn`s, so a fingerprint is a constant of
/// the build.
///
/// It identifies the *shape* of an image, not the Rust type: a type renamed
/// with the same fields keeps its fingerprint, a field renamed, moved,
/// retyped, added or removed changes it, and so does an array length or a
/// variant. It is not a cryptographic hash; it guards against two builds
/// disagreeing by mistake, not against an adversary.
pub mod schema {
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    const PRIME: u64 = 0x0000_0100_0000_01b3;

    /// The fingerprint so far, `h`, extended by the bytes of `s` and a
    /// terminating zero (so `"ab", "c"` differs from `"a", "bc"`).
    #[must_use]
    pub const fn text(mut h: u64, s: &str) -> u64 {
        let b = s.as_bytes();
        let mut i = 0;
        while i < b.len() {
            h = (h ^ b[i] as u64).wrapping_mul(PRIME);
            i += 1;
        }
        (h ^ 0xff).wrapping_mul(PRIME)
    }

    /// `h` extended by the eight bytes of `v`, low first.
    #[must_use]
    pub const fn mix(mut h: u64, v: u64) -> u64 {
        let mut i = 0;
        while i < 8 {
            h = (h ^ ((v >> (8 * i)) & 0xff)).wrapping_mul(PRIME);
            i += 1;
        }
        h
    }

    /// A fresh fingerprint of one name.
    #[must_use]
    pub const fn named(s: &str) -> u64 {
        text(OFFSET, s)
    }
}
