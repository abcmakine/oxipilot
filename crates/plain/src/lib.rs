// SPDX-License-Identifier: Apache-2.0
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
//!   primitives, `Option`, arrays, tuples, and derived types). Its word
//!   count is the associated constant [`Field::WORDS`].
//! - [`Plain`] is what the bus asks of a topic's message type: a `Field`
//!   whose word image has a concrete array type, [`Plain::Words`], so that
//!   the bus can size its storage on stable Rust (no `generic_const_exprs`).
//!   `#[derive(Plain)]` writes both impls for a struct or an enum without
//!   generic parameters.
//!
//! Decoding is fallible: a `bool` word that is neither 0 nor 1, an enum tag
//! with no variant, an integer word with bits outside its type, an `Option`
//! tag that is neither 0 nor 1 all give `None`, never an invalid value.
//!
//! ```
//! use oxi_plain::Plain;
//!
//! #[derive(Clone, Copy, PartialEq, Debug, Plain)]
//! struct Sample {
//!     t_us: u64,
//!     ok: bool,
//!     value: f32,
//! }
//!
//! let s = Sample { t_us: 7, ok: true, value: 1.5 };
//! let w: [u32; 4] = s.to_words();
//! assert_eq!(Sample::from_words(&w), Some(s));
//!
//! let mut bad = w;
//! bad[2] = 2; // `ok` is neither false nor true
//! assert_eq!(Sample::from_words(&bad), None);
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Writes the [`Field`] and [`Plain`] impls of a struct or enum.
///
/// Every field must implement [`Field`]. A struct's image is its fields'
/// images in declaration order; an enum's is one tag word (the variant's
/// declaration index, not its discriminant) followed by the largest
/// variant's payload. Generic types and unions are refused.
pub use oxi_plain_derive::Plain;

/// A value that converts to and from a fixed number of 32-bit words.
///
/// The conversion is a pure function of the value (no layout, no padding,
/// no pointer): `get(put(v)) == Some(v)` for every `v`, and `get` returns
/// `None` for a word pattern no value maps to.
pub trait Field: Copy {
    /// Number of words in the image.
    const WORDS: usize;

    /// Writes the image into the first [`WORDS`](Self::WORDS) words of
    /// `dst`. Words past them are not touched; a `dst` shorter than the
    /// image gets what fits (the derive and the bus always pass enough).
    fn put(&self, dst: &mut [u32]);

    /// Reads a value back from the first [`WORDS`](Self::WORDS) words of
    /// `src`; `None` if the words are no valid image or `src` is too short.
    fn get(src: &[u32]) -> Option<Self>;
}

/// A message type that may cross a core: a [`Field`] whose image has a
/// concrete array type.
///
/// Implement it with `#[derive(Plain)]`; the derive sets
/// `Words = [u32; <Self as Field>::WORDS]`.
pub trait Plain: Field {
    /// The image as an array, `[u32; Self::WORDS]`.
    type Words: WordArray;

    /// The image of `self`.
    #[inline(always)]
    fn to_words(&self) -> Self::Words {
        let mut w = <Self::Words as WordArray>::ZERO;
        self.put(w.as_mut());
        w
    }

    /// The value an image stands for, or `None` if it stands for none.
    #[inline(always)]
    fn from_words(words: &Self::Words) -> Option<Self> {
        Self::get(words.as_ref())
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

/// The larger of two word counts; the derive sizes an enum's payload with
/// it in a constant expression.
#[must_use]
pub const fn max(a: usize, b: usize) -> usize {
    if a > b { a } else { b }
}

/// Writes `v`'s image at word `at` of `dst` (nothing if `at` is past the end).
#[inline(always)]
pub fn put_at<T: Field>(v: &T, dst: &mut [u32], at: usize) {
    if let Some(d) = dst.get_mut(at..) {
        v.put(d);
    }
}

/// Reads a `T` from word `at` of `src`.
#[inline(always)]
#[must_use]
pub fn get_at<T: Field>(src: &[u32], at: usize) -> Option<T> {
    T::get(src.get(at..)?)
}

/// Implements `Field` and `Plain` for a type held in one word.
macro_rules! one_word {
    ($($t:ty => |$v:ident| $to:expr, |$w:ident| $from:expr;)*) => {$(
        impl Field for $t {
            const WORDS: usize = 1;
            #[inline(always)]
            fn put(&self, dst: &mut [u32]) {
                let $v = *self;
                if let Some(w) = dst.first_mut() {
                    *w = $to;
                }
            }
            #[inline(always)]
            fn get(src: &[u32]) -> Option<Self> {
                let $w = *src.first()?;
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
    u16 => |v| u32::from(v), |w| u16::try_from(w).ok();
    u8 => |v| u32::from(v), |w| u8::try_from(w).ok();
    i32 => |v| v.cast_unsigned(), |w| Some(w.cast_signed());
    i16 => |v| i32::from(v).cast_unsigned(), |w| i16::try_from(w.cast_signed()).ok();
    i8 => |v| i32::from(v).cast_unsigned(), |w| i8::try_from(w.cast_signed()).ok();
    f32 => |v| v.to_bits(), |w| Some(f32::from_bits(w));
    char => |v| u32::from(v), |w| char::from_u32(w);
    bool => |v| u32::from(v), |w| match w {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    };
}

/// Implements `Field` and `Plain` for a type held in two words (low first).
macro_rules! two_words {
    ($($t:ty => |$v:ident| $to:expr, |$x:ident| $from:expr;)*) => {$(
        impl Field for $t {
            const WORDS: usize = 2;
            #[inline(always)]
            #[allow(
                clippy::cast_possible_truncation,
                reason = "the low word is the value's low 32 bits on purpose"
            )]
            fn put(&self, dst: &mut [u32]) {
                let $v = *self;
                let x: u64 = $to;
                if let [lo, hi, ..] = dst {
                    *lo = x as u32;
                    *hi = (x >> 32) as u32;
                }
            }
            #[inline(always)]
            fn get(src: &[u32]) -> Option<Self> {
                let [lo, hi, ..] = src else { return None };
                let $x = (u64::from(*hi) << 32) | u64::from(*lo);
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
    #[inline(always)]
    fn put(&self, _: &mut [u32]) {}
    #[inline(always)]
    fn get(_: &[u32]) -> Option<Self> {
        Some(())
    }
}

/// A tag word (0 `None`, 1 `Some`) and then the value's image; the payload
/// words of a `None` are zero in a fresh image and ignored when read.
impl<T: Field> Field for Option<T> {
    const WORDS: usize = 1 + T::WORDS;
    #[inline(always)]
    fn put(&self, dst: &mut [u32]) {
        match self {
            None => put_at(&0u32, dst, 0),
            Some(v) => {
                put_at(&1u32, dst, 0);
                put_at(v, dst, 1);
            }
        }
    }
    #[inline(always)]
    fn get(src: &[u32]) -> Option<Self> {
        match get_at::<u32>(src, 0)? {
            0 => Some(None),
            1 => Some(Some(get_at(src, 1)?)),
            _ => None,
        }
    }
}

/// The elements' images one after the other.
impl<T: Field, const K: usize> Field for [T; K] {
    const WORDS: usize = K * T::WORDS;
    #[inline(always)]
    fn put(&self, dst: &mut [u32]) {
        // Wrapping: the offset of an element is below the image's length,
        // a constant that fits; a check here would be a panic path per
        // element under `overflow-checks`.
        let mut at = 0usize;
        for v in self {
            put_at(v, dst, at);
            at = at.wrapping_add(T::WORDS);
        }
    }
    /// Without `unsafe` and without a default `T`, an array of `T` can only
    /// be built from a value in hand: the first element fills the array,
    /// then each element overwrites its place. An empty array needs no
    /// value.
    #[inline(always)]
    fn get(src: &[u32]) -> Option<Self> {
        if K == 0 {
            return <[T; K]>::try_from(&[][..]).ok();
        }
        let first: T = get_at(src, 0)?;
        let mut out = [first; K];
        let mut at = 0usize;
        for o in out.iter_mut().skip(1) {
            at = at.wrapping_add(T::WORDS);
            *o = get_at(src, at)?;
        }
        Some(out)
    }
}

/// Implements `Field` for a tuple: the members' images in order.
macro_rules! tuple {
    ($($n:tt $t:ident),+) => {
        impl<$($t: Field),+> Field for ($($t,)+) {
            const WORDS: usize = 0 $(+ $t::WORDS)+;
            #[inline(always)]
            fn put(&self, dst: &mut [u32]) {
                let mut at = 0;
                $(
                    put_at(&self.$n, dst, at);
                    at += $t::WORDS;
                )+
                let _ = at;
            }
            #[inline(always)]
            fn get(src: &[u32]) -> Option<Self> {
                let mut at = 0;
                let v = ($({
                    let m: $t = get_at(src, at)?;
                    at += $t::WORDS;
                    m
                },)+);
                let _ = at;
                Some(v)
            }
        }
    };
}

tuple!(0 A);
tuple!(0 A, 1 B);
tuple!(0 A, 1 B, 2 C);
tuple!(0 A, 1 B, 2 C, 3 D);
