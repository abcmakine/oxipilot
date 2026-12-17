// SPDX-License-Identifier: BSD-3-Clause
//! The `Field` and `Plain` impls of the primitive types, `Option`, arrays
//! and tuples.

use crate::layout::{self, shifted};
use crate::{Field, Plain, Sink, Source, schema};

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
