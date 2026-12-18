// SPDX-License-Identifier: BSD-3-Clause
//! The `Field` and `Plain` traits and the word array behind `Plain::Words`.

use crate::{Sink, Source};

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
