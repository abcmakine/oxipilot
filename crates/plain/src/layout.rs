// SPDX-License-Identifier: BSD-3-Clause
//! The layout rules and the packing helpers (documented at the
//! declaration in the crate root).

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
