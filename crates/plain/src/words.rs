// SPDX-License-Identifier: BSD-3-Clause
//! Where an image is written and read from: the `Sink` and `Source` word stores.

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
