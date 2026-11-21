// SPDX-License-Identifier: GPL-3.0-or-later
//! The [`Smp`] lane: a single-writer sequence ring over atomic words
//! (ADR-0031, decisions 4 and 5 as amended 2026-11-20).
//!
//! `N` slots, each a sequence word and the message's image as atomic
//! 32-bit words; one count of messages written.
//!
//! - **Write** of message `k` (only one at a time, see `busy`): mark slot
//!   `k % N` odd, release fence, store the words (relaxed), mark the slot
//!   with `k`'s even mark (release), then store `written = k + 1`
//!   (release). It never waits.
//! - **Read** of message `k < written`: load the slot's mark (acquire), load
//!   the words (relaxed), acquire fence, load the mark again. Both marks
//!   equal to `k`'s mark: the words are `k`'s, untorn. Anything else: a newer
//!   message is being written into or has replaced the slot, so `k` is lost.
//!
//! Every shared location is an atomic, so a reader racing the writer is
//! never a data race in Rust's model: a torn copy can be loaded, but it is
//! recognised by the marks and dropped before it is handed out, and the
//! field-wise decoding could not make an invalid `T` from it anyway. The
//! message is stored straight into the atomic words and decoded straight
//! out of them: there is no intermediate copy of the image.
//!
//! The marks are 32-bit: `2k + 2`, wrapping. A reader would accept a wrong
//! message only if exactly a multiple of 2^31 messages were written into
//! the topic between its two loads of one slot (ABA); at any real rate that
//! is days inside one read of a few words.

use core::marker::PhantomData;

use oxi_plain::{Plain, Sink, Source, WordArray};

use crate::{Lane, NewCell, Smp, Subscriber, Topic, sealed};

/// The atomics: `core`'s, or loom's for the model-checked tests.
pub(crate) mod sync {
    #[cfg(loom)]
    pub(crate) use loom::sync::atomic::{AtomicBool, AtomicU32, Ordering, fence};

    #[cfg(not(loom))]
    pub(crate) use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, fence};
}

use sync::{AtomicBool, AtomicU32, Ordering, fence};

/// How many times a reader tries before it reports "nothing new".
///
/// A read fails only when the writer is inside the very slot the reader
/// wants; the writer holds a slot for one copy of one message, so on the
/// control core a failed attempt means the writer is mid-publish, and four
/// attempts in a row mean the reader is being lapped. The control
/// interrupt then takes "no new value this step", which the core already
/// handles; it never spins without a bound.
pub const READ_ATTEMPTS: u32 = 4;

/// A [`Plain::Words`] array held as atomic words.
///
/// Implemented for every `[u32; K]`; a message type gets it through its
/// `Words`. Part of the sealed lane machinery.
pub trait AtomicImage: WordArray + sealed::Sealed {
    /// `[AtomicU32; K]`.
    type Atomic: Sync;

    /// All words zero.
    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const ZEROED: Self::Atomic;

    /// All words zero (loom's atomics cannot be built in a constant).
    #[cfg(loom)]
    fn zeroed() -> Self::Atomic;

    /// Writes `msg`'s image straight into the words (relaxed stores, one per
    /// word, no intermediate copy).
    fn store<T: Plain>(dst: &Self::Atomic, msg: &T);

    /// Reads a `T` straight out of the words (relaxed loads, one per word).
    fn load<T: Plain>(src: &Self::Atomic) -> Option<T>;
}

/// The atomic words as a [`Sink`] / [`Source`] for the field-wise
/// conversion.
struct Words<'a, const K: usize>(&'a [AtomicU32; K]);

impl<const K: usize> Sink for Words<'_, K> {
    #[inline(always)]
    fn set(&mut self, at: usize, word: u32) {
        if let Some(a) = self.0.get(at) {
            a.store(word, Ordering::Relaxed);
        }
    }
}

impl<const K: usize> Source for Words<'_, K> {
    #[inline(always)]
    fn word(&self, at: usize) -> Option<u32> {
        Some(self.0.get(at)?.load(Ordering::Relaxed))
    }
}

impl<const K: usize> sealed::Sealed for [u32; K] {}

impl<const K: usize> AtomicImage for [u32; K] {
    type Atomic = [AtomicU32; K];

    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const ZEROED: Self::Atomic = [const { AtomicU32::new(0) }; K];

    #[cfg(loom)]
    fn zeroed() -> Self::Atomic {
        core::array::from_fn(|_| AtomicU32::new(0))
    }

    #[inline(always)]
    fn store<T: Plain>(dst: &Self::Atomic, msg: &T) {
        msg.put(&mut Words(dst), 0);
    }

    #[inline(always)]
    fn load<T: Plain>(src: &Self::Atomic) -> Option<T> {
        T::get(&Words(src), 0)
    }
}

/// One slot: the sequence mark and the message's words.
struct Slot<A> {
    seq: AtomicU32,
    words: A,
}

/// A `u64` count kept in 32-bit atomics (ARMv7-M has no 64-bit atomic),
/// written by one writer, read by anyone without a lock.
///
/// The high word is stored twice, before and after the low word; a reader
/// loads them in the opposite order and accepts the value when both high
/// words agree. They differ only while the low word carries, once every
/// 2^32 messages.
pub(crate) struct Count {
    lo: AtomicU32,
    hi_first: AtomicU32,
    hi_last: AtomicU32,
}

#[allow(
    clippy::cast_possible_truncation,
    reason = "splitting a u64 into its two halves"
)]
pub(crate) const fn split(v: u64) -> (u32, u32) {
    ((v >> 32) as u32, v as u32)
}

const fn join(hi: u32, lo: u32) -> u64 {
    ((hi as u64) << 32) | lo as u64
}

impl Count {
    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const ZERO: Self = Self {
        lo: AtomicU32::new(0),
        hi_first: AtomicU32::new(0),
        hi_last: AtomicU32::new(0),
    };

    #[cfg(any(loom, test))]
    pub(crate) fn starting_at(v: u64) -> Self {
        let (hi, lo) = split(v);
        Self {
            lo: AtomicU32::new(lo),
            hi_first: AtomicU32::new(hi),
            hi_last: AtomicU32::new(hi),
        }
    }

    #[inline(always)]
    fn view(&self) -> CountRef<'_> {
        CountRef {
            lo: &self.lo,
            hi_first: &self.hi_first,
            hi_last: &self.hi_last,
        }
    }

    /// The count, from any core.
    #[inline]
    pub(crate) fn load(&self) -> u64 {
        self.view().load()
    }

    /// The count, read by its writer (no other writer can change it).
    #[inline]
    pub(crate) fn own(&self) -> u64 {
        self.view().own()
    }

    /// Moves the count from `old` to `new`; writer only.
    #[inline]
    pub(crate) fn store(&self, old: u64, new: u64) {
        self.view().store(old, new);
    }
}

/// The three words of a [`Count`], wherever they are: in a [`Count`] (the
/// `Smp` lane) or in a shared region (the `Shm` lane, one protocol for
/// both).
#[derive(Clone, Copy)]
pub(crate) struct CountRef<'a> {
    pub(crate) lo: &'a AtomicU32,
    pub(crate) hi_first: &'a AtomicU32,
    pub(crate) hi_last: &'a AtomicU32,
}

impl CountRef<'_> {
    /// The count, from any core.
    #[inline]
    pub(crate) fn load(self) -> u64 {
        let mut newest_hi = 0;
        for _ in 0..READ_ATTEMPTS {
            let h_last = self.hi_last.load(Ordering::Acquire);
            let lo = self.lo.load(Ordering::Acquire);
            let h_first = self.hi_first.load(Ordering::Relaxed);
            if h_last == h_first {
                return join(h_last, lo);
            }
            newest_hi = h_first;
        }
        // Only reachable if the low word carried READ_ATTEMPTS times during
        // this call (4 x 2^32 messages): a value the count has passed.
        join(newest_hi, 0)
    }

    /// The count, read by its writer (no other writer can change it).
    #[inline]
    pub(crate) fn own(self) -> u64 {
        join(
            self.hi_first.load(Ordering::Relaxed),
            self.lo.load(Ordering::Relaxed),
        )
    }

    /// Moves the count from `old` to `new`; writer only.
    #[inline]
    pub(crate) fn store(self, old: u64, new: u64) {
        let (old_hi, _) = split(old);
        let (hi, lo) = split(new);
        if hi != old_hi {
            self.hi_first.store(hi, Ordering::Relaxed);
        }
        self.lo.store(lo, Ordering::Release);
        if hi != old_hi {
            self.hi_last.store(hi, Ordering::Release);
        }
    }
}

/// The storage of an [`Smp`] topic.
pub struct Ring<T: Plain, const N: usize>
where
    T::Words: AtomicImage,
{
    slots: [Slot<<T::Words as AtomicImage>::Atomic>; N],
    written: Count,
    /// Set for the duration of one `publish`: the one-writer rule, checked.
    busy: AtomicBool,
    /// Publishes refused because another one was in progress.
    refused: AtomicU32,
    message: PhantomData<fn() -> T>,
}

impl<T: Plain, const N: usize> sealed::Sealed for Ring<T, N> where T::Words: AtomicImage {}

impl<T: Plain, const N: usize> NewCell for Ring<T, N>
where
    T::Words: AtomicImage,
{
    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const NEW: Self = {
        assert!(
            <T::Words as WordArray>::LEN == T::WORDS,
            "Plain::Words must hold exactly Field::WORDS words"
        );
        Self {
            slots: [const {
                Slot {
                    seq: AtomicU32::new(0),
                    words: <T::Words as AtomicImage>::ZEROED,
                }
            }; N],
            written: Count::ZERO,
            busy: AtomicBool::new(false),
            refused: AtomicU32::new(0),
            message: PhantomData,
        }
    };

    #[cfg(loom)]
    fn new() -> Self {
        Self {
            slots: core::array::from_fn(|_| Slot {
                seq: AtomicU32::new(0),
                words: <T::Words as AtomicImage>::zeroed(),
            }),
            written: Count::starting_at(0),
            busy: AtomicBool::new(false),
            refused: AtomicU32::new(0),
            message: PhantomData,
        }
    }
}

impl<T: Plain> Lane<T> for Smp
where
    T::Words: AtomicImage,
{
    type Cell<const N: usize> = Ring<T, N>;
}

/// The even mark of message `k` (its odd predecessor marks the write).
#[inline(always)]
#[allow(
    clippy::cast_possible_truncation,
    reason = "marks wrap at 2^31 messages; see the module documentation"
)]
pub(crate) const fn mark(k: u64) -> u32 {
    (k as u32).wrapping_mul(2).wrapping_add(2)
}

impl<T: Plain, const N: usize> Topic<T, N, Smp>
where
    T::Words: AtomicImage,
{
    /// Converts a sequence number to a ring index.
    #[inline(always)]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "the result of mod N is less than N"
    )]
    const fn slot(seq: u64) -> usize {
        (seq % N as u64) as usize
    }

    /// Publishes a message. It does not wait and does not panic.
    ///
    /// One publisher at a time: if another `publish` of this topic is in
    /// progress (another core, or a publisher this one preempted), the
    /// message is refused and counted in [`refused`](Self::refused).
    pub fn publish(&self, msg: T) {
        let r = &self.ring;
        if r.busy.swap(true, Ordering::Acquire) {
            r.refused.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let k = r.written.own();
        if let Some(slot) = r.slots.get(Self::slot(k)) {
            let m = mark(k);
            slot.seq.store(m.wrapping_sub(1), Ordering::Relaxed);
            fence(Ordering::Release);
            <T::Words as AtomicImage>::store(&slot.words, &msg);
            slot.seq.store(m, Ordering::Release);
            r.written.store(k, k + 1);
        }
        r.busy.store(false, Ordering::Release);
    }

    /// Publishes refused so far because another publish of this topic was
    /// in progress (wrapping). Zero when the one-publisher rule holds.
    #[must_use]
    pub fn refused(&self) -> u32 {
        self.ring.refused.load(Ordering::Relaxed)
    }

    /// Total number of messages published so far.
    #[must_use]
    pub fn published(&self) -> u64 {
        self.ring.written.load()
    }

    /// The most recently published message (read without a cursor).
    ///
    /// `None` before the first message, and also when the writer kept
    /// replacing the newest message for [`READ_ATTEMPTS`] tries: "no value
    /// this time", never a stale or torn one.
    #[must_use]
    pub fn latest(&self) -> Option<T> {
        for _ in 0..READ_ATTEMPTS {
            let written = self.published();
            if written == 0 {
                return None;
            }
            if let Some(m) = self.read(written - 1) {
                return Some(m);
            }
        }
        None
    }

    /// A subscriber that will only see messages published after this call.
    #[must_use]
    pub fn subscribe(&self) -> Subscriber<'_, T, N, Smp> {
        Subscriber {
            topic: self,
            next: self.published(),
            lost: 0,
        }
    }

    /// A subscriber that starts at the oldest message still in the buffer.
    #[must_use]
    pub fn subscribe_from_oldest(&self) -> Subscriber<'_, T, N, Smp> {
        let written = self.published();
        Subscriber {
            topic: self,
            next: written.saturating_sub(N as u64),
            lost: 0,
        }
    }

    /// Reads message `k`, which the caller saw published (`k < written`).
    ///
    /// `None`: the slot holds, or is being given, a newer message, so `k`
    /// is gone.
    #[inline]
    fn read(&self, k: u64) -> Option<T> {
        let slot = self.ring.slots.get(Self::slot(k))?;
        let m = mark(k);
        if slot.seq.load(Ordering::Acquire) != m {
            return None;
        }
        // Decoded while loading: a torn copy may decode to a valid `T` or
        // to `None`, never to an invalid value, and it is dropped below.
        let msg = <T::Words as AtomicImage>::load::<T>(&slot.words);
        fence(Ordering::Acquire);
        if slot.seq.load(Ordering::Relaxed) != m {
            return None;
        }
        msg
    }
}

impl<T: Plain, const N: usize> Subscriber<'_, T, N, Smp>
where
    T::Words: AtomicImage,
{
    /// The next message, or `None` if there is none.
    ///
    /// If the subscriber fell behind, the missed messages are added to the
    /// [`lost`](Self::lost) counter and reading continues from the oldest
    /// message in the buffer. A message overwritten while it was being read
    /// is lost too. After [`READ_ATTEMPTS`] such losses in one call it
    /// returns `None` (the writer is lapping this reader) instead of
    /// spinning.
    pub fn try_recv(&mut self) -> Option<T> {
        for _ in 0..READ_ATTEMPTS {
            let written = self.topic.published();
            if self.next >= written {
                return None;
            }
            let oldest = written.saturating_sub(N as u64);
            if self.next < oldest {
                self.lost += oldest - self.next;
                self.next = oldest;
            }
            let k = self.next;
            self.next += 1;
            match self.topic.read(k) {
                Some(m) => return Some(m),
                None => self.lost += 1,
            }
        }
        None
    }

    /// Drains the pending messages into `buf` in order; returns the number written.
    ///
    /// If `buf` fills up, the remaining messages wait in the buffer and are
    /// not lost.
    pub fn drain_into(&mut self, buf: &mut [T]) -> usize {
        let mut n = 0;
        while n < buf.len() {
            match self.try_recv() {
                Some(m) => {
                    buf[n] = m;
                    n += 1;
                }
                None => break,
            }
        }
        n
    }

    /// Number of pending (unread) messages; overwritten ones are not included.
    #[must_use]
    pub fn pending(&self) -> u64 {
        let written = self.topic.published();
        let oldest = written.saturating_sub(N as u64);
        written - self.next.max(oldest)
    }

    /// Total number of messages this subscriber has missed so far.
    #[must_use]
    pub const fn lost(&self) -> u64 {
        self.lost
    }
}

#[cfg(all(test, not(loom)))]
mod tests {
    use super::*;

    #[test]
    fn the_count_carries_into_the_high_word() {
        let c = Count::starting_at(u64::from(u32::MAX) - 1);
        for _ in 0..3 {
            let v = c.own();
            c.store(v, v + 1);
        }
        assert_eq!(c.load(), u64::from(u32::MAX) + 2);
        assert_eq!(c.own(), u64::from(u32::MAX) + 2);
    }

    #[test]
    fn marks_are_even_and_differ_between_neighbours() {
        for k in [0u64, 1, 2, 1 << 31, u64::from(u32::MAX)] {
            assert_eq!(mark(k) % 2, 0);
            assert_ne!(mark(k), mark(k + 1));
        }
    }
}
