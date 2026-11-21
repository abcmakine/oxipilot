// SPDX-License-Identifier: GPL-3.0-or-later
//! The [`Shm`] lane: the [`Smp`](crate::Smp) sequence ring laid out in a
//! region of 32-bit words that several images map (ADR-0031, stage P6).
//!
//! Two images are two separate builds. Nothing here relies on Rust laying
//! out a type the same way in both: what they share is a **word layout**
//! that each build derives from the same manifest at build time, and a
//! header that says which layout the region holds.
//!
//! # The region
//!
//! Word `0..HEADER_WORDS` is the header, then every cross-image topic at
//! the word offset the placement gave it (`oxi_board::placement`, in topic
//! name order, back to back):
//!
//! | Word | Header |
//! |---|---|
//! | 0 | [`MAGIC`], stored last when the region is formatted |
//! | 1 | [`PROTOCOL`] |
//! | 2, 3 | layout hash, low word first ([`Layout::hash`]) |
//! | 4 | words the layout uses, header included ([`Layout::words`]) |
//! | 5..8 | zero (reserved) |
//!
//! A topic of depth `N` whose message image has `W` words
//! ([`topic_words`] `= 3 + N (1 + W)`):
//!
//! | Word | Topic |
//! |---|---|
//! | 0, 1, 2 | messages written: low word, high word stored first, high word stored last |
//! | `3 + s (1 + W)` | slot `s`'s sequence mark |
//! | `3 + s (1 + W) + 1 ..` | slot `s`'s message image, `W` words |
//!
//! # The protocol
//!
//! Exactly the `Smp` lane's (one writer, the same marks, the same
//! orderings, the same bounded read attempts); see `smp.rs`. Two things
//! differ, both because a region is shared by separate images:
//!
//! - The one-publisher check (`busy`) and the count of refused publishes
//!   live in the **view**, in the image's own memory, not in the region.
//!   The placement proves that a topic has one publishing core
//!   (boardlint), so only publishers inside that image can overlap; the
//!   region is touched with plain 32-bit loads and stores only, never a
//!   read-modify-write, which a region between two cores' bus masters need
//!   not support.
//! - A topic's storage is borrowed: a [`Topic`] of this lane is a view
//!   made at init by [`Topic::attach`] from a checked [`Region`]. The
//!   constant [`Topic::new`] gives a *detached* view, which publishes
//!   nothing (every publish counted as refused) and reads nothing: the dead
//!   topic of a region that failed its check.
//!
//! # Getting the region
//!
//! [`Region::format`] (the image that owns the region, once at boot) and
//! [`Region::attach`] (every other image) take the words as
//! `&[AtomicU32]`. Turning the MCU's fixed address (`[shared]` in
//! `mcu/*.toml`) into that borrow is the one `unsafe` step, and it belongs
//! to the platform layer of the first two-image target (ADR-0031 P8), with
//! this shape:
//!
//! ```text
//! /// The shared region of mcu/<chip>.toml [shared], as atomic words.
//! /// Called once; the linker keeps the region out of every other section.
//! pub fn shared_region() -> &'static [AtomicU32];
//! ```
//!
//! This crate stays `#![forbid(unsafe_code)]`.

use core::marker::PhantomData;

use oxi_plain::{Field, Plain, Sink, Source};

use crate::smp::sync::{AtomicBool, AtomicU32, Ordering, fence};
use crate::smp::{CountRef, READ_ATTEMPTS, mark, split};
use crate::{Lane, NewCell, Shm, Subscriber, Topic, sealed};

/// The version of this layout and protocol; part of the header and of
/// every layout hash. Changed whenever the words above change meaning.
pub const PROTOCOL: u32 = 1;

/// The header's first word once the region is formatted (`"OXSH"`).
pub const MAGIC: u32 = 0x4F58_5348;

/// Words of the header at the start of the region.
pub const HEADER_WORDS: usize = 8;

/// Words of a topic's message count.
pub const COUNT_WORDS: usize = 3;

const H_MAGIC: usize = 0;
const H_PROTOCOL: usize = 1;
const H_HASH_LO: usize = 2;
const H_HASH_HI: usize = 3;
const H_WORDS: usize = 4;

/// Words a topic of `depth` messages of `msg_words` words takes in the
/// region.
#[must_use]
pub const fn topic_words(msg_words: usize, depth: usize) -> usize {
    COUNT_WORDS + depth * (1 + msg_words)
}

/// The shape fingerprint of a message type ([`Field::SCHEMA`]), for the
/// generated layout (so the generated code names only `oxi_bus`).
#[must_use]
pub const fn schema<T: Field>() -> u64 {
    T::SCHEMA
}

/// The word count of a message type's image ([`Field::WORDS`]), for the
/// generated layout's compile-time check against the manifest.
#[must_use]
pub const fn image_words<T: Field>() -> usize {
    T::WORDS
}

/// The layout every image of one placement agrees on, as generated at
/// build time (`topics.rs`, module `shm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    hash: u64,
    words: usize,
}

impl Layout {
    /// The layout from the hash the placement computed from the manifest
    /// (`manifest`: protocol, and per cross-image topic in offset order its
    /// name, offset, message words and depth), folded with the shape
    /// fingerprints of the topics' message types (`schemas`, in the same
    /// order: [`Field::SCHEMA`], a constant of each build), and the words
    /// the layout uses, header included.
    #[must_use]
    pub const fn new(manifest: u64, schemas: &[u64], words: usize) -> Self {
        let mut hash = manifest;
        let mut i = 0;
        while i < schemas.len() {
            hash = oxi_plain::schema::mix(hash, schemas[i]);
            i += 1;
        }
        Self { hash, words }
    }

    /// The layout hash the header carries.
    #[must_use]
    pub const fn hash(&self) -> u64 {
        self.hash
    }

    /// Words the layout uses, header included.
    #[must_use]
    pub const fn words(&self) -> usize {
        self.words
    }
}

/// Why a region or a topic in it was refused. No message is decoded from a
/// refused region: the topics stay detached, and the platform reports the
/// fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShmError {
    /// The region has fewer words than the layout needs.
    TooSmall {
        /// Words the layout needs.
        need: usize,
        /// Words the region has.
        have: usize,
    },
    /// No formatted header (the owning image has not formatted it yet).
    NotFormatted,
    /// The header was written by another protocol version.
    Protocol {
        /// The version in the header.
        found: u32,
    },
    /// The header holds another layout: the images were built from
    /// different manifests or message types.
    Layout {
        /// The hash in the header.
        found: u64,
        /// This image's hash.
        expected: u64,
    },
    /// The header's word count differs from this image's.
    Words {
        /// The count in the header.
        found: u32,
        /// This image's count.
        expected: usize,
    },
    /// A topic's words do not lie inside the layout after the header.
    Outside {
        /// The topic's first word.
        at: usize,
        /// Its words.
        words: usize,
    },
}

/// A region whose header matches this image's layout: the only way to a
/// live [`Shm`] topic.
pub struct Region<'r> {
    words: &'r [AtomicU32],
    layout: Layout,
}

/// A region's word count is far below 2^32; saturated if not.
fn word_count(words: usize) -> u32 {
    u32::try_from(words).unwrap_or(u32::MAX)
}

impl<'r> Region<'r> {
    /// Formats the region for `layout`: every word of the layout zero (no
    /// topic has a message), then the header, the magic word last
    /// (release). Done once at boot by the image that owns the region,
    /// before any other image attaches and before any publish.
    ///
    /// # Errors
    ///
    /// [`ShmError::TooSmall`] if the region cannot hold the layout.
    pub fn format(words: &'r [AtomicU32], layout: Layout) -> Result<Self, ShmError> {
        Self::fits(words, layout)?;
        let set = |at: usize, v: u32| {
            if let Some(w) = words.get(at) {
                w.store(v, Ordering::Relaxed);
            }
        };
        set(H_MAGIC, 0);
        for at in 1..layout.words {
            set(at, 0);
        }
        let (hi, lo) = split(layout.hash);
        set(H_PROTOCOL, PROTOCOL);
        set(H_HASH_LO, lo);
        set(H_HASH_HI, hi);
        set(H_WORDS, word_count(layout.words));
        if let Some(m) = words.get(H_MAGIC) {
            m.store(MAGIC, Ordering::Release);
        }
        Ok(Self { words, layout })
    }

    /// Attaches to a region another image formatted, if its header holds
    /// exactly this image's layout.
    ///
    /// # Errors
    ///
    /// The first difference found ([`ShmError`]); a region with another
    /// layout hash is refused before any topic word is read.
    pub fn attach(words: &'r [AtomicU32], layout: Layout) -> Result<Self, ShmError> {
        Self::fits(words, layout)?;
        let get = |at: usize| words.get(at).map_or(0, |w| w.load(Ordering::Relaxed));
        let magic = words.get(H_MAGIC).map_or(0, |w| w.load(Ordering::Acquire));
        if magic != MAGIC {
            return Err(ShmError::NotFormatted);
        }
        let protocol = get(H_PROTOCOL);
        if protocol != PROTOCOL {
            return Err(ShmError::Protocol { found: protocol });
        }
        let found = (u64::from(get(H_HASH_HI)) << 32) | u64::from(get(H_HASH_LO));
        if found != layout.hash {
            return Err(ShmError::Layout {
                found,
                expected: layout.hash,
            });
        }
        let n = get(H_WORDS);
        if n != word_count(layout.words) {
            return Err(ShmError::Words {
                found: n,
                expected: layout.words,
            });
        }
        Ok(Self { words, layout })
    }

    fn fits(words: &[AtomicU32], layout: Layout) -> Result<(), ShmError> {
        let need = layout.words.max(HEADER_WORDS);
        if words.len() < need {
            return Err(ShmError::TooSmall {
                need,
                have: words.len(),
            });
        }
        Ok(())
    }

    /// The layout the region was checked against.
    #[must_use]
    pub const fn layout(&self) -> Layout {
        self.layout
    }
}

/// A slice of the region's words as a [`Sink`] / [`Source`].
struct Area<'a>(&'a [AtomicU32]);

impl Sink for Area<'_> {
    #[inline(always)]
    fn set(&mut self, at: usize, word: u32) {
        if let Some(a) = self.0.get(at) {
            a.store(word, Ordering::Relaxed);
        }
    }
}

impl Source for Area<'_> {
    #[inline(always)]
    fn word(&self, at: usize) -> Option<u32> {
        Some(self.0.get(at)?.load(Ordering::Relaxed))
    }
}

/// The storage of an [`Shm`] topic: a view of its words in the region,
/// and the image-local one-publisher check.
pub struct View<T, const N: usize> {
    /// The topic's words; empty while detached.
    area: &'static [AtomicU32],
    busy: AtomicBool,
    refused: AtomicU32,
    message: PhantomData<fn() -> T>,
}

impl<T, const N: usize> sealed::Sealed for View<T, N> {}

impl<T: Plain, const N: usize> NewCell for View<T, N> {
    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const NEW: Self = Self {
        area: &[],
        busy: AtomicBool::new(false),
        refused: AtomicU32::new(0),
        message: PhantomData,
    };

    #[cfg(loom)]
    fn new() -> Self {
        Self {
            area: &[],
            busy: AtomicBool::new(false),
            refused: AtomicU32::new(0),
            message: PhantomData,
        }
    }
}

impl<T: Plain> Lane<T> for Shm {
    type Cell<const N: usize> = View<T, N>;
}

impl<T: Plain, const N: usize> Topic<T, N, Shm> {
    /// Words this topic takes in a region.
    pub const WORDS: usize = topic_words(T::WORDS, N);

    /// The topic at word `at` of a checked region (the offset the
    /// generated layout gives it).
    ///
    /// # Errors
    ///
    /// [`ShmError::Outside`] if its words would not lie inside the layout
    /// after the header.
    pub fn attach(region: &Region<'static>, at: usize) -> Result<Self, ShmError> {
        let words = Self::WORDS;
        let outside = ShmError::Outside { at, words };
        if at < HEADER_WORDS {
            return Err(outside);
        }
        let end = at.checked_add(words).ok_or(outside)?;
        if end > region.layout.words {
            return Err(outside);
        }
        let area = region.words.get(at..end).ok_or(outside)?;
        let mut t = Self::new();
        t.ring.area = area;
        Ok(t)
    }

    /// Attached to a region (false for [`Topic::new`]'s detached view).
    #[must_use]
    pub fn is_attached(&self) -> bool {
        !self.ring.area.is_empty()
    }

    fn count(&self) -> Option<CountRef<'_>> {
        let a = self.ring.area;
        Some(CountRef {
            lo: a.first()?,
            hi_first: a.get(1)?,
            hi_last: a.get(2)?,
        })
    }

    /// Slot `s`: its mark and its words.
    #[inline(always)]
    fn slot(&self, k: u64) -> Option<(&AtomicU32, Area<'_>)> {
        #[allow(
            clippy::cast_possible_truncation,
            reason = "the result of mod N is less than N"
        )]
        let s = (k % N as u64) as usize;
        let base = COUNT_WORDS + s * (1 + T::WORDS);
        let seq = self.ring.area.get(base)?;
        let words = self.ring.area.get(base + 1..base + 1 + T::WORDS)?;
        Some((seq, Area(words)))
    }

    /// Publishes a message. It does not wait and does not panic.
    ///
    /// One publisher at a time in this image (the placement proves that
    /// no other image publishes this topic): an overlapping publish is
    /// refused and counted in [`refused`](Self::refused), as is every
    /// publish to a detached topic.
    pub fn publish(&self, msg: T) {
        let v = &self.ring;
        let Some(count) = self.count() else {
            v.refused.fetch_add(1, Ordering::Relaxed);
            return;
        };
        if v.busy.swap(true, Ordering::Acquire) {
            v.refused.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let k = count.own();
        if let Some((seq, mut words)) = self.slot(k) {
            let m = mark(k);
            seq.store(m.wrapping_sub(1), Ordering::Relaxed);
            fence(Ordering::Release);
            msg.put(&mut words, 0);
            seq.store(m, Ordering::Release);
            count.store(k, k + 1);
        }
        v.busy.store(false, Ordering::Release);
    }

    /// Publishes refused so far (overlapping, or detached; wrapping).
    #[must_use]
    pub fn refused(&self) -> u32 {
        self.ring.refused.load(Ordering::Relaxed)
    }

    /// Total number of messages published so far (0 while detached).
    #[must_use]
    pub fn published(&self) -> u64 {
        self.count().map_or(0, CountRef::load)
    }

    /// The most recently published message (read without a cursor); as
    /// [`Smp`](crate::Smp)'s `latest`.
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
    pub fn subscribe(&self) -> Subscriber<'_, T, N, Shm> {
        Subscriber {
            topic: self,
            next: self.published(),
            lost: 0,
        }
    }

    /// A subscriber that starts at the oldest message still in the buffer.
    #[must_use]
    pub fn subscribe_from_oldest(&self) -> Subscriber<'_, T, N, Shm> {
        let written = self.published();
        Subscriber {
            topic: self,
            next: written.saturating_sub(N as u64),
            lost: 0,
        }
    }

    /// Reads message `k` (`k < written`); `None` if it is gone or torn.
    #[inline]
    fn read(&self, k: u64) -> Option<T> {
        let (seq, words) = self.slot(k)?;
        let m = mark(k);
        if seq.load(Ordering::Acquire) != m {
            return None;
        }
        let msg = T::get(&words, 0);
        fence(Ordering::Acquire);
        if seq.load(Ordering::Relaxed) != m {
            return None;
        }
        msg
    }
}

impl<T: Plain, const N: usize> Subscriber<'_, T, N, Shm> {
    /// The next message, or `None`; as [`Smp`](crate::Smp)'s `try_recv`
    /// (losses counted, at most [`READ_ATTEMPTS`] per call).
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
