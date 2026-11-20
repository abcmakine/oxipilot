// SPDX-License-Identifier: GPL-3.0-or-later
//! Static message bus.
//!
//! # Place in the architecture
//!
//! The core does **not** see the bus: `Autopilot::step()` takes its input as
//! `Inputs` and its output as `Outputs` (ADR-0003). The bus connects the
//! tasks on the platform side to each other:
//!
//! ```text
//! IMU driver   ──publish──▶ [imu]  ──drain──▶ control interrupt ─▶ Inputs ─▶ step()
//! GNSS task    ──publish──▶ [gnss] ──drain──┘                           │
//!                                                                      ▼
//! telemetry, log tasks ◀──subscribe── [outputs] ◀──publish── Outputs
//! ```
//!
//! # Compile-time resolution
//!
//! A topic is a field of a struct. There is no lookup of a topic by name at
//! run time, no topic registry and no dynamic subscriber list; a misspelled
//! topic name is a compile error. uORB bloated exactly at this run-time
//! discovery mechanism (plan §6).
//!
//! ```
//! use oxi_bus::Topic;
//!
//! struct Bus {
//!     imu: Topic<[f32; 6], 16>,
//!     baro_pa: Topic<f32, 4>,
//! }
//!
//! let bus = Bus { imu: Topic::new(), baro_pa: Topic::new() };
//! let mut subscriber = bus.baro_pa.subscribe();
//! bus.baro_pa.publish(101_325.0);
//! assert_eq!(subscriber.try_recv(), Some(101_325.0));
//! ```
//!
//! # Semantics
//!
//! - Publishing **never waits**: if the buffer is full, the oldest message is
//!   overwritten. A slow log task cannot stall the IMU driver.
//! - Each subscriber carries its own cursor; the number of subscribers is
//!   unlimited and there is no allocation.
//! - A subscriber that falls behind **counts** the messages it lost
//!   ([`Subscriber::lost`]); loss is not silent.
//! - Several publishers are safe; the order is the order of entry into the
//!   critical section.
//!
//! # Concurrency
//!
//! The state inside a topic is protected with `critical-section`: the
//! publisher may be in interrupt context, the readers in tasks. The critical
//! section lasts as long as copying one message; for large message types
//! (e.g. `Outputs`) this time is measured in the SIH timing test. `Topic` is
//! `Sync`: the platform layer can keep a bus as a `static` — `static mut` is
//! not needed. In the core there is no `static` at all (ADR-0003 rule 3).
//!
//! # Lanes (ADR-0031)
//!
//! A topic's third type parameter, its [`Lane`], decides how its storage is
//! synchronised. It defaults to [`Local`], so `Topic<T, N>` is
//! `Topic<T, N, Local>`: the critical section and ring described above,
//! for a topic whose publisher and readers all run on one core. Every topic
//! of a single-core board is `Local`.
//!
//! [`Smp`] is the lane for a topic whose ends are on different cores of one
//! image: a lock-free single-writer sequence ring whose payload is held as
//! atomic 32-bit words. Its message type must implement
//! [`oxi_plain::Plain`] (a safe, field-wise conversion to words, written by
//! `#[derive(Plain)]`); `Local` keeps any `T: Copy`. `Topic` and
//! `Subscriber` have the same methods in both lanes.
//!
//! [`Shm`] is the lane between two images (separate builds, e.g. the two
//! cores of an STM32H7): the same sequence ring laid out in a region of
//! atomic words both images map, behind a header with a layout hash
//! ([`shm`]). Its topics are views made at init from a checked region
//! ([`Topic::attach`]), not constants.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use core::cell::RefCell;
use critical_section::Mutex;

mod smp;

pub mod shm;

pub use smp::{AtomicImage, READ_ATTEMPTS};

// The generated topic sources name `::oxi_bus`; the crate's own tests
// include them.
#[cfg(test)]
extern crate self as oxi_bus;

mod sealed {
    /// Only `oxi-bus` defines lanes: a lane is a synchronisation protocol
    /// whose correctness the bus proves, not an extension point.
    pub trait Sealed {}
}

/// How a topic's storage is synchronised (ADR-0031).
///
/// Chosen at build time per topic, never at run time. The lanes are
/// [`Local`], [`Smp`] and [`Shm`]; the trait is sealed. It is generic over the
/// message type because a lane decides what it asks of the message:
/// `Local` takes any `T: Copy`, `Smp` only a `T: Plain`.
pub trait Lane<T: Copy>: sealed::Sealed {
    /// The storage of a topic of `N` messages of type `T` in this lane.
    type Cell<const N: usize>: NewCell;
}

/// A lane's storage, constructible in a constant (so that a topic can be a
/// `static`).
///
/// Part of the sealed [`Lane`] machinery; it is public only because the
/// lane's storage type names it.
pub trait NewCell: sealed::Sealed {
    /// An empty cell.
    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const NEW: Self;

    /// An empty cell (loom's atomics cannot be built in a constant).
    #[cfg(loom)]
    fn new() -> Self;
}

/// The single-core lane: a ring behind `critical-section`.
///
/// Correct when the publisher and every reader of the topic run on one core
/// (any interrupt priority). It is the default lane of [`Topic`].
pub enum Local {}

impl sealed::Sealed for Local {}

impl<T: Copy> Lane<T> for Local {
    type Cell<const N: usize> = Mutex<RefCell<local::Ring<T, N>>>;
}

/// The lane for a topic whose publisher and readers are on different cores
/// of one image (ADR-0031): a single-writer sequence ring, lock-free, with
/// the payload in atomic words.
///
/// - One publisher at a time. A `publish` that overlaps another `publish`
///   of the same topic (a second publisher on another core, or one that
///   preempted the first) is refused and counted
///   ([`Topic::refused`]); it never waits and never mixes two messages.
/// - Readers never block the writer and never take a lock. A reader that
///   keeps meeting a write in progress gives up after [`READ_ATTEMPTS`]
///   tries and reports "nothing new" instead of spinning.
pub enum Smp {}

impl sealed::Sealed for Smp {}

/// The lane for a topic whose ends are in different images (separate
/// builds sharing a memory region, ADR-0031 P6): the [`Smp`] protocol over
/// the region's atomic words, with the layout checked by a hash in the
/// region's header ([`shm`]).
///
/// A topic of this lane is attached at init to a [`shm::Region`]
/// ([`Topic::attach`]); [`Topic::new`] gives a detached topic that
/// publishes and reads nothing. Same methods as [`Smp`].
pub enum Shm {}

impl sealed::Sealed for Shm {}

mod local {
    /// The storage of a [`Local`](super::Local) topic.
    pub struct Ring<T, const N: usize> {
        pub(crate) slots: [Option<T>; N],
        /// Total number of messages published so far; the sequence number of
        /// the next one to be written. `u64`: at 8 kHz it takes ~73 million
        /// years to overflow, so wrapping arithmetic is not needed.
        pub(crate) written: u64,
    }
}

use local::Ring;

impl<T, const N: usize> sealed::Sealed for Mutex<RefCell<Ring<T, N>>> {}

impl<T: Copy, const N: usize> NewCell for Mutex<RefCell<Ring<T, N>>> {
    #[cfg(not(loom))]
    #[allow(
        clippy::declare_interior_mutable_const,
        reason = "only ever used by value, to initialise a topic"
    )]
    const NEW: Self = Mutex::new(RefCell::new(Ring {
        slots: [const { None }; N],
        written: 0,
    }));

    #[cfg(loom)]
    fn new() -> Self {
        Mutex::new(RefCell::new(Ring {
            slots: [const { None }; N],
            written: 0,
        }))
    }
}

/// A publish topic with fixed capacity.
///
/// `N` is the capacity of the ring buffer and must be greater than zero (zero
/// capacity is a compile error). The capacity decides how many messages the
/// slowest subscriber can fall behind; the RAM budget grows by
/// `N * size_of::<T>()` (for [`Smp`], `N * (1 + T::WORDS)` words). `L` is
/// the [`Lane`]; leaving it out means [`Local`].
pub struct Topic<T: Copy, const N: usize, L: Lane<T> = Local> {
    ring: L::Cell<N>,
}

impl<T: Copy, const N: usize, L: Lane<T>> Default for Topic<T, N, L> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: Copy, const N: usize, L: Lane<T>> Topic<T, N, L> {
    /// An empty topic. Being `const`, it can be used in a `static` initializer.
    #[cfg(not(loom))]
    #[must_use]
    pub const fn new() -> Self {
        const { assert!(N > 0, "Topic capacity cannot be zero") };
        Self {
            ring: <L::Cell<N> as NewCell>::NEW,
        }
    }

    /// An empty topic (under loom, not `const`).
    #[cfg(loom)]
    #[must_use]
    pub fn new() -> Self {
        const { assert!(N > 0, "Topic capacity cannot be zero") };
        Self {
            ring: <L::Cell<N> as NewCell>::new(),
        }
    }

    /// Capacity.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        N
    }
}

impl<T: Copy, const N: usize> Topic<T, N> {
    /// Converts a sequence number to a ring index.
    #[allow(
        clippy::cast_possible_truncation,
        reason = "the result of mod N is less than N"
    )]
    const fn slot(seq: u64) -> usize {
        (seq % N as u64) as usize
    }

    /// Publishes a message. It does not wait, cannot fail and does not panic.
    pub fn publish(&self, msg: T) {
        critical_section::with(|cs| {
            let mut r = self.ring.borrow_ref_mut(cs);
            let idx = Self::slot(r.written);
            r.slots[idx] = Some(msg);
            r.written += 1;
        });
    }

    /// Total number of messages published so far.
    #[must_use]
    pub fn published(&self) -> u64 {
        critical_section::with(|cs| self.ring.borrow_ref(cs).written)
    }

    /// The most recently published message (read without a cursor).
    ///
    /// For topics that carry state (e.g. the last `Outputs`): the reader only
    /// wants the latest value, and missing the messages in between is not a
    /// problem.
    #[must_use]
    pub fn latest(&self) -> Option<T> {
        critical_section::with(|cs| {
            let r = self.ring.borrow_ref(cs);
            if r.written == 0 {
                None
            } else {
                r.slots[Self::slot(r.written - 1)]
            }
        })
    }

    /// A subscriber that will only see messages published after this call.
    #[must_use]
    pub fn subscribe(&self) -> Subscriber<'_, T, N> {
        Subscriber {
            topic: self,
            next: self.published(),
            lost: 0,
        }
    }

    /// A subscriber that starts at the oldest message still in the buffer.
    ///
    /// This is so a log task that starts later at boot can also write the
    /// samples that came before it.
    #[must_use]
    pub fn subscribe_from_oldest(&self) -> Subscriber<'_, T, N> {
        let written = self.published();
        Subscriber {
            topic: self,
            next: written.saturating_sub(N as u64),
            lost: 0,
        }
    }

    /// Reads the message numbered `seq`.
    ///
    /// Returns: `Ok(Some)` the message, `Ok(None)` not published yet,
    /// `Err(oldest)` the message was overwritten and the oldest sequence in
    /// the buffer is
    /// `oldest`.
    fn read(&self, seq: u64) -> Result<Option<T>, u64> {
        critical_section::with(|cs| {
            let r = self.ring.borrow_ref(cs);
            if seq >= r.written {
                return Ok(None);
            }
            let oldest = r.written.saturating_sub(N as u64);
            if seq < oldest {
                return Err(oldest);
            }
            Ok(r.slots[Self::slot(seq)])
        })
    }
}

/// A subscriber of a topic. It carries its own cursor; it has read-only access
/// to the topic. `L` is the topic's [`Lane`] and defaults to [`Local`].
pub struct Subscriber<'a, T: Copy, const N: usize, L: Lane<T> = Local> {
    topic: &'a Topic<T, N, L>,
    next: u64,
    lost: u64,
}

impl<T: Copy, const N: usize> Subscriber<'_, T, N> {
    /// The next message, or `None` if there is none.
    ///
    /// If the subscriber fell behind, the missed messages are added to the
    /// [`lost`](Self::lost) counter and reading continues from the oldest
    /// message in the buffer.
    pub fn try_recv(&mut self) -> Option<T> {
        loop {
            match self.topic.read(self.next) {
                Ok(Some(m)) => {
                    self.next += 1;
                    return Some(m);
                }
                Ok(None) => return None,
                Err(oldest) => {
                    self.lost += oldest - self.next;
                    self.next = oldest;
                }
            }
        }
    }

    /// Drains the pending messages into `buf` in order; returns the number written.
    ///
    /// This is how the control interrupt gathers all the IMU samples that
    /// arrived in one step into the `Inputs::imu` slice. If `buf` fills up,
    /// the remaining messages wait in the buffer and are not lost.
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
    ///
    /// If it is not zero, either the topic capacity is too small or the
    /// subscriber task cannot keep up; both are information that should go to
    /// telemetry.
    #[must_use]
    pub const fn lost(&self) -> u64 {
        self.lost
    }
}

#[cfg(all(test, not(loom)))]
mod tests;

#[cfg(all(test, not(loom)))]
mod tests_lane;

#[cfg(all(test, not(loom)))]
mod tests_smp;

#[cfg(all(test, not(loom)))]
mod tests_shm;

#[cfg(all(test, loom))]
mod tests_loom;
