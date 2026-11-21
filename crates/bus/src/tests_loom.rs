// SPDX-License-Identifier: GPL-3.0-or-later
//! Model-checked tests of the `Smp` cell (ADR-0031 P3, gate `loom`).
//!
//! `RUSTFLAGS="--cfg loom" cargo test -p oxi-bus --release --lib`
//!
//! loom runs every closure below under every interleaving of its atomic
//! operations (within the preemption bound) and with every value the
//! memory model lets a load return. The message repeats a counter in each
//! of its words, so a torn copy is visible; the writer publishes message
//! `k` as the counter `k`, so order and loss are checkable exactly.

extern crate std;

use loom::sync::Arc;
use loom::thread;
use oxi_plain::Plain;
use std::vec::Vec;

use super::smp::Count;
use super::*;

#[derive(Clone, Copy, PartialEq, Debug, Plain)]
struct Repeated {
    a: u32,
    b: u32,
    c: u32,
}

impl Repeated {
    fn of(k: u32) -> Self {
        Self { a: k, b: k, c: k }
    }

    fn untorn(self) -> u32 {
        assert!(
            self.a == self.c && self.b == self.c,
            "a torn message was accepted: {self:?}"
        );
        self.c
    }
}

/// Runs `f` under loom with at most `preemptions` forced thread switches
/// per execution (`LOOM_MAX_PREEMPTIONS` overrides it for a deeper run).
fn model(preemptions: usize, f: impl Fn() + Sync + Send + 'static) {
    let mut b = loom::model::Builder::new();
    if b.preemption_bound.is_none() {
        b.preemption_bound = Some(preemptions);
    }
    b.check(f);
}

/// A reader: tries `attempts` times, checks every message it gets, then
/// returns where it stands (next, lost, received counters).
fn read<const N: usize>(s: &mut Subscriber<'_, Repeated, N, Smp>, attempts: usize) -> Vec<u32> {
    let mut got = Vec::new();
    for _ in 0..attempts {
        if let Some(m) = s.try_recv() {
            let k = m.untorn();
            if let Some(&p) = got.last() {
                assert!(k > p, "order broken: {k} after {p}");
            }
            got.push(k);
        }
    }
    got
}

/// One writer of `total` messages, `readers` subscribers that start at the
/// first message, each reads while the writer runs and drains after it
/// finished: every message is received or counted lost, exactly once.
fn writer_and_readers<const N: usize>(readers: usize, total: u32, preemptions: usize) {
    model(preemptions, move || {
        let t: Arc<Topic<Repeated, N, Smp>> = Arc::new(Topic::new());
        let mut handles = Vec::new();
        for _ in 0..readers {
            let t = t.clone();
            handles.push(thread::spawn(move || {
                // Subscribed while the writer may already run: messages
                // gone before this point are not this reader's loss.
                let mut s = t.subscribe_from_oldest();
                let first = s.next;
                let during = read(&mut s, 1);
                (first, s.next, s.lost, during)
            }));
        }
        let writer = {
            let t = t.clone();
            thread::spawn(move || {
                for k in 0..total {
                    t.publish(Repeated::of(k));
                }
            })
        };
        writer.join().expect("writer");
        assert_eq!(t.published(), u64::from(total));
        assert_eq!(t.refused(), 0);
        for h in handles {
            let (first, next, lost, during) = h.join().expect("reader");
            // Continue the same reader's accounting after the writer is done.
            let mut s = Subscriber {
                topic: &*t,
                next,
                lost,
            };
            let after = read(&mut s, total as usize + 1);
            if let (Some(&p), Some(&k)) = (during.last(), after.first()) {
                assert!(k > p, "order broken across the join: {k} after {p}");
            }
            let received = (during.len() + after.len()) as u64;
            assert_eq!(s.next, u64::from(total), "the reader caught up");
            assert_eq!(
                received + s.lost(),
                u64::from(total) - first,
                "received + lost == published, during {during:?} after {after:?}"
            );
            // With N >= total nothing can be overwritten.
            if N >= total as usize {
                assert_eq!(s.lost(), 0);
            }
        }
    });
}

#[test]
fn one_writer_two_readers_latest_value_n1() {
    writer_and_readers::<1>(2, 2, 2);
}

#[test]
fn one_writer_two_readers_queue_n4() {
    writer_and_readers::<4>(2, 3, 2);
}

#[test]
fn one_writer_one_reader_wrap_around_and_overwrite_n2() {
    // Three messages through two slots: message 2 overwrites message 0's
    // slot while a reader may be inside it. (N = 1 above overwrites with
    // two readers; a second reader here does not finish in minutes.)
    writer_and_readers::<2>(1, 3, 2);
}

#[test]
fn one_writer_three_readers_n2() {
    writer_and_readers::<2>(3, 2, 1);
}

/// `latest` from a reader while the writer replaces the only slot: never
/// torn, never older than a value the reader already saw. (Several readers
/// of one slot are the two- and three-reader models above; with `latest`'s
/// retries, two `latest` readers do not finish in minutes.)
#[test]
fn latest_never_goes_back_or_tears_n1() {
    model(2, || {
        let t: Arc<Topic<Repeated, 1, Smp>> = Arc::new(Topic::new());
        let reader = {
            let t = t.clone();
            thread::spawn(move || {
                let mut seen = None;
                for _ in 0..2 {
                    if let Some(m) = t.latest() {
                        let k = m.untorn();
                        if let Some(p) = seen {
                            assert!(k >= p, "latest went back: {k} after {p}");
                        }
                        seen = Some(k);
                    }
                }
            })
        };
        for k in 0..2 {
            t.publish(Repeated::of(k));
        }
        reader.join().expect("reader");
        assert_eq!(t.latest(), Some(Repeated::of(1)));
    });
}

/// Two publishers at once break the one-writer rule: one of two
/// overlapping publishes is refused, nothing is mixed.
#[test]
fn an_overlapping_second_publisher_is_refused_not_mixed() {
    model(2, || {
        let t: Arc<Topic<Repeated, 1, Smp>> = Arc::new(Topic::new());
        let other = {
            let t = t.clone();
            thread::spawn(move || t.publish(Repeated::of(7)))
        };
        t.publish(Repeated::of(9));
        other.join().expect("publisher");
        assert_eq!(t.published() + u64::from(t.refused()), 2);
        if let Some(m) = t.latest() {
            let k = m.untorn();
            assert!(k == 7 || k == 9);
        }
    });
}

/// The 64-bit count across the carry into its high word: a reader never
/// sees a value outside what the writer stored, nor one going back.
#[test]
fn the_count_is_never_torn_across_the_carry() {
    model(2, || {
        let start = u64::from(u32::MAX) - 1;
        let c = Arc::new(Count::starting_at(start));
        let reader = {
            let c = c.clone();
            thread::spawn(move || {
                let a = c.load();
                let b = c.load();
                assert!((start..=start + 3).contains(&a), "torn count {a:#x}");
                assert!(b >= a, "count went back: {b:#x} after {a:#x}");
            })
        };
        for _ in 0..3 {
            let v = c.own();
            c.store(v, v + 1);
        }
        reader.join().expect("reader");
        assert_eq!(c.load(), start + 3);
    });
}

// --- The Shm lane (ADR-0031 P6) ---
//
// The protocol is the Smp cell's, but its words live in a borrowed region
// (indexing into a slice, the count as three words of it) and the region
// is formatted by one image and attached by others. Each thread below is
// an image: it attaches its own view to the one buffer.

mod shm_models {
    use super::*;
    use crate::shm::{Layout, Region, ShmError};
    use loom::sync::atomic::AtomicU32;
    use std::boxed::Box;

    const WORDS: usize = 8 + 3 + 2 * (1 + 3);

    fn layout() -> Layout {
        Layout::new(0x5eed, &[], WORDS)
    }

    /// A fresh region for one execution (leaked: a `Shm` view borrows its
    /// region for `'static`, as the platform's fixed region is).
    fn buffer() -> &'static [AtomicU32] {
        let v: Vec<AtomicU32> = (0..WORDS).map(|_| AtomicU32::new(0)).collect();
        Box::leak(v.into_boxed_slice())
    }

    /// `read` above, for this lane's subscriber.
    fn read<const N: usize>(s: &mut Subscriber<'_, Repeated, N, Shm>, attempts: usize) -> Vec<u32> {
        let mut got = Vec::new();
        for _ in 0..attempts {
            if let Some(m) = s.try_recv() {
                let k = m.untorn();
                if let Some(&p) = got.last() {
                    assert!(k > p, "order broken: {k} after {p}");
                }
                got.push(k);
            }
        }
        got
    }

    fn view<const N: usize>(buf: &'static [AtomicU32]) -> Topic<Repeated, N, Shm> {
        let r = Region::attach(buf, layout()).expect("formatted");
        Topic::attach(&r, 8).expect("inside")
    }

    /// One writer image, one reader image: as `writer_and_readers` for Smp.
    fn shm_writer_and_reader<const N: usize>(total: u32) {
        model(2, move || {
            let buf = buffer();
            Region::format(buf, layout()).expect("fits");
            let reader = thread::spawn(move || {
                let t = view::<N>(buf);
                // Messages gone before it subscribed are not its loss.
                let mut s = t.subscribe_from_oldest();
                let first = s.next;
                let during = read(&mut s, 1);
                (first, s.next, s.lost, during)
            });
            let w = view::<N>(buf);
            for k in 0..total {
                w.publish(Repeated::of(k));
            }
            let (first, next, lost, during) = reader.join().expect("reader");
            let t = view::<N>(buf);
            let mut s = Subscriber {
                topic: &t,
                next,
                lost,
            };
            let after = read(&mut s, total as usize + 1);
            if let (Some(&p), Some(&k)) = (during.last(), after.first()) {
                assert!(k > p, "order broken across the join: {k} after {p}");
            }
            assert_eq!(
                (during.len() + after.len()) as u64 + s.lost(),
                u64::from(total) - first,
                "received + lost == published, during {during:?} after {after:?}"
            );
        });
    }

    #[test]
    fn shm_one_writer_one_reader_latest_value_n1() {
        shm_writer_and_reader::<1>(2);
    }

    #[test]
    fn shm_one_writer_one_reader_wrap_around_n2() {
        shm_writer_and_reader::<2>(3);
    }

    /// An image attaching while the owner formats: refused as not formatted,
    /// or attached to the whole header with every topic empty.
    #[test]
    fn shm_attach_racing_the_format_sees_all_or_nothing() {
        model(2, || {
            let buf = buffer();
            // A stale message count from before the format.
            buf[8].store(5, loom::sync::atomic::Ordering::Relaxed);
            let other = thread::spawn(move || match Region::attach(buf, layout()) {
                Err(ShmError::NotFormatted) => {}
                Ok(r) => {
                    let t: Topic<Repeated, 2, Shm> = Topic::attach(&r, 8).expect("inside");
                    assert_eq!(t.published(), 0, "attached before the format finished");
                }
                Err(e) => panic!("{e:?}"),
            });
            Region::format(buf, layout()).expect("fits");
            other.join().expect("image");
        });
    }
}
