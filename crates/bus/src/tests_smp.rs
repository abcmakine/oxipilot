// SPDX-License-Identifier: GPL-3.0-or-later
//! The `Smp` lane (ADR-0031 P3): the contract tests of `tests.rs`, unchanged,
//! run against it, then what only this lane has.

extern crate std;

use super::*;
use oxi_plain::Plain;

/// Inside this module and the contract tests below it, a topic is an `Smp`
/// topic.
type Topic<T, const N: usize> = crate::Topic<T, N, Smp>;

/// `tests.rs` itself, compiled a second time with `Topic` meaning the `Smp`
/// lane: one behaviour, two lanes, single-threaded and threaded.
#[path = "tests.rs"]
#[allow(
    clippy::duplicate_mod,
    reason = "deliberate: the same contract compiled once per lane"
)]
mod contract;

/// A message whose every word is the same counter: a torn copy (words of
/// two different messages) is visible as words that differ.
#[derive(Clone, Copy, PartialEq, Debug, Plain)]
struct Repeated {
    a: u32,
    b: u32,
    c: u64,
    d: f32,
}

impl Repeated {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "test counter, below 2^24"
    )]
    fn of(k: u64) -> Self {
        Self {
            a: k as u32,
            b: k as u32,
            c: k,
            d: k as f32,
        }
    }

    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "test counter, below 2^24"
    )]
    fn untorn(&self) -> Option<u64> {
        let k = self.c;
        (u64::from(self.a) == k && u64::from(self.b) == k && self.d == k as f32).then_some(k)
    }
}

#[test]
fn an_smp_topic_can_be_a_static() {
    static T: crate::Topic<Repeated, 2, Smp> = crate::Topic::new();
    T.publish(Repeated::of(3));
    assert_eq!(T.latest(), Some(Repeated::of(3)));
}

#[test]
fn the_largest_firmware_message_crosses_an_smp_topic_unchanged() {
    use core_types::{Event, Outputs, Timestamp, Vec3};
    let t: Topic<Outputs, 2> = Topic::new();
    let mut s = t.subscribe();
    let mut o = Outputs::safe(Timestamp::from_micros(123_456_789));
    o.actuators.motors[3] = 0.625;
    o.rate_sp_rps = Vec3::new(1.0, -2.0, 0.5);
    o.height_m = 12.5;
    o.step_duration = Some(core_types::Duration::from_micros(-17));
    o.events.push(Timestamp::from_micros(5), Event::RcLost);
    o.events.push(
        Timestamp::from_micros(6),
        Event::BatteryWarning { voltage_v: 13.9 },
    );
    t.publish(o);
    assert_eq!(s.try_recv(), Some(o));
    assert_eq!(t.latest(), Some(o));
}

#[test]
fn a_publish_never_takes_the_topic_as_busy_when_alone() {
    let t: Topic<u32, 2> = Topic::new();
    for i in 0..10 {
        t.publish(i);
    }
    assert_eq!(t.refused(), 0, "one publisher is never refused");
}

#[test]
fn storage_is_one_sequence_word_plus_the_image_per_slot() {
    use core::mem::size_of;
    // Repeated: 2 + 2 + 1 = 5 words; slot = 6 words. Plus the count (3
    // words), the busy flag and the refused counter.
    let ring = size_of::<crate::Topic<Repeated, 4, Smp>>();
    assert!(ring >= 4 * 6 * 4 + 3 * 4, "{ring} bytes");
    assert!(ring <= 4 * 6 * 4 + 3 * 4 + 8, "{ring} bytes");
}

/// One writer, readers on other threads: no torn message is ever accepted,
/// order holds, and received + lost is exactly what was published. Also
/// measures how often `latest` gave up ("no value this time") once a value
/// existed: the bound ADR-0031 says the stress run measures.
#[test]
fn stress_one_writer_three_readers_on_threads() {
    const COUNT: u64 = 4_000_000;
    let t: crate::Topic<Repeated, 4, Smp> = crate::Topic::new();
    let mut gave_up = 0u64;
    let mut latest_reads = 0u64;
    let start = std::sync::Barrier::new(4);
    std::thread::scope(|sc| {
        let start = &start;
        let t = &t;
        sc.spawn(move || {
            start.wait();
            for k in 0..COUNT {
                t.publish(Repeated::of(k));
            }
        });
        let readers: [_; 2] = core::array::from_fn(|_| {
            sc.spawn(move || {
                let mut s = t.subscribe();
                start.wait();
                let mut received = 0u64;
                let mut last: Option<u64> = None;
                while last != Some(COUNT - 1) {
                    if let Some(m) = s.try_recv() {
                        let k = m.untorn().expect("a torn message was accepted");
                        if let Some(p) = last {
                            assert!(k > p, "order broken: {k} after {p}");
                        }
                        last = Some(k);
                        received += 1;
                    }
                }
                assert_eq!(received + s.lost(), COUNT, "received + lost != published");
            })
        });
        start.wait();
        let mut seen = 0u64;
        while seen != COUNT - 1 {
            match t.latest() {
                Some(m) => {
                    let k = m.untorn().expect("a torn latest value");
                    assert!(k >= seen, "latest went back: {k} after {seen}");
                    seen = k;
                }
                None if t.published() > 0 => gave_up += 1,
                None => {}
            }
            latest_reads += 1;
        }
        for r in readers {
            r.join().expect("reader");
        }
    });
    assert_eq!(t.refused(), 0);
    std::println!(
        "latest(): {gave_up} of {latest_reads} calls gave up after {READ_ATTEMPTS} attempts"
    );
}

/// Two publishers at once break the one-writer rule; the cell refuses the
/// overlapping publish instead of mixing two messages.
#[test]
fn stress_two_publishers_are_refused_not_mixed() {
    const EACH: u64 = 200_000;
    let t: crate::Topic<Repeated, 2, Smp> = crate::Topic::new();
    std::thread::scope(|sc| {
        let t = &t;
        for _ in 0..2 {
            sc.spawn(move || {
                for k in 0..EACH {
                    t.publish(Repeated::of(k));
                }
            });
        }
        sc.spawn(move || {
            let mut s = t.subscribe_from_oldest();
            for _ in 0..EACH {
                if let Some(m) = s.try_recv() {
                    m.untorn().expect("two publishers mixed a message");
                }
            }
        });
    });
    assert_eq!(
        t.published() + u64::from(t.refused()),
        2 * EACH,
        "every publish is either published or refused"
    );
}
