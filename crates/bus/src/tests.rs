// SPDX-License-Identifier: GPL-3.0-or-later
//! Bus contract tests.

extern crate std;

use super::*;

#[test]
fn new_subscriber_sees_only_later_messages() {
    let t: Topic<u32, 4> = Topic::new();
    t.publish(1);
    let mut s = t.subscribe();
    assert_eq!(s.try_recv(), None);
    t.publish(2);
    assert_eq!(s.try_recv(), Some(2));
    assert_eq!(s.try_recv(), None);
}

#[test]
fn subscriber_from_oldest_sees_the_buffered_history() {
    let t: Topic<u32, 4> = Topic::new();
    for i in 0..6 {
        t.publish(i);
    }
    let mut s = t.subscribe_from_oldest();
    let mut buf = [0; 8];
    assert_eq!(s.drain_into(&mut buf), 4);
    assert_eq!(&buf[..4], &[2, 3, 4, 5]);
    assert_eq!(
        s.lost(),
        0,
        "messages already gone when the subscriber started do not count as lost"
    );
}

#[test]
fn lagging_subscriber_counts_its_loss_and_continues_from_the_oldest() {
    let t: Topic<u32, 4> = Topic::new();
    let mut s = t.subscribe();
    for i in 0..10 {
        t.publish(i);
    }
    assert_eq!(s.pending(), 4);
    assert_eq!(s.try_recv(), Some(6));
    assert_eq!(s.lost(), 6);
    assert_eq!(s.try_recv(), Some(7));
    assert_eq!(s.lost(), 6);
}

#[test]
fn subscribers_are_independent() {
    let t: Topic<u32, 8> = Topic::new();
    let mut fast = t.subscribe();
    let mut slow = t.subscribe();
    t.publish(10);
    t.publish(20);
    assert_eq!(fast.try_recv(), Some(10));
    assert_eq!(fast.try_recv(), Some(20));
    // The fast subscriber's reads do not affect the slow one's cursor.
    assert_eq!(slow.try_recv(), Some(10));
    assert_eq!(slow.pending(), 1);
}

#[test]
fn last_value_is_read_without_a_cursor() {
    let t: Topic<u32, 2> = Topic::new();
    assert_eq!(t.latest(), None);
    t.publish(5);
    t.publish(6);
    t.publish(7);
    assert_eq!(t.latest(), Some(7));
    assert_eq!(t.published(), 3);
}

#[test]
fn drain_keeps_the_rest_when_the_buffer_fills() {
    let t: Topic<u32, 8> = Topic::new();
    let mut s = t.subscribe();
    for i in 0..5 {
        t.publish(i);
    }
    let mut buf = [0; 3];
    assert_eq!(s.drain_into(&mut buf), 3);
    assert_eq!(buf, [0, 1, 2]);
    assert_eq!(s.pending(), 2, "messages that did not fit must not be lost");
    assert_eq!(s.drain_into(&mut buf), 2);
    assert_eq!(&buf[..2], &[3, 4]);
    assert_eq!(s.lost(), 0);
}

#[test]
fn works_with_capacity_one() {
    let t: Topic<u8, 1> = Topic::new();
    let mut s = t.subscribe();
    t.publish(1);
    t.publish(2);
    assert_eq!(s.try_recv(), Some(2));
    assert_eq!(s.lost(), 1);
}

#[test]
fn topic_can_be_held_as_a_static() {
    // The platform layer must be able to hold the bus as a `static`; `static mut` must not be needed.
    static T: Topic<u16, 4> = Topic::new();
    let mut s = T.subscribe();
    T.publish(42);
    assert_eq!(s.try_recv(), Some(42));
}

#[test]
fn concurrent_publish_and_read_keep_order_and_count() {
    // The host equivalent of the scenario of a driver publishing in an interrupt
    // + a subscriber reading in a task: every message is either received or
    // counted as lost, and the order is never broken.
    const ADET: u64 = 50_000;
    let t: Topic<u64, 16> = Topic::new();
    let mut s = t.subscribe();
    std::thread::scope(|sc| {
        sc.spawn(|| {
            for i in 0..ADET {
                t.publish(i);
            }
        });
        let mut alinan = 0u64;
        let mut son: Option<u64> = None;
        while son != Some(ADET - 1) {
            if let Some(m) = s.try_recv() {
                if let Some(p) = son {
                    assert!(m > p, "order broken: {m} after {p}");
                }
                son = Some(m);
                alinan += 1;
            }
        }
        assert_eq!(
            alinan + s.lost(),
            ADET,
            "received + lost must equal published"
        );
    });
}
