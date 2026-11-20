// SPDX-License-Identifier: GPL-3.0-or-later
//! Lane tests (ADR-0031 P1): leaving the lane out means `Local`.

use super::*;

/// Compiles only if the two types are the same type: a topic or subscriber
/// written without a lane is the `Local` one, not a different type that
/// happens to behave alike.
const _: () = {
    const fn same_topic(t: Topic<u32, 4>) -> Topic<u32, 4, Local> {
        t
    }
    fn same_subscriber<'a>(s: Subscriber<'a, u32, 4>) -> Subscriber<'a, u32, 4, Local> {
        s
    }
    let _ = same_topic;
    let _ = same_subscriber;
};

#[test]
fn a_topic_without_a_lane_is_the_local_topic() {
    let t: Topic<u32, 4, Local> = Topic::new();
    let unnamed: &Topic<u32, 4> = &t;
    let mut s: Subscriber<'_, u32, 4> = unnamed.subscribe();
    t.publish(3);
    assert_eq!(s.try_recv(), Some(3));
}

#[test]
fn a_local_topic_named_explicitly_can_be_a_static() {
    static T: Topic<u16, 2, Local> = Topic::new();
    T.publish(7);
    assert_eq!(T.latest(), Some(7));
}

#[test]
fn the_lane_adds_no_storage() {
    assert_eq!(
        core::mem::size_of::<Topic<u64, 4>>(),
        core::mem::size_of::<Mutex<RefCell<Ring<u64, 4>>>>(),
        "the lane is a type, not a field"
    );
}
