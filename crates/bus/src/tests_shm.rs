// SPDX-License-Identifier: BSD-3-Clause
//! The `Shm` lane (ADR-0031 P6): two images over one region.
//!
//! The two "images" are the modules `image0` and `image1` below: each
//! includes the topic source `oxi_board::placement::topics_rs` generated
//! for its image of one placement (`shm_fixture/`, kept equal to the
//! generator's output by a test in `oxi-board`), and each builds its own
//! views of the one buffer. Nothing is shared between them but the words.

extern crate std;

use core::sync::atomic::{AtomicU32, Ordering};
use std::boxed::Box;
use std::thread;
use std::vec::Vec;

use oxi_plain::Plain;

use crate::shm::{self, HEADER_WORDS, Layout, Region, ShmError};
use crate::{Shm, Topic};

/// The fixture's GNSS fix: 3 words.
#[derive(Clone, Copy, PartialEq, Debug, Plain)]
pub(crate) struct Fix {
    pub(crate) lat: i32,
    pub(crate) lon: i32,
    pub(crate) ok: bool,
}

/// The same words with two fields swapped: another shape.
#[derive(Clone, Copy, PartialEq, Debug, Plain)]
pub(crate) struct FixMoved {
    pub(crate) lon: i32,
    pub(crate) lat: i32,
    pub(crate) ok: bool,
}

/// The fixture's outputs: 5 words.
#[derive(Clone, Copy, PartialEq, Debug, Plain)]
pub(crate) struct Out {
    pub(crate) seq: u32,
    pub(crate) thrust: [f32; 4],
}

/// The fixture's command: stays `Local` on the first image.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Cmd(pub(crate) u8);

#[allow(dead_code, reason = "a whole generated topic source, used in part")]
mod image0 {
    include!("shm_fixture/image0.rs");
}

#[allow(dead_code, reason = "a whole generated topic source, used in part")]
mod image1 {
    include!("shm_fixture/image1.rs");
}

/// The second image built from a manifest whose `fix` is one deeper.
#[allow(dead_code, reason = "a whole generated topic source, used in part")]
mod image1_deeper {
    include!("shm_fixture/image1_deeper.rs");
}

/// A region of `words` words that lives as long as the test process (the
/// platform gives a `'static` borrow of the fixed region the same way).
fn region(words: usize) -> &'static [AtomicU32] {
    let v: Vec<AtomicU32> = (0..words).map(|_| AtomicU32::new(0)).collect();
    Box::leak(v.into_boxed_slice())
}

const fn fix(k: i32) -> Fix {
    Fix {
        lat: k,
        lon: k,
        ok: k % 2 == 0,
    }
}

#[test]
fn both_images_generate_the_same_layout_and_one_formats() {
    assert_eq!(image0::shm::LAYOUT, image1::shm::LAYOUT);
    assert_eq!(image0::shm::LAYOUT.words(), 34);
    assert_eq!((image0::shm::FIX, image0::shm::OUT), (8, 19));
    assert_eq!((image1::shm::FIX, image1::shm::OUT), (8, 19));
    const { assert!(image0::shm::FORMATS && !image1::shm::FORMATS) };
    assert_eq!(image0::shm::ORIGIN, 0x3800_0000);
    assert_ne!(image1_deeper::shm::LAYOUT, image1::shm::LAYOUT);
}

#[test]
fn two_images_exchange_messages_over_one_buffer() {
    let buf = region(image0::shm::LENGTH / 4);
    // Image 0 (the control core's) formats, image 1 attaches.
    let r0 = Region::format(buf, image0::shm::LAYOUT).unwrap();
    let r1 = Region::attach(buf, image1::shm::LAYOUT).unwrap();

    let fix_m4 = image1::Fix::attach(&r1, image1::shm::FIX).unwrap();
    let fix_m7 = image0::Fix::attach(&r0, image0::shm::FIX).unwrap();
    let out_m7 = image0::Out::attach(&r0, image0::shm::OUT).unwrap();
    let out_m4 = image1::Out::attach(&r1, image1::shm::OUT).unwrap();

    let mut sub: image0::FixRx<'_> = fix_m7.subscribe();
    assert_eq!(fix_m7.latest(), None);
    fix_m4.publish(fix(1));
    fix_m4.publish(fix(2));
    assert_eq!(fix_m7.published(), 2);
    assert_eq!(fix_m7.latest(), Some(fix(2)));
    assert_eq!(sub.try_recv(), Some(fix(1)));
    assert_eq!(sub.try_recv(), Some(fix(2)));
    assert_eq!(sub.try_recv(), None);

    // Depth 2: the third message overwrites the first; a late reader that
    // starts at the oldest sees two, one behind loses one.
    let mut behind = fix_m7.subscribe_from_oldest();
    fix_m4.publish(fix(3));
    assert_eq!(behind.pending(), 2);
    assert_eq!(behind.try_recv(), Some(fix(2)));
    assert_eq!(behind.lost(), 1);

    // And the other way.
    let o = Out {
        seq: 7,
        thrust: [0.1, 0.2, 0.3, 0.4],
    };
    out_m7.publish(o);
    assert_eq!(out_m4.latest(), Some(o));
    let mut buf_out = [o; 4];
    let mut s = out_m4.subscribe_from_oldest();
    assert_eq!(s.drain_into(&mut buf_out), 1);
    assert_eq!((fix_m4.refused(), out_m7.refused()), (0, 0));
}

#[test]
fn a_region_with_another_layout_is_refused_before_any_message_is_read() {
    let buf = region(64);
    assert_eq!(
        Region::attach(buf, image1::shm::LAYOUT).err(),
        Some(ShmError::NotFormatted)
    );
    let r0 = Region::format(buf, image0::shm::LAYOUT).unwrap();
    image0::Fix::attach(&r0, image0::shm::FIX)
        .unwrap()
        .publish(fix(5));
    // A build of the manifest with `fix` one deeper.
    let theirs = image1_deeper::shm::LAYOUT;
    assert_eq!(
        Region::attach(buf, theirs).err(),
        Some(ShmError::Layout {
            found: image0::shm::LAYOUT.hash(),
            expected: theirs.hash(),
        })
    );
    // Another protocol version in the header.
    buf[1].store(shm::PROTOCOL + 1, Ordering::Relaxed);
    assert_eq!(
        Region::attach(buf, image1::shm::LAYOUT).err(),
        Some(ShmError::Protocol {
            found: shm::PROTOCOL + 1
        })
    );
    buf[1].store(shm::PROTOCOL, Ordering::Relaxed);
    assert!(Region::attach(buf, image1::shm::LAYOUT).is_ok());
    // Too small for the layout.
    assert_eq!(
        Region::format(region(33), image0::shm::LAYOUT).err(),
        Some(ShmError::TooSmall { need: 34, have: 33 })
    );
}

#[test]
fn a_moved_field_changes_the_layout_hash() {
    let fp = shm::schema::<Fix>();
    assert_ne!(fp, shm::schema::<FixMoved>());
    let ours = Layout::new(1, &[fp], 19);
    let moved = Layout::new(1, &[shm::schema::<FixMoved>()], 19);
    assert_ne!(ours.hash(), moved.hash());
    let buf = region(19);
    Region::format(buf, ours).unwrap();
    assert!(matches!(
        Region::attach(buf, moved),
        Err(ShmError::Layout { .. })
    ));
}

#[test]
fn a_detached_topic_publishes_and_reads_nothing() {
    let t: image0::Fix = Topic::new();
    assert!(!t.is_attached());
    t.publish(fix(1));
    assert_eq!(t.refused(), 1);
    assert_eq!((t.published(), t.latest()), (0, None));
    assert_eq!(t.subscribe().try_recv(), None);
}

#[test]
fn a_topic_must_lie_inside_the_layout_after_the_header() {
    let r = Region::format(region(64), image0::shm::LAYOUT).unwrap();
    let w = image0::Fix::WORDS;
    assert_eq!(w, 11);
    for at in [0, HEADER_WORDS - 1, 34 - w + 1, usize::MAX] {
        assert_eq!(
            image0::Fix::attach(&r, at).err(),
            Some(ShmError::Outside { at, words: w }),
            "{at}"
        );
    }
    assert!(image0::Fix::attach(&r, 34 - w).is_ok());
}

#[test]
fn torn_and_overwritten_reads_are_dropped() {
    let buf = region(64);
    let r = Region::format(buf, image0::shm::LAYOUT).unwrap();
    let t = image0::Fix::attach(&r, image0::shm::FIX).unwrap();
    let mut s = t.subscribe();
    t.publish(fix(1));
    // Message 0 is in slot 0: its mark is word FIX + 3, its image follows.
    let mark = &buf[image0::shm::FIX + 3];
    let good = mark.load(Ordering::Relaxed);
    // A writer in the middle of the slot (odd mark, half of a new image).
    mark.store(good + 1, Ordering::Relaxed);
    buf[image0::shm::FIX + 4].store(99, Ordering::Relaxed);
    assert_eq!(t.latest(), None, "a slot being written is not read");
    // The slot now carries a newer message's mark: message 0 is gone.
    mark.store(good + 4, Ordering::Relaxed);
    assert_eq!(s.try_recv(), None);
    assert_eq!(s.lost(), 1);
    assert_eq!(t.latest(), None);
    // The real writer goes on: slot 1, then slot 0 again with a fresh mark.
    t.publish(fix(2));
    t.publish(fix(3));
    assert_eq!(t.latest(), Some(fix(3)));
    assert_eq!(s.try_recv(), Some(fix(2)));
}

/// One writer image, two reader images (the second built independently),
/// all over one buffer on real threads: no torn message is accepted, order
/// is kept, received + lost = published.
#[test]
fn stress_a_writer_and_two_reader_images() {
    const TOTAL: i32 = 300_000;
    let buf = region(64);
    let r0 = Region::format(buf, image0::shm::LAYOUT).unwrap();
    let writer: &'static image1::Fix = Box::leak(Box::new({
        let r1 = Region::attach(buf, image1::shm::LAYOUT).unwrap();
        image1::Fix::attach(&r1, image1::shm::FIX).unwrap()
    }));
    let reader: &'static image0::Fix = Box::leak(Box::new(
        image0::Fix::attach(&r0, image0::shm::FIX).unwrap(),
    ));
    let readers: Vec<_> = (0..2)
        .map(|_| {
            // Subscribed before the writer starts: every message counts.
            let mut s = reader.subscribe();
            thread::spawn(move || {
                let mut got = 0u64;
                let mut last = -1;
                loop {
                    if let Some(m) = s.try_recv() {
                        assert!(m.lat == m.lon && m.ok == (m.lat % 2 == 0), "torn: {m:?}");
                        assert!(m.lat > last, "order: {} after {last}", m.lat);
                        last = m.lat;
                        got += 1;
                    } else if reader.published() == TOTAL as u64 && s.pending() == 0 {
                        break;
                    }
                    if let Some(m) = reader.latest() {
                        assert!(m.lat == m.lon, "torn latest: {m:?}");
                    }
                }
                (got, s.lost())
            })
        })
        .collect();
    for k in 0..TOTAL {
        writer.publish(fix(k));
    }
    for h in readers {
        let (got, lost) = h.join().unwrap();
        assert_eq!(got + lost, TOTAL as u64);
    }
    assert_eq!(writer.refused(), 0);
}

/// The lane parameter is what the generated alias says.
#[test]
fn the_generated_alias_is_the_shm_lane() {
    let t: Topic<Fix, 2, Shm> = image1::Fix::new();
    assert_eq!(t.capacity(), 2);
}

/// The firmware's GNSS solution crosses the Cube Orange+'s two images
/// (ADR-0031 P8b): 15 words (`tasks.toml` `[topic.gnss_fix] words`), and
/// every field comes back as it was published, the UTC time's two words
/// and a negative latitude included.
#[test]
fn a_gnss_fix_crosses_the_region_whole() {
    use core_types::{GnssFix, GnssFixType, SensorId, Timestamp, Vec3};
    assert_eq!(shm::image_words::<GnssFix>(), 15);
    const WORDS: usize = HEADER_WORDS + shm::topic_words(15, 2);
    let layout = Layout::new(0x9b, &[shm::schema::<GnssFix>()], WORDS);
    let buf = region(WORDS);
    let r7 = Region::format(buf, layout).unwrap();
    let r4 = Region::attach(buf, layout).unwrap();
    let m4 = Topic::<GnssFix, 2, Shm>::attach(&r4, HEADER_WORDS).unwrap();
    let m7 = Topic::<GnssFix, 2, Shm>::attach(&r7, HEADER_WORDS).unwrap();
    let f = GnssFix {
        t: Timestamp::from_micros(5_000_123),
        id: SensorId(0),
        fix_type: GnssFixType::Fix3d,
        lat_1e7: -338_712_345,
        lon_1e7: 1_512_098_765,
        alt_mm: 41_250,
        vel_ned_mps: Vec3::new(1.5, -0.25, 0.125),
        h_acc_m: 0.8,
        v_acc_m: 1.2,
        s_acc_mps: 0.15,
        satellites: 17,
        utc_us: 1_796_000_000_123_456,
    };
    m4.publish(f);
    assert_eq!(m7.latest(), Some(f));
}

/// A compass sample crosses whole (ADR-0031 P8c): the firmware's
/// `mag::Raw` holds one `MagSample` (6 words) and the image's rotation
/// code (7 words with it, `tasks.toml` `[topic.mag_raw] words`); the
/// field's signs and the time stamp come back as published.
#[test]
fn a_compass_sample_crosses_the_region_whole() {
    use core_types::{MagSample, SensorId, Timestamp, Vec3};
    assert_eq!(shm::image_words::<MagSample>(), 6);
    const WORDS: usize = HEADER_WORDS + shm::topic_words(6, 2);
    let layout = Layout::new(0x9c, &[shm::schema::<MagSample>()], WORDS);
    let buf = region(WORDS);
    let r7 = Region::format(buf, layout).unwrap();
    let r4 = Region::attach(buf, layout).unwrap();
    let m4 = Topic::<MagSample, 2, Shm>::attach(&r4, HEADER_WORDS).unwrap();
    let m7 = Topic::<MagSample, 2, Shm>::attach(&r7, HEADER_WORDS).unwrap();
    let s = MagSample {
        t: Timestamp::from_micros(7_000_020),
        id: SensorId(0),
        field_gauss: Vec3::new(0.21, -0.03, -0.42),
    };
    m4.publish(s);
    assert_eq!(m7.latest(), Some(s));
}
