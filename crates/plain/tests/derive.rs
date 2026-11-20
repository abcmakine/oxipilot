// SPDX-License-Identifier: Apache-2.0
//! `derive(Plain)` and the primitive images: values round-trip, invalid
//! patterns give no value.

use oxi_plain::{Field, Plain, WordArray};

#[derive(Clone, Copy, PartialEq, Debug, Plain)]
enum Mode {
    Off,
    On,
    Fault,
}

#[derive(Clone, Copy, PartialEq, Debug, Plain)]
enum Event {
    Idle,
    Moved { dx: f32, dy: f32 },
    Code(u16),
    Big(u64, bool, Mode),
}

#[derive(Clone, Copy, PartialEq, Debug, Plain)]
struct Id(u8);

#[derive(Clone, Copy, PartialEq, Debug, Plain)]
struct Unit;

/// A message with every kind of field the firmware's types use.
#[derive(Clone, Copy, PartialEq, Debug, Plain)]
struct Message {
    /// Doc comments and visibility are skipped by the parser.
    pub t_us: u64,
    pub(crate) id: Id,
    flag: bool,
    mode: Mode,
    gain: f32,
    offset: i16,
    count: usize,
    limit: Option<f32>,
    items: [Option<(u32, Event)>; 3],
    unit: Unit,
    pair: (i8, char),
}

fn message() -> Message {
    Message {
        t_us: 0x1234_5678_9abc_def0,
        id: Id(200),
        flag: true,
        mode: Mode::Fault,
        gain: -2.5,
        offset: -300,
        count: 7,
        limit: Some(f32::INFINITY),
        items: [
            Some((1, Event::Moved { dx: 1.0, dy: -0.5 })),
            None,
            Some((u32::MAX, Event::Big(u64::MAX, true, Mode::On))),
        ],
        unit: Unit,
        pair: (-128, 'ğ'),
    }
}

/// The word index of `Message::flag`: after `t_us` (2 words) and `id` (1).
const FLAG: usize = 3;
/// The word index of `Message::mode`.
const MODE: usize = 4;

#[test]
fn a_derived_type_round_trips_through_its_words() {
    let m = message();
    let w = m.to_words();
    assert_eq!(Message::from_words(&w), Some(m));
}

#[test]
fn the_word_count_is_the_sum_of_the_fields() {
    // Event: tag + the largest payload (u64 + bool + Mode = 4) = 5.
    assert_eq!(Event::WORDS, 5);
    // u64 2, Id 1, bool 1, Mode 1, f32 1, i16 1, usize 2, Option<f32> 2,
    // 3 x Option<(u32, Event)> = 3 x 7, Unit 0, (i8, char) 2.
    assert_eq!(Message::WORDS, 2 + 1 + 1 + 1 + 1 + 1 + 2 + 2 + 21 + 2);
    assert_eq!(
        <<Message as Plain>::Words as WordArray>::LEN,
        Message::WORDS
    );
}

#[test]
fn a_bool_word_that_is_neither_zero_nor_one_is_no_value() {
    let mut w = message().to_words();
    w[FLAG] = 2;
    assert_eq!(Message::from_words(&w), None);
    assert_eq!(bool::from_words(&[1]), Some(true));
    assert_eq!(bool::from_words(&[0]), Some(false));
    assert_eq!(bool::from_words(&[0x8000_0000]), None);
}

#[test]
fn an_enum_tag_with_no_variant_is_no_value() {
    let mut w = message().to_words();
    w[MODE] = 3; // Mode has three variants: 0, 1, 2
    assert_eq!(Message::from_words(&w), None);
    assert_eq!(Mode::from_words(&[2]), Some(Mode::Fault));
    assert_eq!(Mode::from_words(&[u32::MAX]), None);
    assert_eq!(Event::from_words(&[4, 0, 0, 0, 0]), None);
}

#[test]
fn an_invalid_field_inside_an_enum_payload_is_no_value() {
    // Event::Big's bool is word 3 (tag, u64 lo, u64 hi, bool, Mode).
    let mut w = Event::Big(1, false, Mode::Off).to_words();
    assert_eq!(Event::from_words(&w), Some(Event::Big(1, false, Mode::Off)));
    w[3] = 5;
    assert_eq!(Event::from_words(&w), None);
}

#[test]
fn an_option_tag_that_is_neither_zero_nor_one_is_no_value() {
    assert_eq!(<Option<f32> as Field>::get(&[0, 123]), Some(None));
    assert_eq!(<Option<f32> as Field>::get(&[2, 0]), None);
}

#[test]
fn integers_with_bits_outside_their_type_are_no_value() {
    assert_eq!(u8::from_words(&[256]), None);
    assert_eq!(u16::from_words(&[0x1_0000]), None);
    assert_eq!(i8::from_words(&[(-129i32).cast_unsigned()]), None);
    assert_eq!(i16::from_words(&[(-1i32).cast_unsigned()]), Some(-1));
    assert_eq!(char::from_words(&[0xD800]), None, "a surrogate is no char");
}

#[test]
fn sixty_four_bit_values_are_two_words_low_first() {
    assert_eq!(
        0x0102_0304_0506_0708u64.to_words(),
        [0x0506_0708, 0x0102_0304]
    );
    assert_eq!(i64::from_words(&(-2i64).to_words()), Some(-2));
    assert_eq!(usize::from_words(&usize::MAX.to_words()), Some(usize::MAX));
}

#[test]
fn floats_keep_every_bit_pattern() {
    let nan = f32::from_bits(0x7fc0_1234);
    let back = f32::from_words(&nan.to_words()).map(f32::to_bits);
    assert_eq!(back, Some(0x7fc0_1234), "a NaN payload survives");
    assert_eq!(
        f32::from_words(&(-0.0f32).to_words()).map(f32::to_bits),
        Some(0x8000_0000)
    );
}

#[test]
fn an_array_with_one_invalid_element_is_no_value() {
    let w = [1u32, 0, 7];
    assert_eq!(<[bool; 3] as Field>::get(&w), None);
    assert_eq!(
        <[bool; 3] as Field>::get(&[1, 0, 1]),
        Some([true, false, true])
    );
    assert_eq!(<[bool; 0] as Field>::get(&[]), Some([]));
}

#[test]
fn too_few_words_are_no_value_not_a_panic() {
    assert_eq!(<u64 as Field>::get(&[1]), None);
    assert_eq!(<Message as Field>::get(&[0; 4]), None);
}

#[test]
fn a_none_payload_is_zero_in_a_fresh_image() {
    let none: Option<Event> = None;
    let mut w = [0u32; 6];
    none.put(&mut w);
    assert_eq!(w, [0; 6]);
    let idle = Event::Idle.to_words();
    assert_eq!(
        idle, [0; 5],
        "a short variant leaves the rest of the payload zero"
    );
}
