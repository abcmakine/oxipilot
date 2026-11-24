// SPDX-License-Identifier: BSD-3-Clause
//! `derive(Plain)` and the primitive images: values round-trip, small
//! fields share words, invalid patterns give no value.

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

/// The word holding `Message::id` (bits 0..8), `flag` (bit 8) and `mode`
/// (bits 9..11), after `t_us`'s two words.
const SMALL: usize = 2;

#[test]
fn a_derived_type_round_trips_through_its_words() {
    let m = message();
    let w = m.to_words();
    assert_eq!(Message::from_words(&w), Some(m));
    assert_eq!(w[SMALL], 200 | 1 << 8 | 2 << 9);
}

#[test]
fn the_word_count_follows_the_packed_layout() {
    // Event: a 2-bit tag; Big = tag word + u64 (2) + bool and Mode in one
    // word = 4.
    assert_eq!(Event::WORDS, 4);
    // u64 2, {Id, bool, Mode} 1, f32 1, i16 1, usize 2, Option<f32> 2,
    // 3 x Option<(u32, Event)> = 3 x 6, Unit 0, (i8, char) 2.
    assert_eq!(Message::WORDS, 2 + 1 + 1 + 1 + 2 + 2 + 18 + 2);
    assert_eq!(
        <<Message as Plain>::Words as WordArray>::LEN,
        Message::WORDS
    );
}

#[test]
fn small_fields_share_a_word_and_one_that_does_not_fit_starts_the_next() {
    #[derive(Clone, Copy, PartialEq, Debug, Plain)]
    struct S {
        a: u16,
        b: u8,
        c: u16,
        d: bool,
    }
    let s = S {
        a: 0xBEEF,
        b: 0x12,
        c: 0x3456,
        d: true,
    };
    assert_eq!(S::WORDS, 2);
    assert_eq!(s.to_words(), [0x12_BEEF, 0x1_3456]);
    assert_eq!(S::from_words(&s.to_words()), Some(s));
}

#[test]
fn a_type_made_of_small_fields_is_small_and_packs_into_its_container() {
    #[derive(Clone, Copy, PartialEq, Debug, Plain)]
    struct Flags {
        a: bool,
        b: bool,
    }
    #[derive(Clone, Copy, PartialEq, Debug, Plain)]
    struct Outer {
        x: u8,
        f: Flags,
        m: [Mode; 3],
        o: Option<u8>,
        y: f32,
    }
    assert_eq!(Flags::BITS, 2);
    assert_eq!(<[Mode; 3]>::BITS, 6);
    assert_eq!(<Option<u8>>::BITS, 9);
    let v = Outer {
        x: 0xAB,
        f: Flags { a: false, b: true },
        m: [Mode::On, Mode::Fault, Mode::Off],
        o: Some(5),
        y: 1.0,
    };
    let w = v.to_words();
    assert_eq!(Outer::WORDS, 2);
    assert_eq!(
        w[0],
        0xAB | 0b10 << 8 | (1 | 2 << 2) << 10 | (1 | 5 << 1) << 16
    );
    assert_eq!(w[1], 1.0f32.to_bits());
    assert_eq!(Outer::from_words(&w), Some(v));
}

#[test]
fn a_set_bit_that_no_field_uses_is_no_value() {
    let mut w = message().to_words();
    w[SMALL] |= 1 << 11;
    assert_eq!(Message::from_words(&w), None);
    assert_eq!(bool::from_words(&[1]), Some(true));
    assert_eq!(bool::from_words(&[0]), Some(false));
    assert_eq!(bool::from_words(&[2]), None);
    assert_eq!(<[bool; 3] as Field>::get(&[0b1000], 0), None);
    // The idle variant uses only the tag's two bits of its word.
    assert_eq!(Event::from_words(&[1 << 2, 0, 0, 0]), None);
}

#[test]
fn an_enum_tag_with_no_variant_is_no_value() {
    let mut w = message().to_words();
    w[SMALL] |= 3 << 9; // Mode has three variants: 0, 1, 2
    assert_eq!(Message::from_words(&w), None);
    assert_eq!(Mode::from_words(&[2]), Some(Mode::Fault));
    assert_eq!(Mode::from_words(&[3]), None);
    assert_eq!(Mode::from_words(&[u32::MAX]), None);
    assert_eq!(<[Mode; 2] as Field>::get(&[1 | 3 << 2], 0), None);
}

#[test]
fn an_invalid_field_inside_an_enum_payload_is_no_value() {
    // Event::Big: tag word, u64 in words 1..3, bool and Mode in word 3.
    let mut w = Event::Big(1, false, Mode::Off).to_words();
    assert_eq!(Event::from_words(&w), Some(Event::Big(1, false, Mode::Off)));
    w[3] = 3 << 1;
    assert_eq!(Event::from_words(&w), None, "Mode tag 3");
    w[3] = 1 << 3;
    assert_eq!(Event::from_words(&w), None, "a bit past the Mode");
}

#[test]
fn a_small_enum_with_payloads_checks_each_variant_bits() {
    #[derive(Clone, Copy, PartialEq, Debug, Plain)]
    enum Small {
        A,
        B(u8),
        C { x: bool },
    }
    assert_eq!(Small::BITS, 10);
    assert_eq!(Small::C { x: true }.to_words(), [2 | 1 << 2]);
    assert_eq!(Small::B(0xFF).to_words(), [1 | 0xFF << 2]);
    for v in [Small::A, Small::B(7), Small::C { x: false }] {
        assert_eq!(Small::from_words(&v.to_words()), Some(v));
    }
    assert_eq!(Small::from_words(&[2 | 1 << 3]), None, "past C's field");
    assert_eq!(Small::from_words(&[3]), None, "no fourth variant");
    assert_eq!(Small::from_words(&[1 << 10]), None, "past the widest");
}

#[test]
fn explicit_discriminants_do_not_change_the_tag() {
    #[derive(Clone, Copy, PartialEq, Debug, Plain)]
    enum InOrder {
        A = 0,
        B = 1,
    }
    #[derive(Clone, Copy, PartialEq, Debug, Plain)]
    enum Shuffled {
        A = 5,
        B = 2,
    }
    assert_eq!(InOrder::B.to_words(), [1]);
    assert_eq!(Shuffled::A.to_words(), [0]);
    assert_eq!(Shuffled::B.to_words(), [1]);
    assert_eq!(Shuffled::from_words(&[1]), Some(Shuffled::B));
    assert_eq!(InOrder::from_words(&[2]), None);
}

#[test]
fn an_option_tag_that_is_neither_zero_nor_one_is_no_value() {
    assert_eq!(<Option<f32> as Field>::get(&[0, 123], 0), Some(None));
    assert_eq!(<Option<f32> as Field>::get(&[2, 0], 0), None);
    // A small option: tag in bit 0, a None's value bits must be zero.
    assert_eq!(<Option<u8> as Field>::get(&[0], 0), Some(None));
    assert_eq!(<Option<u8> as Field>::get(&[1 | 9 << 1], 0), Some(Some(9)));
    assert_eq!(<Option<u8> as Field>::get(&[0b10], 0), None);
}

#[test]
fn integers_with_bits_outside_their_type_are_no_value() {
    assert_eq!(u8::from_words(&[256]), None);
    assert_eq!(u16::from_words(&[0x1_0000]), None);
    assert_eq!(i8::from_words(&[0x80]), Some(-128));
    assert_eq!(i8::from_words(&[0x100]), None);
    assert_eq!(i16::from_words(&[0xFFFF]), Some(-1));
    assert_eq!(i16::from_words(&[u32::MAX]), None);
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
fn small_array_elements_share_words() {
    let bytes = [1u8, 2, 3, 4, 5, 6];
    assert_eq!(<[u8; 6]>::WORDS, 2);
    let mut w = [0u32; 2];
    bytes.put(&mut w, 0);
    assert_eq!(w, [0x0403_0201, 0x0605]);
    assert_eq!(<[u8; 6] as Field>::get(&w, 0), Some(bytes));
    w[1] |= 1 << 16;
    assert_eq!(<[u8; 6] as Field>::get(&w, 0), None, "past the last byte");
    let name = *b"sixteen-byte-id!";
    let mut n = [0u32; 4];
    name.put(&mut n, 0);
    assert_eq!(<[u8; 16] as Field>::get(&n, 0), Some(name));
}

#[test]
fn an_array_with_one_invalid_element_is_no_value() {
    assert_eq!(
        <[bool; 3] as Field>::get(&[0b101], 0),
        Some([true, false, true])
    );
    assert_eq!(<[bool; 0] as Field>::get(&[], 0), Some([]));
    assert_eq!(<[char; 2] as Field>::get(&[65, 0xD800], 0), None);
}

#[test]
fn too_few_words_are_no_value_not_a_panic() {
    assert_eq!(<u64 as Field>::get(&[1], 0), None);
    assert_eq!(<Message as Field>::get(&[0; 4], 0), None);
    assert_eq!(<Message as Field>::get(&[0; 40], 30), None);
}

#[test]
fn a_short_variant_leaves_the_rest_alone_in_place_and_zero_when_fresh() {
    let none: Option<Event> = None;
    let mut w = [0u32; 6];
    none.put(&mut w, 0);
    assert_eq!(w, [0; 6]);
    assert_eq!(Event::Idle.to_words(), [0; 4], "a fresh image is zero");
    // Written in place (as the bus does), the words past the variant keep
    // what they held and reading ignores them.
    let mut w = Event::Big(9, true, Mode::On).to_words();
    Event::Code(3).put(&mut w, 0);
    assert_eq!(w[0], 2 | 3 << 2);
    assert_eq!(Event::from_words(&w), Some(Event::Code(3)));
}

#[test]
fn an_image_can_start_at_any_word() {
    let m = message();
    let mut w = [0xFFFF_FFFFu32; 40];
    m.put(&mut w, 7);
    assert_eq!(w[6], u32::MAX, "nothing before the image");
    assert_eq!(<Message as Field>::get(&w, 7), Some(m));
}

mod shape_a {
    use oxi_plain::Plain;
    #[derive(Clone, Copy, Plain)]
    pub struct Fix {
        pub lat: i32,
        pub lon: i32,
        pub ok: bool,
    }
}

mod shape_same {
    use oxi_plain::Plain;
    /// Another build's copy of `shape_a::Fix`, under another name.
    #[derive(Clone, Copy, Plain)]
    pub struct Position {
        pub lat: i32,
        pub lon: i32,
        pub ok: bool,
    }
}

mod shape_moved {
    use oxi_plain::Plain;
    /// The same fields and words, two of them swapped.
    #[derive(Clone, Copy, Plain)]
    pub struct Fix {
        pub lon: i32,
        pub lat: i32,
        pub ok: bool,
    }
}

mod shape_retyped {
    use oxi_plain::Plain;
    /// The same names and words, one field's type changed.
    #[derive(Clone, Copy, Plain)]
    pub struct Fix {
        pub lat: i32,
        pub lon: f32,
        pub ok: bool,
    }
}

mod shape_variant {
    use oxi_plain::Plain;
    #[derive(Clone, Copy, Plain)]
    pub enum A {
        Off,
        On(u8),
    }
    pub mod renamed {
        use oxi_plain::Plain;
        #[derive(Clone, Copy, Plain)]
        pub enum A {
            Off,
            Up(u8),
        }
    }
}

#[test]
fn the_shape_fingerprint_follows_the_fields_not_the_type_name() {
    use oxi_plain::Field;
    let a = <shape_a::Fix as Field>::SCHEMA;
    assert_eq!(a, <shape_same::Position as Field>::SCHEMA);
    assert_eq!(
        <shape_a::Fix as Field>::WORDS,
        <shape_moved::Fix as Field>::WORDS
    );
    assert_ne!(a, <shape_moved::Fix as Field>::SCHEMA, "a field moved");
    assert_ne!(a, <shape_retyped::Fix as Field>::SCHEMA, "a field retyped");
    assert_ne!(
        <shape_variant::A as Field>::SCHEMA,
        <shape_variant::renamed::A as Field>::SCHEMA,
        "a variant renamed"
    );
    assert_ne!(<[u8; 3] as Field>::SCHEMA, <[u8; 4] as Field>::SCHEMA);
    assert_ne!(<u32 as Field>::SCHEMA, <i32 as Field>::SCHEMA);
    assert_ne!(<Option<u32> as Field>::SCHEMA, <u32 as Field>::SCHEMA);
}
