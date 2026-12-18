// SPDX-License-Identifier: BSD-3-Clause
//! The word image of a plain message type (ADR-0031, decision 4 as amended
//! 2026-11-20).
//!
//! A message that crosses a core is stored in the bus as 32-bit words held
//! in atomics, so that a reader racing the writer can never cause a data
//! race; a torn copy is detected by the bus's sequence check and thrown
//! away. This crate is the conversion between a message type and those
//! words, written in safe Rust: field by field with `f32::to_bits` /
//! `from_bits`, integer conversions, and two words for a 64-bit value. No
//! transmute, no byte view of memory, no padding question: the image is
//! defined by the fields, not by the layout.
//!
//! - [`Field`] is the conversion itself (any `Copy` value made of fields:
//!   primitives, `Option`, arrays, tuples, and derived types). It writes to
//!   a [`Sink`] and reads from a [`Source`] word by word, so the bus stores
//!   straight into its atomics and loads straight out of them: there is no
//!   intermediate copy of the image. Its word count is [`Field::WORDS`].
//! - Small values share words. A value of at most 32 bits that is not a
//!   whole word (`bool` 1 bit, `u8`/`i8` 8, `u16`/`i16` 16, a fieldless
//!   enum's tag, and any struct, enum, array or `Option` built only of such
//!   values that fits in 32 bits) declares its width in [`Field::BITS`];
//!   consecutive such fields are packed into one word, low bits first, and
//!   a field that would cross a word boundary starts the next word. Whole
//!   words (`u32`, `i32`, `f32`, `char`, 64-bit values, larger composites)
//!   start on a word boundary.
//! - [`Plain`] is what the bus asks of a topic's message type: a `Field`
//!   whose word image has a concrete array type, [`Plain::Words`], so that
//!   the bus can size its storage on stable Rust (no `generic_const_exprs`).
//!   `#[derive(Plain)]` writes both impls for a struct or an enum without
//!   generic parameters.
//!
//! Decoding is fallible: an enum tag with no variant, an integer word with
//! bits outside its type, an `Option` tag that is neither 0 nor 1, a set
//! bit in a word's unused part all give `None`, never an invalid value.
//! The only bits not checked are whole words past the end of a shorter enum
//! variant (or of a `None`): they are not part of that value's image, and a
//! writer that stores in place does not touch them.
//!
//! ```
//! use oxi_plain::Plain;
//!
//! #[derive(Clone, Copy, PartialEq, Debug, Plain)]
//! struct Sample {
//!     t_us: u64,
//!     ok: bool,
//!     level: u8,
//!     value: f32,
//! }
//!
//! let s = Sample { t_us: 7, ok: true, level: 3, value: 1.5 };
//! let w: [u32; 4] = s.to_words();
//! assert_eq!(w[2], 1 | 3 << 1, "ok and level share a word");
//! assert_eq!(Sample::from_words(&w), Some(s));
//!
//! let mut bad = w;
//! bad[2] |= 1 << 9; // a bit no field uses
//! assert_eq!(Sample::from_words(&bad), None);
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// Writes the [`Field`] and [`Plain`] impls of a struct or enum.
///
/// Every field must implement [`Field`]. A struct's image is its fields'
/// images in declaration order, small fields packed (see the crate
/// documentation); an enum's is a tag (the variant's declaration index, in
/// as few bits as the variant count needs) followed by the variant's
/// fields, laid out like a struct's after the tag. Generic types and unions
/// are refused.
pub use oxi_plain_derive::Plain;

mod words;
pub use words::{Sink, Source};
mod field;
pub use field::{Field, Plain, WordArray};
mod impls;

/// The layout rules and the packing helpers the derive's code calls.
///
/// A field list is laid out from a starting bit: a small field (`BITS >
/// 0`) goes at the current bit unless it would cross a word boundary, then
/// at the next word; any other field starts at the next word boundary. All
/// positions are constants, so the generated code has no run-time offset
/// arithmetic; the [`Packer`] and [`Unpacker`] hold the one word being
/// filled in a register and touch each word of the image once.
pub mod layout;

/// The shape fingerprint behind [`Field::SCHEMA`]: FNV-1a (64 bit) over
/// names and numbers, in `const fn`s, so a fingerprint is a constant of
/// the build.
///
/// It identifies the *shape* of an image, not the Rust type: a type renamed
/// with the same fields keeps its fingerprint, a field renamed, moved,
/// retyped, added or removed changes it, and so does an array length or a
/// variant. It is not a cryptographic hash; it guards against two builds
/// disagreeing by mistake, not against an adversary.
pub mod schema;
