// SPDX-License-Identifier: BSD-3-Clause
//! Hand-written binary encoding.
//!
//! All numbers are little-endian, and `f32` is written with its bit pattern
//! (`to_bits`): every value, `NaN` included, comes back exactly. There are no
//! variable-length integers and no compression; they will come with a separate
//! schema version once the Tier 0 bandwidth is measured.
//!
//! # Schema stability
//!
//! Enum tags (the numbers below) are part of the log schema and are **never
//! renumbered**. The `match` expressions on the encoding side contain no
//! wildcard arm: when a new variant is added to `core-types`, this file does
//! not compile and the schema must be updated deliberately.

#[macro_use]
mod codec;
mod command;
mod events;
mod inputs;
mod outputs;
mod params;
mod plans;
mod tags;
mod vehicle;

pub use codec::{DecodeError, Reader, Wire, Writer};
pub use params::UnknownParams;
pub(crate) use params::{get_params, set_param};
