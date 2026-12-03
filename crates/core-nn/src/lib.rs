// SPDX-License-Identifier: BSD-3-Clause
//! Fixed-size neural networks for the core (ADR-0054).
//!
//! A model is a dense MLP held as `const` data: layer sizes, `f32`
//! weights and biases, the input normalisation and output scale it was
//! trained with, and a hash of all of it. `tools/nngen` writes each model
//! from its folder `models/<name>/` into [`models`]; nothing here is
//! written by hand per model.
//!
//! The rules are the core's: `f32` only, no allocation, no panic, no
//! clock. [`Model::infer`] returns `None` for a non-finite input or
//! output, and for a model whose tables do not fit together, never a
//! wrong number. Only IEEE `+` and `*` in a fixed order are used (no
//! fused multiply-add, no target intrinsics), so the host and the board
//! compute the same bits and `replay` stays exact.
//!
//! - [`activation`]: the element-wise functions between layers.
//! - [`dense`]: one fully connected layer.
//! - [`norm`]: input clamp and normalisation, output scale.
//! - [`model`]: a whole network ([`Mlp`]) and its forward pass.
//! - [`hash`]: the model's identity, as the log header will carry it.
//! - [`pass`]: a forward pass one layer at a time (a task yields between).
//! - [`testkit`]: `model_tests!`, the tests every generated model gets.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]
#![cfg_attr(
    not(test),
    deny(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

pub mod activation;
pub mod dense;
pub mod hash;
pub mod model;
pub mod models;
pub mod norm;
pub mod pass;
pub mod testkit;

pub use activation::Activation;
pub use model::{Layer, Mlp};
pub use norm::Norm;

/// The result of one inference with what the core needs to judge it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inference<const O: usize> {
    /// The outputs, de-normalised, in the model's units.
    pub y: [f32; O],
    /// How many inputs were outside the range the model was trained on
    /// and were clamped to it (out of distribution).
    pub ood: u8,
}

/// A network the core can ask: `I` inputs in, `O` outputs out.
pub trait Model<const I: usize, const O: usize> {
    /// One full inference. `None` on a non-finite input or output, or a
    /// model whose tables do not fit together.
    fn infer(&self, x: &[f32; I]) -> Option<[f32; O]>;
    /// The model's identity: the hash `nngen` computed of its tables.
    fn hash(&self) -> u32;
    /// Multiply-adds of one inference (the cost the board budgets).
    fn macs(&self) -> u32;
}
