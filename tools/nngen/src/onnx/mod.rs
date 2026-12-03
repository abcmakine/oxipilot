// SPDX-License-Identifier: BSD-3-Clause
//! Reading the layers of `models/<name>/model.onnx` (ADR-0054 stage NNd).
//!
//! A protobuf reader of nngen's own ([`wire`]; no protobuf or ONNX crate,
//! DL-new-onnx), the ONNX messages it needs ([`proto`]) and the walk
//! from the graph to `core-nn`'s layers ([`map`]). The subset is what the
//! reference runner executes:
//!
//! - `Gemm` (`alpha` = `beta` = 1, `transA` 0, `transB` 0 or 1, bias
//!   optional), or `MatMul` followed by `Add` of a bias: a dense layer;
//! - `Relu`, or `Clip` with min -1 and max 1 (hard-tanh, from attributes
//!   or from constant inputs): the activation after a dense layer;
//! - `Identity`, and `Flatten` with axis 1 of a `[1, n]` tensor: nothing;
//! - `Constant`: a tensor for another node's input.
//!
//! The graph is one chain from one float input (`[n]` or `[1, n]`, the
//! first dimension may be a named batch size) to one output. Tensors are
//! float, from `raw_data` (little-endian) or `float_data`, stored inside
//! the file. Anything else is an error that names the node's op type and
//! name, or the tensor; malformed bytes are an error, never a panic.
//! Names, units, normalisation, output scale, origin and licence are not
//! in ONNX: they come from `model.json` ([`crate::read`]).

mod map;
mod proto;
mod wire;

#[cfg(test)]
mod encode;
#[cfg(test)]
mod tests;

use crate::read::Rows;

/// The layers of an ONNX file's bytes.
pub fn layers(bytes: &[u8]) -> Result<Vec<Rows>, String> {
    map::layers(proto::model(bytes)?)
}
