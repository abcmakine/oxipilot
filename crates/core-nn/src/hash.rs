// SPDX-License-Identifier: BSD-3-Clause
//! A model's identity: CRC-32 (IEEE, reflected, the zlib one) of its
//! canonical bytes.
//!
//! The bytes are, all little-endian: the tag `OXNN1`; the layer count
//! (`u32`); per layer its input and output counts (`u16` each), its
//! activation code (`u8`), its weights and its biases (`f32` bits); then
//! the six normalisation tables in [`Norm`]'s field order, each as its
//! length (`u32`) and its values. Two models with the same hash compute
//! the same function; the log header will carry it (ADR-0054 section 8).

use crate::{Layer, Norm};

/// The hash of a model's tables.
#[must_use]
pub fn model_hash(layers: &[Layer<'_>], norm: &Norm<'_>) -> u32 {
    let mut c = Crc::new();
    c.bytes(b"OXNN1");
    c.len(layers.len());
    for l in layers {
        c.bytes(&l.inputs.to_le_bytes());
        c.bytes(&l.outputs.to_le_bytes());
        c.bytes(&[l.activation.code()]);
        c.floats(l.weights);
        c.floats(l.bias);
    }
    for t in [
        norm.in_mean,
        norm.in_scale,
        norm.in_min,
        norm.in_max,
        norm.out_scale,
        norm.out_offset,
    ] {
        c.len(t.len());
        c.floats(t);
    }
    c.finish()
}

/// Bitwise CRC-32, no table: a model is hashed once, at generation and
/// in its tests.
struct Crc(u32);

impl Crc {
    const fn new() -> Self {
        Self(0xFFFF_FFFF)
    }

    fn bytes(&mut self, data: &[u8]) {
        for &byte in data {
            self.0 ^= u32::from(byte);
            for _ in 0..8 {
                let mask = (self.0 & 1).wrapping_neg();
                self.0 = (self.0 >> 1) ^ (0xEDB8_8320 & mask);
            }
        }
    }

    fn len(&mut self, n: usize) {
        let n = u32::try_from(n).unwrap_or(u32::MAX);
        self.bytes(&n.to_le_bytes());
    }

    fn floats(&mut self, v: &[f32]) {
        for x in v {
            self.bytes(&x.to_bits().to_le_bytes());
        }
    }

    const fn finish(&self) -> u32 {
        !self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_crc_is_the_standard_one() {
        // The CRC-32 check value: "123456789" -> 0xCBF43926.
        let mut c = Crc::new();
        c.bytes(b"123456789");
        assert_eq!(c.finish(), 0xCBF4_3926);
    }

    #[test]
    fn one_weight_changed_changes_the_hash() {
        let norm = Norm {
            in_mean: &[0.0],
            in_scale: &[1.0],
            in_min: &[-1.0],
            in_max: &[1.0],
            out_scale: &[1.0],
            out_offset: &[0.0],
        };
        let layer = |w: &'static [f32]| Layer {
            inputs: 1,
            outputs: 1,
            weights: w,
            bias: &[0.0],
            activation: crate::Activation::Identity,
        };
        let a = model_hash(&[layer(&[1.0])], &norm);
        let b = model_hash(&[layer(&[1.000_000_1])], &norm);
        assert_ne!(a, b);
        assert_eq!(a, model_hash(&[layer(&[1.0])], &norm));
    }
}
