// SPDX-License-Identifier: BSD-3-Clause
//! A whole network as const data, and its forward pass.
//!
//! [`run`] is the pass over slices: the generated [`Mlp`] calls it with
//! two activation buffers on the stack (`W` floats each, the widest
//! layer), and `tools/nngen` calls the same function to check a model
//! against the trainer's outputs before it writes it, so what is checked
//! is what flies.

use crate::{Activation, Inference, Model, Norm, dense};

/// One dense layer and its activation.
#[derive(Clone, Copy, Debug)]
pub struct Layer<'a> {
    /// Input count.
    pub inputs: u16,
    /// Output count.
    pub outputs: u16,
    /// `outputs x inputs` weights, row-major by output.
    pub weights: &'a [f32],
    /// One bias per output.
    pub bias: &'a [f32],
    /// Applied to every output.
    pub activation: Activation,
}

/// A dense network of `I` inputs and `O` outputs whose widest layer
/// (inputs included) has `W` values. Written by `tools/nngen`.
#[derive(Clone, Copy, Debug)]
pub struct Mlp<const I: usize, const O: usize, const W: usize> {
    /// The model's folder name under `models/`.
    pub name: &'static str,
    /// The layers in order.
    pub layers: &'static [Layer<'static>],
    /// Input range and normalisation, output scale.
    pub norm: Norm<'static>,
    /// The hash `nngen` computed of all the tables ([`crate::hash`]).
    pub hash: u32,
}

/// Runs `layers` on the normalised input held in `a[..first.inputs]`,
/// using `a` and `b` in turn. `Some(true)` when the last layer's
/// outputs are in `a`, `Some(false)` when in `b`; `None` when the layers
/// do not chain or a buffer is too short.
pub fn run(layers: &[Layer<'_>], a: &mut [f32], b: &mut [f32]) -> Option<bool> {
    let mut in_a = true;
    let mut width: Option<u16> = None;
    for layer in layers {
        if width.is_some_and(|w| w != layer.inputs) {
            return None;
        }
        let n_in = usize::from(layer.inputs);
        let n_out = usize::from(layer.outputs);
        let (src, dst) = if in_a {
            (a.get(..n_in)?, b.get_mut(..n_out)?)
        } else {
            (b.get(..n_in)?, a.get_mut(..n_out)?)
        };
        dense::forward(layer.weights, layer.bias, src, dst)?;
        layer.activation.apply_all(dst);
        width = Some(layer.outputs);
        in_a = !in_a;
    }
    width.map(|_| in_a)
}

impl<const I: usize, const O: usize, const W: usize> Mlp<I, O, W> {
    /// One inference with its out-of-distribution count. `None` on a
    /// non-finite input or output, or tables that do not fit `I`, `O`
    /// and `W`.
    #[inline(never)]
    pub fn infer_full(&self, x: &[f32; I]) -> Option<Inference<O>> {
        let mut a = [0.0_f32; W];
        let mut b = [0.0_f32; W];
        let ood = self.norm.input(x, a.get_mut(..I)?)?;
        let in_a = run(self.layers, &mut a, &mut b)?;
        let last = if in_a { &a } else { &b };
        let mut y = [0.0_f32; O];
        y.copy_from_slice(last.get(..O)?);
        self.norm.output(&mut y)?;
        Some(Inference { y, ood })
    }

    /// Multiply-adds of one inference.
    #[must_use]
    pub fn macs(&self) -> u32 {
        self.layers.iter().fold(0_u32, |s, l| {
            s.saturating_add(dense::macs(l.inputs, l.outputs))
        })
    }
}

impl<const I: usize, const O: usize, const W: usize> Model<I, O> for Mlp<I, O, W> {
    fn infer(&self, x: &[f32; I]) -> Option<[f32; O]> {
        self.infer_full(x).map(|r| r.y)
    }

    fn hash(&self) -> u32 {
        self.hash
    }

    fn macs(&self) -> u32 {
        Mlp::macs(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // 2 -> 2 (relu) -> 1 (identity), unit normalisation.
    const L: [Layer<'static>; 2] = [
        Layer {
            inputs: 2,
            outputs: 2,
            weights: &[1.0, 1.0, 1.0, -1.0],
            bias: &[0.0, 0.0],
            activation: Activation::Relu,
        },
        Layer {
            inputs: 2,
            outputs: 1,
            weights: &[2.0, 3.0],
            bias: &[1.0],
            activation: Activation::Identity,
        },
    ];
    const NORM: Norm<'static> = Norm {
        in_mean: &[0.0, 0.0],
        in_scale: &[1.0, 1.0],
        in_min: &[-10.0, -10.0],
        in_max: &[10.0, 10.0],
        out_scale: &[1.0],
        out_offset: &[0.0],
    };
    const M: Mlp<2, 1, 2> = Mlp {
        name: "test",
        layers: &L,
        norm: NORM,
        hash: 0,
    };

    #[test]
    fn the_pass_chains_the_layers() {
        // h = relu([3, -1]) = [3, 0]; y = 1 + 2*3 = 7
        assert_eq!(M.infer(&[1.0, 2.0]), Some([7.0]));
        assert_eq!(M.macs(), 6);
    }

    #[test]
    fn a_non_finite_input_gives_none() {
        assert_eq!(M.infer(&[f32::NAN, 0.0]), None);
    }

    #[test]
    fn layers_that_do_not_chain_give_none() {
        const BAD: [Layer<'static>; 2] = [L[0], Layer { inputs: 3, ..L[1] }];
        let m: Mlp<2, 1, 3> = Mlp {
            layers: &BAD,
            ..Mlp {
                name: "bad",
                layers: &L,
                norm: NORM,
                hash: 0,
            }
        };
        assert_eq!(m.infer(&[1.0, 2.0]), None);
    }

    #[test]
    fn a_buffer_narrower_than_a_layer_gives_none() {
        let m: Mlp<2, 1, 1> = Mlp {
            name: "narrow",
            layers: &L,
            norm: NORM,
            hash: 0,
        };
        assert_eq!(m.infer(&[1.0, 2.0]), None);
    }

    #[test]
    fn an_output_that_overflows_gives_none() {
        // y = 1 + 2 * 20 = 41 before the scale; 41 * 3e38 is infinite.
        let m: Mlp<2, 1, 2> = Mlp {
            norm: Norm {
                out_scale: &[3.0e38],
                ..NORM
            },
            ..M
        };
        assert_eq!(m.infer(&[10.0, 10.0]), None);
        assert!(M.infer(&[10.0, 10.0]).is_some());
    }
}
