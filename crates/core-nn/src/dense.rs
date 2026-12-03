// SPDX-License-Identifier: BSD-3-Clause
//! One fully connected layer: `y = W x + b`.
//!
//! The weights are row-major by output (`w[j * n_in + i]`), the layout of
//! PyTorch's `Linear.weight` and ONNX's `Gemm` with `transB = 1`. Each
//! output is summed in a fixed order, the bias first, then the inputs
//! from the first to the last, with a separate multiply and add: the
//! order and rounding are the same on every target.

/// Multiply-adds of a layer with `n_in` inputs and `n_out` outputs.
#[must_use]
pub const fn macs(n_in: u16, n_out: u16) -> u32 {
    // Two u16 values: the product fits in a u32.
    (n_in as u32) * (n_out as u32)
}

/// `y = W x + b`. `None`, with `y` unspecified, when the slices do not
/// fit together (`w.len() != x.len() * y.len()` or `b.len() != y.len()`).
pub fn forward(w: &[f32], b: &[f32], x: &[f32], y: &mut [f32]) -> Option<()> {
    let n_in = x.len();
    let n_out = y.len();
    if b.len() != n_out || w.len() != n_in.checked_mul(n_out)? {
        return None;
    }
    let mut j = 0;
    while j < n_out {
        let row = w.get(j * n_in..(j + 1) * n_in)?;
        let mut acc = *b.get(j)?;
        let mut i = 0;
        while i < n_in {
            acc += *row.get(i)? * *x.get(i)?;
            i += 1;
        }
        *y.get_mut(j)? = acc;
        j += 1;
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_layer_is_weights_times_inputs_plus_bias() {
        let w = [1.0, 2.0, 3.0, -1.0, 0.5, 0.0];
        let b = [0.5, -0.5];
        let mut y = [0.0; 2];
        forward(&w, &b, &[1.0, 1.0, 2.0], &mut y).unwrap();
        assert_eq!(y, [0.5 + 1.0 + 2.0 + 6.0, -0.5 - 1.0 + 0.5]);
    }

    #[test]
    fn tables_that_do_not_fit_are_refused_not_read_past() {
        let mut y = [0.0; 2];
        assert_eq!(forward(&[1.0; 5], &[0.0; 2], &[1.0; 3], &mut y), None);
        assert_eq!(forward(&[1.0; 6], &[0.0; 1], &[1.0; 3], &mut y), None);
    }

    #[test]
    fn the_cost_is_inputs_times_outputs() {
        assert_eq!(macs(6, 8), 48);
        assert_eq!(macs(u16::MAX, u16::MAX), 65535 * 65535);
    }
}
