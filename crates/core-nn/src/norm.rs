// SPDX-License-Identifier: BSD-3-Clause
//! What a model was trained on: input range and normalisation, output
//! scale. They travel with the model, so the caller hands raw values in
//! SI units and gets SI units back.
//!
//! An input is first clamped to `min..max`, the range of the training
//! data (a clamped input counts as out of distribution), then
//! normalised as `(x - mean) * scale`. An output is `y * scale + offset`.

/// The normalisation tables of one model (each slice one entry per
/// input or output).
#[derive(Clone, Copy, Debug)]
pub struct Norm<'a> {
    /// Input mean, subtracted first.
    pub in_mean: &'a [f32],
    /// Input scale, multiplied after (`1 / std` of the training data).
    pub in_scale: &'a [f32],
    /// Lowest input seen in training; lower inputs are clamped to it.
    pub in_min: &'a [f32],
    /// Highest input seen in training; higher inputs are clamped to it.
    pub in_max: &'a [f32],
    /// Output scale.
    pub out_scale: &'a [f32],
    /// Output offset, added after the scale.
    pub out_offset: &'a [f32],
}

impl Norm<'_> {
    /// Clamps and normalises `x` into `out`. `Some(ood)`, the number of
    /// clamped inputs (saturating at 255); `None` for a non-finite input
    /// or tables that do not fit `x`.
    pub fn input(&self, x: &[f32], out: &mut [f32]) -> Option<u8> {
        let n = x.len();
        if out.len() != n
            || self.in_mean.len() != n
            || self.in_scale.len() != n
            || self.in_min.len() != n
            || self.in_max.len() != n
        {
            return None;
        }
        let mut ood: u8 = 0;
        let mut i = 0;
        while i < n {
            let v = *x.get(i)?;
            if !v.is_finite() {
                return None;
            }
            let lo = *self.in_min.get(i)?;
            let hi = *self.in_max.get(i)?;
            let c = if v < lo {
                ood = ood.saturating_add(1);
                lo
            } else if v > hi {
                ood = ood.saturating_add(1);
                hi
            } else {
                v
            };
            *out.get_mut(i)? = (c - *self.in_mean.get(i)?) * *self.in_scale.get(i)?;
            i += 1;
        }
        Some(ood)
    }

    /// Scales the network's raw outputs in place. `None` for a
    /// non-finite result or tables that do not fit `y`.
    pub fn output(&self, y: &mut [f32]) -> Option<()> {
        let n = y.len();
        if self.out_scale.len() != n || self.out_offset.len() != n {
            return None;
        }
        let mut j = 0;
        while j < n {
            let v = y.get_mut(j)?;
            *v = *v * *self.out_scale.get(j)? + *self.out_offset.get(j)?;
            if !v.is_finite() {
                return None;
            }
            j += 1;
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const N: Norm<'static> = Norm {
        in_mean: &[1.0, 0.0],
        in_scale: &[2.0, 1.0],
        in_min: &[0.0, -1.0],
        in_max: &[2.0, 1.0],
        out_scale: &[10.0],
        out_offset: &[-1.0],
    };

    #[test]
    fn inputs_are_shifted_then_scaled() {
        let mut out = [0.0; 2];
        assert_eq!(N.input(&[1.5, 0.5], &mut out), Some(0));
        assert_eq!(out, [1.0, 0.5]);
    }

    #[test]
    fn an_input_outside_the_training_range_is_clamped_and_counted() {
        let mut out = [0.0; 2];
        assert_eq!(N.input(&[5.0, -3.0], &mut out), Some(2));
        assert_eq!(out, [2.0, -1.0]);
    }

    #[test]
    fn a_non_finite_input_is_no_answer() {
        let mut out = [0.0; 2];
        assert_eq!(N.input(&[f32::NAN, 0.0], &mut out), None);
        assert_eq!(N.input(&[0.0, f32::INFINITY], &mut out), None);
    }

    #[test]
    fn outputs_are_scaled_then_offset_and_checked() {
        let mut y = [0.5];
        assert_eq!(N.output(&mut y), Some(()));
        assert_eq!(y, [4.0]);
        let mut y = [f32::MAX];
        assert_eq!(N.output(&mut y), None);
    }
}
