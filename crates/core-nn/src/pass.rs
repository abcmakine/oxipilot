// SPDX-License-Identifier: BSD-3-Clause
//! A resumable forward pass (ADR-0054 section 8, stage NNb): the same
//! arithmetic as [`Mlp::infer_full`], one layer per call, so a task can
//! yield between layers and never hold its executor for a whole
//! inference. The result is bit for bit the one-call result.

use crate::model::run;
use crate::{Inference, Mlp};

/// One inference in progress over a model of width `W`.
#[derive(Clone, Copy, Debug)]
pub struct Pass<const W: usize> {
    a: [f32; W],
    b: [f32; W],
    /// The current values are in `a` (else in `b`).
    in_a: bool,
    /// The next layer to run.
    next: usize,
    ood: u8,
}

impl<const W: usize> Pass<W> {
    /// Normalises `x` for `m`. `None` on a non-finite input or tables that
    /// do not fit.
    pub fn start<const I: usize, const O: usize>(m: &Mlp<I, O, W>, x: &[f32; I]) -> Option<Self> {
        let mut a = [0.0_f32; W];
        let ood = m.norm.input(x, a.get_mut(..I)?)?;
        Some(Self {
            a,
            b: [0.0_f32; W],
            in_a: true,
            next: 0,
            ood,
        })
    }

    /// Runs the next layer. `Some(true)` once every layer has run,
    /// `Some(false)` while layers remain, `None` when the tables do not
    /// chain.
    pub fn layer<const I: usize, const O: usize>(&mut self, m: &Mlp<I, O, W>) -> Option<bool> {
        let Some(l) = m.layers.get(self.next..=self.next) else {
            return Some(true);
        };
        if self.next > 0
            && m.layers.get(self.next - 1).map(|p| p.outputs) != l.first().map(|c| c.inputs)
        {
            return None;
        }
        // `run` over one layer reads its first buffer, writes the second.
        if self.in_a {
            run(l, &mut self.a, &mut self.b)?;
        } else {
            run(l, &mut self.b, &mut self.a)?;
        }
        self.in_a = !self.in_a;
        self.next += 1;
        Some(self.next >= m.layers.len())
    }

    /// The outputs once every layer has run. `None` before that, or on a
    /// non-finite output.
    pub fn finish<const I: usize, const O: usize>(&self, m: &Mlp<I, O, W>) -> Option<Inference<O>> {
        if self.next < m.layers.len() || self.next == 0 {
            return None;
        }
        let last = if self.in_a { &self.a } else { &self.b };
        let mut y = [0.0_f32; O];
        y.copy_from_slice(last.get(..O)?);
        m.norm.output(&mut y)?;
        Some(Inference { y, ood: self.ood })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::models::example_mlp::MODEL;

    fn by_layers(x: &[f32; 6]) -> Option<Inference<2>> {
        let mut p = Pass::start(&MODEL, x)?;
        let mut calls = 0;
        while !p.layer(&MODEL)? {
            calls += 1;
            assert!(p.finish(&MODEL).is_none(), "not done between layers");
        }
        assert_eq!(calls + 1, MODEL.layers.len());
        p.finish(&MODEL)
    }

    #[test]
    fn a_pass_by_layers_gives_the_same_bits_as_one_call() {
        for k in 0..50_u8 {
            let v = f32::from(k) * 0.37 - 9.0;
            let x = [v, -v, v * 0.5, 0.3, 14.0 + v * 0.1, v.abs()];
            let one = MODEL.infer_full(&x).unwrap_or_else(|| panic!("finite"));
            let two = by_layers(&x).unwrap_or_else(|| panic!("finite"));
            assert_eq!(one.ood, two.ood);
            for (a, b) in one.y.iter().zip(two.y) {
                assert_eq!(a.to_bits(), b.to_bits());
            }
        }
    }

    #[test]
    fn a_non_finite_input_starts_no_pass() {
        assert!(Pass::start(&MODEL, &[f32::NAN, 0.0, 0.0, 0.0, 14.0, 0.0]).is_none());
    }
}
