// SPDX-License-Identifier: BSD-3-Clause
//! The golden check: the trainer's outputs against `core-nn`'s forward
//! pass, the same code the board runs.

use core_nn::model::run;
use core_nn::testkit::golden_close;

use crate::read::{Golden, Model};

/// The model's tables as `core-nn` sees them.
pub struct Tables<'a> {
    /// The layers.
    pub layers: Vec<core_nn::Layer<'a>>,
    /// The normalisation.
    pub norm: core_nn::Norm<'a>,
}

/// Columns of the normalisation, kept alive while [`Tables`] borrows them.
pub struct Columns {
    cols: [Vec<f32>; 6],
}

impl Columns {
    /// The six normalisation columns of `m`.
    pub fn of(m: &Model) -> Self {
        Self {
            cols: [
                m.inputs.iter().map(|x| x.mean).collect(),
                m.inputs.iter().map(|x| x.scale).collect(),
                m.inputs.iter().map(|x| x.min).collect(),
                m.inputs.iter().map(|x| x.max).collect(),
                m.outputs.iter().map(|y| y.scale).collect(),
                m.outputs.iter().map(|y| y.offset).collect(),
            ],
        }
    }

    /// `m`'s tables over these columns.
    pub fn tables<'a>(&'a self, m: &'a Model) -> Tables<'a> {
        let [mean, scale, min, max, out_scale, out_offset] = &self.cols;
        Tables {
            layers: m
                .layers
                .iter()
                .map(|l| core_nn::Layer {
                    inputs: l.inputs,
                    outputs: l.outputs,
                    weights: &l.weights,
                    bias: &l.bias,
                    activation: l.activation,
                })
                .collect(),
            norm: core_nn::Norm {
                in_mean: mean,
                in_scale: scale,
                in_min: min,
                in_max: max,
                out_scale,
                out_offset,
            },
        }
    }
}

/// One inference over the tables, as `Mlp::infer` does it.
fn infer(t: &Tables<'_>, width: usize, x: &[f32], n_out: usize) -> Option<Vec<f32>> {
    let mut a = vec![0.0_f32; width];
    let mut b = vec![0.0_f32; width];
    t.norm.input(x, a.get_mut(..x.len())?)?;
    let in_a = run(&t.layers, &mut a, &mut b)?;
    let mut y = if in_a { a } else { b };
    y.truncate(n_out);
    t.norm.output(&mut y)?;
    Some(y)
}

/// Runs every golden input; the worst absolute error, or why the model
/// is refused.
pub fn golden(m: &Model, g: &Golden) -> Result<f32, String> {
    let cols = Columns::of(m);
    let t = cols.tables(m);
    let mut worst = 0.0_f32;
    for (k, (x, want)) in g.inputs.iter().zip(&g.outputs).enumerate() {
        let got = infer(&t, m.width(), x, m.outputs.len())
            .ok_or_else(|| format!("{}: golden pair {k}: core-nn gives no answer", m.name))?;
        for (j, (a, w)) in got.iter().zip(want).enumerate() {
            if !golden_close(*a, *w) {
                return Err(format!(
                    "{}: golden pair {k}, output {j} ({}): core-nn {a}, trainer {w}",
                    m.name, m.outputs[j].name
                ));
            }
            worst = worst.max((a - w).abs());
        }
    }
    Ok(worst)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::read;

    fn pair(tag: &str, out: f32) -> Result<f32, String> {
        let m = read::tests::model_json(&read::tests::file(tag, |s| s)).unwrap();
        let g = Golden {
            inputs: vec![vec![1.0, 1.0]],
            outputs: vec![vec![out]],
        };
        golden(&m, &g)
    }

    #[test]
    fn the_trainer_s_output_passes() {
        // 0.5 + 1 * 1 + 2 * 1
        assert_eq!(pair("g-ok", 3.5), Ok(0.0));
    }

    #[test]
    fn an_output_the_rust_model_does_not_give_is_refused() {
        let e = pair("g-bad", 3.6).unwrap_err();
        assert!(e.contains("trainer 3.6"), "{e}");
    }
}
