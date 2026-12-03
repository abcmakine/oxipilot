// SPDX-License-Identifier: BSD-3-Clause
//! Reading and checking `model.json` and `golden.json`.
//!
//! `model.json` (format `oxipilot-mlp-1`), as a trainer writes it:
//!
//! ```text
//! {
//!   "format": "oxipilot-mlp-1",
//!   "name": "<folder name>",
//!   "origin": "<where the training data came from>",
//!   "licence": "<licence of the weights, e.g. BSD-3-Clause>",
//!   "inputs":  [ { "name": "..", "unit": "..", "mean": 0, "scale": 1, "min": -1, "max": 1 }, ... ],
//!   "outputs": [ { "name": "..", "unit": "..", "scale": 1, "offset": 0 }, ... ],
//!   "layers":  [ { "activation": "relu" | "hardtanh" | "identity",
//!                  "weights": [[w per input] per output],      // PyTorch Linear.weight
//!                  "bias": [b per output] }, ... ]
//! }
//! ```
//!
//! An input is clamped to `min..max`, then `(x - mean) * scale`; an
//! output is `y * scale + offset`. `golden.json` is
//! `{ "inputs": [[..]], "outputs": [[..]] }`, raw units both.
//!
//! **With an ONNX file** (stage NNd): when `models/<name>/model.onnx`
//! exists, the layers come from it ([`crate::onnx`] reads the subset the
//! runner executes) and `model.json` is written without `"layers"`. ONNX
//! carries no input names, units, normalisation, training range, output
//! scale and offset, origin or licence, so `model.json` still holds all
//! of those, in the order of the network's input and output vectors. A
//! folder with both an ONNX file and `"layers"` is refused: one source of
//! weights, never two that may disagree.

use std::path::Path;

use core_nn::Activation;
use serde::Deserialize;

/// The only format this version reads.
pub const FORMAT: &str = "oxipilot-mlp-1";

/// Most vectors a golden file may hold (each becomes a const row).
const MAX_GOLDEN: usize = 256;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawModel {
    format: String,
    name: String,
    origin: String,
    licence: String,
    inputs: Vec<Input>,
    outputs: Vec<Output>,
    /// Absent when the layers come from `model.onnx`.
    layers: Option<Vec<RawLayer>>,
}

/// One input as the model was trained on it.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Input {
    /// Name, for the generated comment.
    pub name: String,
    /// Unit, for the generated comment.
    pub unit: String,
    /// Mean of the training data.
    pub mean: f32,
    /// Multiplier after the mean (`1 / std`).
    pub scale: f32,
    /// Lowest value in training.
    pub min: f32,
    /// Highest value in training.
    pub max: f32,
}

/// One output and its scale.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Output {
    /// Name, for the generated comment.
    pub name: String,
    /// Unit, for the generated comment.
    pub unit: String,
    /// Multiplier of the network's raw output.
    pub scale: f32,
    /// Added after the scale.
    pub offset: f32,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawLayer {
    activation: String,
    weights: Vec<Vec<f32>>,
    bias: Vec<f32>,
}

/// A layer as a source gives it, before the shapes are checked.
pub struct Rows {
    /// Between this layer and the next.
    pub activation: Activation,
    /// One row per output, each with one weight per input.
    pub weights: Vec<Vec<f32>>,
    /// One per output.
    pub bias: Vec<f32>,
}

/// A layer, checked.
pub struct Layer {
    /// Input count.
    pub inputs: u16,
    /// Output count.
    pub outputs: u16,
    /// Row-major by output.
    pub weights: Vec<f32>,
    /// One per output.
    pub bias: Vec<f32>,
    /// Between this layer and the next.
    pub activation: Activation,
}

/// A model, checked: everything in it `core-nn` can run.
pub struct Model {
    /// Folder name.
    pub name: String,
    /// Training data origin.
    pub origin: String,
    /// Licence of the weights.
    pub licence: String,
    /// Inputs in order.
    pub inputs: Vec<Input>,
    /// Outputs in order.
    pub outputs: Vec<Output>,
    /// Layers in order.
    pub layers: Vec<Layer>,
}

impl Model {
    /// Multiply-adds of one inference.
    pub fn macs(&self) -> u32 {
        self.layers
            .iter()
            .map(|l| core_nn::dense::macs(l.inputs, l.outputs))
            .sum()
    }

    /// Weights and biases.
    pub fn parameters(&self) -> usize {
        self.layers
            .iter()
            .map(|l| l.weights.len() + l.bias.len())
            .sum()
    }

    /// The widest layer, inputs included: the activation buffer size.
    pub fn width(&self) -> usize {
        self.layers
            .iter()
            .flat_map(|l| [usize::from(l.inputs), usize::from(l.outputs)])
            .max()
            .unwrap_or(0)
    }
}

/// The golden vectors.
pub struct Golden {
    /// Raw inputs.
    pub inputs: Vec<Vec<f32>>,
    /// The trainer's outputs for them.
    pub outputs: Vec<Vec<f32>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RawGolden {
    inputs: Vec<Vec<f32>>,
    outputs: Vec<Vec<f32>>,
}

fn load<T: for<'de> Deserialize<'de>>(path: &Path) -> Result<T, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

fn finite(what: &str, v: &[f32]) -> Result<(), String> {
    match v.iter().position(|x| !x.is_finite()) {
        Some(i) => Err(format!("{what}[{i}] is not a finite number")),
        None => Ok(()),
    }
}

fn size(what: &str, n: usize) -> Result<u16, String> {
    match u16::try_from(n) {
        Ok(v) if v > 0 => Ok(v),
        _ => Err(format!("{what}: {n} entries (1..=65535 allowed)")),
    }
}

/// Reads and checks `model.json`, with the layers from `onnx` when it
/// is given (the folder's `model.onnx`).
pub fn model(path: &Path, onnx: Option<&Path>) -> Result<Model, String> {
    let raw: RawModel = load(path)?;
    let at = |e: String| format!("{}: {e}", path.display());
    if raw.format != FORMAT {
        return Err(at(format!(
            "format {:?}, this nngen reads {FORMAT:?}",
            raw.format
        )));
    }
    if raw.origin.trim().is_empty() || raw.licence.trim().is_empty() {
        return Err(at(
            "\"origin\" and \"licence\" are required (ADR-0054 section 8)".into(),
        ));
    }
    for (i, x) in raw.inputs.iter().enumerate() {
        finite(&format!("inputs[{i}]"), &[x.mean, x.scale, x.min, x.max]).map_err(at)?;
        if x.min > x.max {
            return Err(at(format!("inputs[{i}] ({}): min above max", x.name)));
        }
    }
    for (i, y) in raw.outputs.iter().enumerate() {
        finite(&format!("outputs[{i}]"), &[y.scale, y.offset]).map_err(at)?;
    }
    let width = size("inputs", raw.inputs.len()).map_err(at)?;
    let layers = match (raw.layers, onnx) {
        (Some(_), Some(o)) => {
            return Err(at(format!(
                "has \"layers\" and {} exists: the weights come from one of them; remove \"layers\" to read the ONNX file",
                o.display()
            )));
        }
        (None, None) => return Err(at("no \"layers\" and no model.onnx beside it".into())),
        (Some(l), None) => {
            let rows = json_rows(l).map_err(at)?;
            chain(rows, width, raw.outputs.len()).map_err(at)?
        }
        (None, Some(o)) => {
            let at_onnx = |e: String| format!("{}: {e}", o.display());
            let bytes = std::fs::read(o).map_err(|e| at_onnx(e.to_string()))?;
            let rows = crate::onnx::layers(&bytes).map_err(at_onnx)?;
            chain(rows, width, raw.outputs.len()).map_err(at_onnx)?
        }
    };
    Ok(Model {
        name: raw.name,
        origin: raw.origin,
        licence: raw.licence,
        inputs: raw.inputs,
        outputs: raw.outputs,
        layers,
    })
}

/// The JSON layers with their activations named.
fn json_rows(raw: Vec<RawLayer>) -> Result<Vec<Rows>, String> {
    raw.into_iter()
        .enumerate()
        .map(|(k, l)| {
            let activation = Activation::from_name(&l.activation)
                .ok_or_else(|| format!("layers[{k}]: activation {:?} unknown", l.activation))?;
            Ok(Rows {
                activation,
                weights: l.weights,
                bias: l.bias,
            })
        })
        .collect()
}

/// Checks that the layers chain from `width` inputs to `n_out` outputs
/// with finite values, and flattens their rows.
fn chain(rows: Vec<Rows>, mut width: u16, n_out: usize) -> Result<Vec<Layer>, String> {
    let mut layers = Vec::new();
    for (k, l) in rows.into_iter().enumerate() {
        let outputs = size(&format!("layers[{k}].weights"), l.weights.len())?;
        if l.bias.len() != usize::from(outputs) {
            return Err(format!(
                "layers[{k}]: {} weight rows, {} biases",
                outputs,
                l.bias.len()
            ));
        }
        let mut weights = Vec::with_capacity(usize::from(outputs) * usize::from(width));
        for (j, row) in l.weights.iter().enumerate() {
            if row.len() != usize::from(width) {
                return Err(format!(
                    "layers[{k}].weights[{j}]: {} entries, the layer before gives {width}",
                    row.len()
                ));
            }
            weights.extend_from_slice(row);
        }
        finite(&format!("layers[{k}].weights"), &weights)?;
        finite(&format!("layers[{k}].bias"), &l.bias)?;
        layers.push(Layer {
            inputs: width,
            outputs,
            weights,
            bias: l.bias,
            activation: l.activation,
        });
        width = outputs;
    }
    if layers.is_empty() {
        return Err("no layers".into());
    }
    if usize::from(width) != n_out {
        return Err(format!(
            "the last layer gives {width} values, \"outputs\" lists {n_out}"
        ));
    }
    Ok(layers)
}

/// Reads and checks `golden.json` against the model's sizes.
pub fn golden(path: &Path, m: &Model) -> Result<Golden, String> {
    let raw: RawGolden = load(path)?;
    let at = |e: String| format!("{}: {e}", path.display());
    if raw.inputs.is_empty()
        || raw.inputs.len() > MAX_GOLDEN
        || raw.inputs.len() != raw.outputs.len()
    {
        return Err(at(format!(
            "{} inputs and {} outputs (1..={MAX_GOLDEN} pairs needed)",
            raw.inputs.len(),
            raw.outputs.len()
        )));
    }
    for (k, (x, y)) in raw.inputs.iter().zip(&raw.outputs).enumerate() {
        if x.len() != m.inputs.len() || y.len() != m.outputs.len() {
            return Err(at(format!("pair {k}: sizes {} and {}", x.len(), y.len())));
        }
        finite(&format!("inputs[{k}]"), x).map_err(at)?;
        finite(&format!("outputs[{k}]"), y).map_err(at)?;
    }
    Ok(Golden {
        inputs: raw.inputs,
        outputs: raw.outputs,
    })
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// A one-layer model file, 2 -> 1, with `edit` applied to its text.
    pub fn file(tag: &str, edit: impl Fn(String) -> String) -> std::path::PathBuf {
        let text = r#"{"format": "oxipilot-mlp-1", "name": "t", "origin": "test", "licence": "BSD-3-Clause",
            "inputs": [{"name": "a", "unit": "1", "mean": 0, "scale": 1, "min": -1, "max": 1},
                       {"name": "b", "unit": "1", "mean": 0, "scale": 1, "min": -1, "max": 1}],
            "outputs": [{"name": "y", "unit": "1", "scale": 1, "offset": 0}],
            "layers": [{"activation": "identity", "weights": [[1, 2]], "bias": [0.5]}]}"#;
        let dir = std::env::temp_dir().join(format!("nngen-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(format!("{tag}.json"));
        std::fs::write(&p, edit(text.to_string())).unwrap();
        p
    }

    /// `model.json` alone, no ONNX file.
    pub fn model_json(p: &Path) -> Result<Model, String> {
        model(p, None)
    }

    #[test]
    fn a_good_model_is_read() {
        let m = model_json(&file("good", |s| s)).unwrap();
        assert_eq!((m.macs(), m.parameters(), m.width()), (2, 3, 2));
    }

    #[test]
    fn a_row_of_the_wrong_length_is_refused() {
        let e = model_json(&file("row", |s| s.replace("[[1, 2]]", "[[1, 2, 3]]")))
            .err()
            .unwrap();
        assert!(e.contains("3 entries"), "{e}");
    }

    #[test]
    fn an_activation_core_nn_cannot_run_is_refused() {
        let e = model_json(&file("act", |s| s.replace("identity", "sigmoid")))
            .err()
            .unwrap();
        assert!(e.contains("sigmoid"), "{e}");
    }

    #[test]
    fn a_model_without_origin_is_refused() {
        let e = model_json(&file("origin", |s| s.replace("\"test\"", "\"\"")))
            .err()
            .unwrap();
        assert!(e.contains("origin"), "{e}");
    }

    #[test]
    fn last_layer_and_outputs_must_agree() {
        let e = model_json(&file("outs", |s| {
            s.replace("[[1, 2]]", "[[1, 2], [3, 4]]")
                .replace("[0.5]", "[0.5, 0.5]")
        }))
        .err()
        .unwrap();
        assert!(e.contains("last layer"), "{e}");
    }
}
