// SPDX-License-Identifier: BSD-3-Clause
//! From an ONNX graph to the layers `core-nn` runs: a single chain from
//! the one input to the one output, of dense layers (`Gemm`, or `MatMul`
//! then `Add`), each followed by at most one activation (`Relu`, or
//! `Clip` to -1..1 for hard-tanh), with `Identity` and `Flatten` of a
//! `[1, n]` tensor passed through. `Constant` nodes only carry tensors.
//! Anything else is refused by its op type and node name.

use std::collections::HashMap;

use core_nn::Activation;

use super::proto::{Attr, Dim, Graph, Node, Tensor};
use crate::read::Rows;

/// `TensorProto.DataType.FLOAT`, as a value's element type.
const FLOAT: u64 = 1;

/// The ops the reference runner executes.
const SUBSET: &str = "Gemm, MatMul+Add, Relu, Clip(-1, 1), Identity, Flatten";

/// The walk's state.
struct Walk<'a> {
    consts: &'a HashMap<String, Tensor>,
    /// The tensor the chain has reached.
    cur: String,
    /// Its width.
    width: usize,
    layers: Vec<Rows>,
    /// The last layer has its activation.
    act_set: bool,
    /// A `MatMul` waiting for its `Add`: rows per output, and its label.
    pending: Option<(Vec<Vec<f32>>, String)>,
}

/// The layers of `g`.
pub fn layers(g: Graph) -> Result<Vec<Rows>, String> {
    let mut consts: HashMap<String, Tensor> = HashMap::new();
    for t in g.initializers {
        consts.insert(t.name.clone(), t);
    }
    for n in g.nodes.iter().filter(|n| n.op == "Constant") {
        let out = single_output(n)?;
        consts.insert(out.to_string(), constant(n)?);
    }
    let inputs: Vec<_> = g
        .inputs
        .iter()
        .filter(|i| !consts.contains_key(&i.name))
        .collect();
    let [input] = inputs.as_slice() else {
        return Err(format!(
            "{} graph inputs besides the initializers, nngen reads exactly one",
            inputs.len()
        ));
    };
    let [output] = g.outputs.as_slice() else {
        return Err(format!(
            "{} graph outputs, nngen reads exactly one",
            g.outputs.len()
        ));
    };
    if input.elem_type != FLOAT {
        return Err(format!(
            "input {:?}: element type {}, only float (1) is read",
            input.name, input.elem_type
        ));
    }
    let width = row_width(input.shape.as_deref()).ok_or_else(|| {
        format!(
            "input {:?}: shape {:?}, [n] or [1, n] is read",
            input.name, input.shape
        )
    })?;

    let mut w = Walk {
        consts: &consts,
        cur: input.name.clone(),
        width,
        layers: Vec::new(),
        act_set: false,
        pending: None,
    };
    for n in g.nodes.iter().filter(|n| n.op != "Constant") {
        w.node(n)?;
    }
    if let Some((_, label)) = &w.pending {
        return Err(format!("{label}: not followed by an Add of a bias"));
    }
    if w.layers.is_empty() {
        return Err("no Gemm or MatMul: no dense layer".into());
    }
    if output.name != w.cur {
        return Err(format!(
            "output {:?} is not the end of the chain ({:?})",
            output.name, w.cur
        ));
    }
    if output.elem_type != 0 && output.elem_type != FLOAT {
        return Err(format!(
            "output {:?}: element type {}, only float (1) is read",
            output.name, output.elem_type
        ));
    }
    if let Some(s) = &output.shape
        && row_width(Some(s)) != Some(w.width)
    {
        return Err(format!(
            "output {:?}: declared shape {s:?}, the chain gives [1, {}]",
            output.name, w.width
        ));
    }
    Ok(w.layers)
}

/// The `n` of a `[n]` or `[1 or batch, n]` shape.
fn row_width(shape: Option<&[Dim]>) -> Option<usize> {
    let last = match shape? {
        [n] | [Dim::Value(1) | Dim::Symbolic, n] => *n,
        _ => return None,
    };
    match last {
        Dim::Value(n) if n > 0 => usize::try_from(n).ok(),
        _ => None,
    }
}

fn single_output(n: &Node) -> Result<&str, String> {
    match n.outputs.as_slice() {
        [o] if !o.is_empty() => Ok(o),
        _ => Err(format!(
            "{}: {} outputs, one is read",
            n.label(),
            n.outputs.len()
        )),
    }
}

/// The tensor of a `Constant` node.
fn constant(n: &Node) -> Result<Tensor, String> {
    match n.attrs.as_slice() {
        [a] if a.name == "value" => match &a.t {
            Some(t) => Ok(Tensor {
                name: String::new(),
                dims: t.dims.clone(),
                data: t.data.clone(),
            }),
            None => Err(format!("{}: \"value\" is not a tensor", n.label())),
        },
        [a] if a.name == "value_float" => match a.f {
            Some(f) => Ok(Tensor {
                name: String::new(),
                dims: Vec::new(),
                data: vec![f],
            }),
            None => Err(format!("{}: \"value_float\" is not a float", n.label())),
        },
        _ => Err(format!(
            "{}: only a float \"value\" or \"value_float\" is read",
            n.label()
        )),
    }
}

/// Refuses an attribute the subset does not read.
fn known_attrs(n: &Node, names: &[&str]) -> Result<(), String> {
    match n.attrs.iter().find(|a| !names.contains(&a.name.as_str())) {
        Some(a) => Err(format!("{}: attribute {:?} not read", n.label(), a.name)),
        None => Ok(()),
    }
}

fn attr<'n>(n: &'n Node, name: &str) -> Option<&'n Attr> {
    n.attrs.iter().find(|a| a.name == name)
}

fn int_attr(n: &Node, name: &str, default: i64) -> Result<i64, String> {
    match attr(n, name) {
        None => Ok(default),
        Some(a) => {
            a.i.ok_or_else(|| format!("{}: attribute {name:?} is not an integer", n.label()))
        }
    }
}

fn float_attr(n: &Node, name: &str) -> Result<Option<f32>, String> {
    match attr(n, name) {
        None => Ok(None),
        Some(a) => {
            a.f.map(Some)
                .ok_or_else(|| format!("{}: attribute {name:?} is not a float", n.label()))
        }
    }
}

impl Walk<'_> {
    fn node(&mut self, n: &Node) -> Result<(), String> {
        if !(n.domain.is_empty() || n.domain == "ai.onnx") {
            return Err(format!(
                "{}: operator domain {:?}; only the standard ONNX domain is read",
                n.label(),
                n.domain
            ));
        }
        let out = single_output(n)?.to_string();
        if let Some((_, label)) = &self.pending
            && n.op != "Add"
        {
            return Err(format!(
                "{label}: followed by {}, not an Add of a bias",
                n.label()
            ));
        }
        let takes_cur = n.inputs.first() == Some(&self.cur)
            || (n.op == "Add" && n.inputs.get(1) == Some(&self.cur));
        if !takes_cur {
            return Err(format!(
                "{}: does not take {:?}, the output of the node before; nngen reads a single chain",
                n.label(),
                self.cur
            ));
        }
        match n.op.as_str() {
            "Gemm" => self.gemm(n)?,
            "MatMul" => self.matmul(n)?,
            "Add" => self.add(n)?,
            "Relu" => {
                known_attrs(n, &[])?;
                self.activation(n, Activation::Relu)?;
            }
            "Clip" => self.clip(n)?,
            "Identity" => known_attrs(n, &[])?,
            "Flatten" => {
                known_attrs(n, &["axis"])?;
                if int_attr(n, "axis", 1)? != 1 {
                    return Err(format!(
                        "{}: only axis 1 (a [1, n] input) is read",
                        n.label()
                    ));
                }
            }
            _ => {
                return Err(format!(
                    "{}: op type not in the subset the runner executes ({SUBSET})",
                    n.label()
                ));
            }
        }
        self.cur = out;
        Ok(())
    }

    fn konst(&self, n: &Node, k: usize, what: &str) -> Result<&Tensor, String> {
        let name = n
            .inputs
            .get(k)
            .filter(|s| !s.is_empty())
            .ok_or_else(|| format!("{}: no {what} input", n.label()))?;
        self.consts.get(name).ok_or_else(|| {
            format!(
                "{}: {what} {name:?} is not an initializer or a Constant",
                n.label()
            )
        })
    }

    /// A weight matrix as rows per output, from `[k, n]` (or `[n, k]`
    /// when `transposed`).
    fn rows(&self, n: &Node, t: &Tensor, transposed: bool) -> Result<Vec<Vec<f32>>, String> {
        let [a, b] = t.dims.as_slice() else {
            return Err(format!(
                "{}: weights {:?} of dimensions {:?}, a matrix is read",
                n.label(),
                t.name,
                t.dims
            ));
        };
        let (a, b) = (
            usize::try_from(*a).unwrap_or(0),
            usize::try_from(*b).unwrap_or(0),
        );
        let (k, outs) = if transposed { (b, a) } else { (a, b) };
        if k != self.width {
            return Err(format!(
                "{}: weights {:?} take {k} values, the chain gives {}: shapes do not chain",
                n.label(),
                t.name,
                self.width
            ));
        }
        Ok((0..outs)
            .map(|o| {
                (0..k)
                    .map(|i| {
                        if transposed {
                            t.data[o * k + i]
                        } else {
                            t.data[i * outs + o]
                        }
                    })
                    .collect()
            })
            .collect())
    }

    fn bias(&self, n: &Node, t: &Tensor, outs: usize) -> Result<Vec<f32>, String> {
        let shape_ok = matches!(t.dims.as_slice(), [m] | [1, m] if usize::try_from(*m) == Ok(outs));
        if !shape_ok {
            return Err(format!(
                "{}: bias {:?} of dimensions {:?}, [{outs}] or [1, {outs}] expected",
                n.label(),
                t.name,
                t.dims
            ));
        }
        Ok(t.data.clone())
    }

    fn push(&mut self, rows: Vec<Vec<f32>>, bias: Vec<f32>) {
        self.width = rows.len();
        self.layers.push(Rows {
            activation: Activation::Identity,
            weights: rows,
            bias,
        });
        self.act_set = false;
    }

    fn gemm(&mut self, n: &Node) -> Result<(), String> {
        known_attrs(n, &["alpha", "beta", "transA", "transB"])?;
        for name in ["alpha", "beta"] {
            if let Some(v) = float_attr(n, name)?
                && v.to_bits() != 1.0_f32.to_bits()
            {
                return Err(format!("{}: {name} {v}, only 1 is read", n.label()));
            }
        }
        if int_attr(n, "transA", 0)? != 0 {
            return Err(format!("{}: transA 1 is not read", n.label()));
        }
        let trans_b = match int_attr(n, "transB", 0)? {
            0 => false,
            1 => true,
            v => return Err(format!("{}: transB {v}", n.label())),
        };
        let rows = self.rows(n, self.konst(n, 1, "weights (B)")?, trans_b)?;
        let bias = if n.inputs.get(2).is_some_and(|s| !s.is_empty()) {
            self.bias(n, self.konst(n, 2, "bias (C)")?, rows.len())?
        } else {
            vec![0.0; rows.len()]
        };
        if n.inputs.len() > 3 {
            return Err(format!("{}: {} inputs", n.label(), n.inputs.len()));
        }
        self.push(rows, bias);
        Ok(())
    }

    fn matmul(&mut self, n: &Node) -> Result<(), String> {
        known_attrs(n, &[])?;
        if n.inputs.len() != 2 {
            return Err(format!("{}: {} inputs", n.label(), n.inputs.len()));
        }
        let rows = self.rows(n, self.konst(n, 1, "weights")?, false)?;
        self.pending = Some((rows, n.label()));
        Ok(())
    }

    fn add(&mut self, n: &Node) -> Result<(), String> {
        known_attrs(n, &[])?;
        let Some((rows, _)) = self.pending.take() else {
            return Err(format!(
                "{}: an Add is read only as the bias after a MatMul",
                n.label()
            ));
        };
        if n.inputs.len() != 2 {
            return Err(format!("{}: {} inputs", n.label(), n.inputs.len()));
        }
        let other = usize::from(n.inputs[0] == self.cur);
        let bias = self.bias(n, self.konst(n, other, "bias")?, rows.len())?;
        self.push(rows, bias);
        Ok(())
    }

    fn activation(&mut self, n: &Node, a: Activation) -> Result<(), String> {
        if self.pending.is_some() || self.layers.is_empty() || self.act_set {
            return Err(format!(
                "{}: an activation is read only right after a dense layer, one per layer",
                n.label()
            ));
        }
        if let Some(l) = self.layers.last_mut() {
            l.activation = a;
        }
        self.act_set = true;
        Ok(())
    }

    /// `Clip` to -1..1, from attributes (opset 6) or inputs (opset 11).
    fn clip(&mut self, n: &Node) -> Result<(), String> {
        known_attrs(n, &["min", "max"])?;
        let bound = |k: usize, name: &str| -> Result<Option<f32>, String> {
            if let Some(v) = float_attr(n, name)? {
                return Ok(Some(v));
            }
            if n.inputs.get(k).is_some_and(|s| !s.is_empty()) {
                let t = self.konst(n, k, name)?;
                return match t.data.as_slice() {
                    [v] => Ok(Some(*v)),
                    _ => Err(format!("{}: {name} is not a single value", n.label())),
                };
            }
            Ok(None)
        };
        let (lo, hi) = (bound(1, "min")?, bound(2, "max")?);
        if lo != Some(-1.0) || hi != Some(1.0) {
            return Err(format!(
                "{}: min {lo:?} and max {hi:?}; only Clip to -1..1 (hard-tanh) is read",
                n.label()
            ));
        }
        self.activation(n, Activation::HardTanh)
    }
}
