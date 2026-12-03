// SPDX-License-Identifier: BSD-3-Clause
//! The ONNX messages nngen reads (`onnx.proto`, field numbers of the
//! public ONNX specification): `ModelProto` -> `GraphProto` -> nodes,
//! initializers, inputs and outputs. Fields nngen does not use are
//! skipped; a field it uses with the wrong wire type is an error.

use super::wire::{self, Fields};

/// `TensorProto.DataType.FLOAT`.
const FLOAT: u64 = 1;
/// `TensorProto.DataLocation.EXTERNAL`.
const EXTERNAL: u64 = 1;

/// A float tensor, its data decoded.
pub struct Tensor {
    /// Name (empty for an attribute's tensor).
    pub name: String,
    /// Dimensions.
    pub dims: Vec<i64>,
    /// Values, row-major.
    pub data: Vec<f32>,
}

/// One attribute of a node, the kinds the subset uses.
pub struct Attr {
    /// Name.
    pub name: String,
    /// `f`, a float.
    pub f: Option<f32>,
    /// `i`, an integer.
    pub i: Option<i64>,
    /// `t`, a tensor.
    pub t: Option<Tensor>,
}

/// One node.
pub struct Node {
    /// Name (may be empty).
    pub name: String,
    /// Operator.
    pub op: String,
    /// Operator domain (`""` or `"ai.onnx"` is the standard one).
    pub domain: String,
    /// Input tensor names; `""` is an omitted optional input.
    pub inputs: Vec<String>,
    /// Output tensor names.
    pub outputs: Vec<String>,
    /// Attributes.
    pub attrs: Vec<Attr>,
}

impl Node {
    /// `Relu "name"` for messages.
    pub fn label(&self) -> String {
        if self.name.is_empty() {
            format!(
                "{} (unnamed, output {:?})",
                self.op,
                self.outputs.first().map_or("", |s| s)
            )
        } else {
            format!("{} {:?}", self.op, self.name)
        }
    }
}

/// One dimension of a declared shape.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Dim {
    /// A fixed size.
    Value(i64),
    /// A named or unknown size (a batch dimension, usually).
    Symbolic,
}

/// A graph input or output.
pub struct ValueInfo {
    /// Tensor name.
    pub name: String,
    /// Element type, 0 when not given.
    pub elem_type: u64,
    /// Declared shape, `None` when not given.
    pub shape: Option<Vec<Dim>>,
}

/// The graph.
pub struct Graph {
    /// Nodes in order (ONNX requires topological order).
    pub nodes: Vec<Node>,
    /// Constant tensors.
    pub initializers: Vec<Tensor>,
    /// Inputs (older exporters list the initializers here too).
    pub inputs: Vec<ValueInfo>,
    /// Outputs.
    pub outputs: Vec<ValueInfo>,
}

/// Reads a `ModelProto` down to its graph.
pub fn model(bytes: &[u8]) -> Result<Graph, String> {
    let mut f = Fields::new(bytes);
    let mut graph = None;
    while let Some((n, v)) = f.next_field().map_err(|e| format!("ModelProto: {e}"))? {
        if n == 7 {
            if graph.is_some() {
                return Err("ModelProto: more than one graph".into());
            }
            graph = Some(self::graph(wire::bytes("ModelProto.graph", v)?)?);
        }
    }
    graph.ok_or_else(|| "ModelProto: no graph (is this an ONNX file?)".into())
}

fn graph(bytes: &[u8]) -> Result<Graph, String> {
    let mut f = Fields::new(bytes);
    let mut g = Graph {
        nodes: Vec::new(),
        initializers: Vec::new(),
        inputs: Vec::new(),
        outputs: Vec::new(),
    };
    while let Some((n, v)) = f.next_field().map_err(|e| format!("GraphProto: {e}"))? {
        match n {
            1 => g.nodes.push(node(wire::bytes("GraphProto.node", v)?)?),
            5 => g
                .initializers
                .push(tensor(wire::bytes("GraphProto.initializer", v)?)?),
            11 => g
                .inputs
                .push(value_info(wire::bytes("GraphProto.input", v)?)?),
            12 => g
                .outputs
                .push(value_info(wire::bytes("GraphProto.output", v)?)?),
            15 => return Err("sparse initializers are not read".into()),
            _ => {}
        }
    }
    Ok(g)
}

fn node(bytes: &[u8]) -> Result<Node, String> {
    let mut f = Fields::new(bytes);
    let mut nd = Node {
        name: String::new(),
        op: String::new(),
        domain: String::new(),
        inputs: Vec::new(),
        outputs: Vec::new(),
        attrs: Vec::new(),
    };
    while let Some((n, v)) = f.next_field().map_err(|e| format!("NodeProto: {e}"))? {
        match n {
            1 => nd.inputs.push(wire::string("NodeProto.input", v)?),
            2 => nd.outputs.push(wire::string("NodeProto.output", v)?),
            3 => nd.name = wire::string("NodeProto.name", v)?,
            4 => nd.op = wire::string("NodeProto.op_type", v)?,
            5 => nd.attrs.push(attr(wire::bytes("NodeProto.attribute", v)?)?),
            7 => nd.domain = wire::string("NodeProto.domain", v)?,
            _ => {}
        }
    }
    Ok(nd)
}

fn attr(bytes: &[u8]) -> Result<Attr, String> {
    let mut f = Fields::new(bytes);
    let mut a = Attr {
        name: String::new(),
        f: None,
        i: None,
        t: None,
    };
    let mut fields = Fields::new(bytes);
    // The name first, so an error in a value can name its attribute.
    while let Some((n, v)) = fields
        .next_field()
        .map_err(|e| format!("AttributeProto: {e}"))?
    {
        if n == 1 {
            a.name = wire::string("AttributeProto.name", v)?;
        }
    }
    let what = |field: &str| format!("attribute {:?}.{field}", a.name);
    while let Some((n, v)) = f.next_field().map_err(|e| format!("AttributeProto: {e}"))? {
        match n {
            2 => a.f = Some(wire::float(&what("f"), v)?),
            3 => a.i = Some(wire::int64(&what("i"), v)?),
            5 => {
                let t = tensor(wire::bytes(&what("t"), v)?)
                    .map_err(|e| format!("attribute {:?}: {e}", a.name))?;
                a.t = Some(t);
            }
            _ => {}
        }
    }
    Ok(a)
}

fn tensor(bytes: &[u8]) -> Result<Tensor, String> {
    let mut f = Fields::new(bytes);
    let mut t = Tensor {
        name: String::new(),
        dims: Vec::new(),
        data: Vec::new(),
    };
    let mut data_type = 0;
    let mut raw: Option<&[u8]> = None;
    let mut location = 0;
    let mut other_data = false;
    while let Some((n, v)) = f.next_field().map_err(|e| format!("TensorProto: {e}"))? {
        match n {
            1 => wire::int64s("TensorProto.dims", v, &mut t.dims)?,
            2 => data_type = wire::varint("TensorProto.data_type", v)?,
            4 => wire::floats("TensorProto.float_data", v, &mut t.data)?,
            5 | 6 | 7 | 10 | 11 => other_data = true,
            8 => t.name = wire::string("TensorProto.name", v)?,
            9 => raw = Some(wire::bytes("TensorProto.raw_data", v)?),
            13 => location = EXTERNAL,
            14 => location = wire::varint("TensorProto.data_location", v)?,
            3 => {
                return Err(format!(
                    "tensor {:?}: segmented tensors are not read",
                    t.name
                ));
            }
            _ => {}
        }
    }
    if data_type != FLOAT {
        return Err(format!(
            "tensor {:?}: data type {data_type}, only float (1) is read",
            t.name
        ));
    }
    if location == EXTERNAL {
        return Err(format!(
            "tensor {:?}: data in an external file; save the model with its weights inside",
            t.name
        ));
    }
    if other_data {
        return Err(format!(
            "tensor {:?}: a float tensor with integer or double data",
            t.name
        ));
    }
    if let Some(r) = raw {
        if !t.data.is_empty() {
            return Err(format!("tensor {:?}: both raw_data and float_data", t.name));
        }
        if r.len() % 4 != 0 {
            return Err(format!(
                "tensor {:?}: raw_data of {} bytes, not a whole number of floats",
                t.name,
                r.len()
            ));
        }
        t.data = r
            .chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
    }
    let count = t.dims.iter().try_fold(
        1_i64,
        |acc, d| {
            if *d < 0 { None } else { acc.checked_mul(*d) }
        },
    );
    if count.and_then(|c| usize::try_from(c).ok()) != Some(t.data.len()) {
        return Err(format!(
            "tensor {:?}: dimensions {:?} and {} values",
            t.name,
            t.dims,
            t.data.len()
        ));
    }
    Ok(t)
}

fn value_info(bytes: &[u8]) -> Result<ValueInfo, String> {
    let mut f = Fields::new(bytes);
    let mut vi = ValueInfo {
        name: String::new(),
        elem_type: 0,
        shape: None,
    };
    while let Some((n, v)) = f.next_field().map_err(|e| format!("ValueInfoProto: {e}"))? {
        match n {
            1 => vi.name = wire::string("ValueInfoProto.name", v)?,
            2 => type_proto(wire::bytes("ValueInfoProto.type", v)?, &mut vi)?,
            _ => {}
        }
    }
    Ok(vi)
}

/// `TypeProto`: only `tensor_type` (field 1) is a type nngen can use.
fn type_proto(bytes: &[u8], vi: &mut ValueInfo) -> Result<(), String> {
    let mut f = Fields::new(bytes);
    let mut tensor = false;
    while let Some((n, v)) = f.next_field().map_err(|e| format!("TypeProto: {e}"))? {
        match n {
            1 => {
                tensor = true;
                let mut t = Fields::new(wire::bytes("TypeProto.tensor_type", v)?);
                while let Some((m, w)) = t
                    .next_field()
                    .map_err(|e| format!("TypeProto.Tensor: {e}"))?
                {
                    match m {
                        1 => vi.elem_type = wire::varint("TypeProto.Tensor.elem_type", w)?,
                        2 => vi.shape = Some(shape(wire::bytes("TypeProto.Tensor.shape", w)?)?),
                        _ => {}
                    }
                }
            }
            6 => {}
            _ => {
                return Err(format!(
                    "{:?}: not a tensor (sequence, map or optional types are not read)",
                    vi.name
                ));
            }
        }
    }
    if !tensor {
        return Err(format!("{:?}: no tensor type", vi.name));
    }
    Ok(())
}

fn shape(bytes: &[u8]) -> Result<Vec<Dim>, String> {
    let mut f = Fields::new(bytes);
    let mut dims = Vec::new();
    while let Some((n, v)) = f
        .next_field()
        .map_err(|e| format!("TensorShapeProto: {e}"))?
    {
        if n == 1 {
            let mut d = Fields::new(wire::bytes("TensorShapeProto.dim", v)?);
            let mut dim = Dim::Symbolic;
            while let Some((m, w)) = d.next_field().map_err(|e| format!("Dimension: {e}"))? {
                if m == 1 {
                    dim = Dim::Value(wire::int64("Dimension.dim_value", w)?);
                }
            }
            dims.push(dim);
        }
    }
    Ok(dims)
}
