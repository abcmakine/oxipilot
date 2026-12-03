// SPDX-License-Identifier: BSD-3-Clause
//! A tiny protobuf and ONNX encoder for the tests: the test files are
//! built here, not taken from outside.

/// A message being written.
#[derive(Default)]
pub struct Msg(pub Vec<u8>);

fn put_varint(buf: &mut Vec<u8>, mut v: u64) {
    loop {
        let b = (v & 0x7F) as u8;
        v >>= 7;
        if v == 0 {
            buf.push(b);
            return;
        }
        buf.push(b | 0x80);
    }
}

impl Msg {
    fn key(&mut self, field: u32, wire: u64) {
        put_varint(&mut self.0, (u64::from(field) << 3) | wire);
    }

    /// A varint field.
    pub fn varint(mut self, field: u32, v: u64) -> Self {
        self.key(field, 0);
        put_varint(&mut self.0, v);
        self
    }

    /// A length-delimited field.
    pub fn bytes(mut self, field: u32, b: &[u8]) -> Self {
        self.key(field, 2);
        put_varint(&mut self.0, b.len() as u64);
        self.0.extend_from_slice(b);
        self
    }

    /// A string field.
    pub fn str(self, field: u32, s: &str) -> Self {
        self.bytes(field, s.as_bytes())
    }

    /// A message field.
    pub fn msg(self, field: u32, m: Msg) -> Self {
        self.bytes(field, &m.0)
    }

    /// A `float` field.
    pub fn f32(mut self, field: u32, v: f32) -> Self {
        self.key(field, 5);
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
}

/// How a tensor's values are stored.
#[derive(Clone, Copy)]
pub enum Data {
    /// `raw_data`, little-endian bytes.
    Raw,
    /// `float_data`, packed.
    Packed,
    /// `float_data`, one field per value.
    Unpacked,
}

/// A float `TensorProto`.
pub fn tensor(name: &str, dims: &[i64], data: &[f32], how: Data) -> Msg {
    let mut m = Msg::default();
    for d in dims {
        m = m.varint(1, *d as u64);
    }
    m = m.varint(2, 1).str(8, name);
    let bytes: Vec<u8> = data.iter().flat_map(|v| v.to_le_bytes()).collect();
    match how {
        Data::Raw => m.bytes(9, &bytes),
        Data::Packed => m.bytes(4, &bytes),
        Data::Unpacked => data.iter().fold(m, |m, v| m.f32(4, *v)),
    }
}

/// An integer attribute.
pub fn attr_i(name: &str, v: i64) -> Msg {
    Msg::default()
        .str(1, name)
        .varint(20, 2)
        .varint(3, v as u64)
}

/// A float attribute.
pub fn attr_f(name: &str, v: f32) -> Msg {
    Msg::default().str(1, name).varint(20, 1).f32(2, v)
}

/// A tensor attribute.
pub fn attr_t(name: &str, t: Msg) -> Msg {
    Msg::default().str(1, name).varint(20, 4).msg(5, t)
}

/// A `NodeProto`.
pub fn node(op: &str, name: &str, inputs: &[&str], outputs: &[&str], attrs: Vec<Msg>) -> Msg {
    let mut m = Msg::default();
    for i in inputs {
        m = m.str(1, i);
    }
    for o in outputs {
        m = m.str(2, o);
    }
    m = m.str(3, name).str(4, op);
    for a in attrs {
        m = m.msg(5, a);
    }
    m
}

/// A float `ValueInfoProto`; `None` is a named (batch) dimension.
pub fn value(name: &str, dims: &[Option<i64>]) -> Msg {
    let mut shape = Msg::default();
    for d in dims {
        let dim = match d {
            Some(v) => Msg::default().varint(1, *v as u64),
            None => Msg::default().str(2, "batch"),
        };
        shape = shape.msg(1, dim);
    }
    let tensor_type = Msg::default().varint(1, 1).msg(2, shape);
    Msg::default()
        .str(1, name)
        .msg(2, Msg::default().msg(1, tensor_type))
}

/// A `ModelProto` of one graph.
pub fn model(nodes: Vec<Msg>, inits: Vec<Msg>, inputs: Vec<Msg>, outputs: Vec<Msg>) -> Vec<u8> {
    let mut g = Msg::default();
    for n in nodes {
        g = g.msg(1, n);
    }
    g = g.str(2, "test");
    for t in inits {
        g = g.msg(5, t);
    }
    for i in inputs {
        g = g.msg(11, i);
    }
    for o in outputs {
        g = g.msg(12, o);
    }
    Msg::default()
        .varint(1, 8)
        .str(2, "nngen-test")
        .msg(7, g)
        .msg(8, Msg::default().varint(2, 13))
        .0
}
