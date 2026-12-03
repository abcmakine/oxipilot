// SPDX-License-Identifier: BSD-3-Clause
//! The ONNX reader on files built by [`super::encode`].

use core_nn::Activation;

use super::encode::{self, Data, Msg, attr_f, attr_i, attr_t, node, tensor, value};
use super::layers;
use crate::read::Rows;

/// `[k, n]` weights from rows per output (the `MatMul` and `transB` 0 layout).
fn transpose(rows: &[Vec<f32>]) -> Vec<f32> {
    let k = rows[0].len();
    (0..k)
        .flat_map(|i| rows.iter().map(move |r| r[i]))
        .collect()
}

fn flat(rows: &[Vec<f32>]) -> Vec<f32> {
    rows.iter().flatten().copied().collect()
}

fn w1() -> Vec<Vec<f32>> {
    vec![vec![1.0, 2.0, 3.0], vec![-4.0, 5.0, -6.5]]
}

fn w2() -> Vec<Vec<f32>> {
    vec![vec![0.5, -0.25], vec![2.0, 1.0], vec![-1.0, 0.125]]
}

fn x(n: i64) -> Vec<Msg> {
    vec![value("x", &[None, Some(n)])]
}

fn y(n: i64) -> Vec<Msg> {
    vec![value("y", &[Some(1), Some(n)])]
}

/// Gemm(transB) + Relu + Gemm(transB), 3 -> 2 -> 3.
fn gemm_relu_gemm(how: Data, trans_b: bool) -> Vec<u8> {
    let (a, b) = if trans_b {
        (flat(&w1()), flat(&w2()))
    } else {
        (transpose(&w1()), transpose(&w2()))
    };
    let (d1, d2) = if trans_b {
        ([2, 3], [3, 2])
    } else {
        ([3, 2], [2, 3])
    };
    encode::model(
        vec![
            node(
                "Gemm",
                "fc1",
                &["x", "W1", "b1"],
                &["h"],
                vec![attr_i("transB", i64::from(trans_b)), attr_f("alpha", 1.0)],
            ),
            node("Relu", "act1", &["h"], &["r"], vec![]),
            node(
                "Gemm",
                "fc2",
                &["r", "W2", "b2"],
                &["y"],
                vec![attr_i("transB", i64::from(trans_b))],
            ),
        ],
        vec![
            tensor("W1", &d1, &a, how),
            tensor("b1", &[2], &[0.5, -0.5], how),
            tensor("W2", &d2, &b, how),
            tensor("b2", &[1, 3], &[0.0, 1.0, 2.0], how),
        ],
        x(3),
        y(3),
    )
}

fn check_gemm_relu_gemm(l: &[Rows]) {
    assert_eq!(l.len(), 2);
    assert_eq!(l[0].weights, w1());
    assert_eq!(l[0].bias, vec![0.5, -0.5]);
    assert_eq!(l[0].activation, Activation::Relu);
    assert_eq!(l[1].weights, w2());
    assert_eq!(l[1].bias, vec![0.0, 1.0, 2.0]);
    assert_eq!(l[1].activation, Activation::Identity);
}

fn err(bytes: &[u8]) -> String {
    match layers(bytes) {
        Ok(_) => panic!("accepted"),
        Err(e) => e,
    }
}

#[test]
fn gemm_relu_gemm_is_read_with_trans_b_either_way() {
    check_gemm_relu_gemm(&layers(&gemm_relu_gemm(Data::Raw, true)).unwrap());
    check_gemm_relu_gemm(&layers(&gemm_relu_gemm(Data::Raw, false)).unwrap());
}

#[test]
fn raw_data_and_float_data_give_the_same_layers() {
    for how in [Data::Raw, Data::Packed, Data::Unpacked] {
        check_gemm_relu_gemm(&layers(&gemm_relu_gemm(how, true)).unwrap());
    }
}

/// MatMul + Add (bias first) + Clip(-1, 1) with the bounds as inputs.
fn matmul_add_clip(lo: f32, hi: f32) -> Vec<u8> {
    encode::model(
        vec![
            node("Flatten", "flat", &["x"], &["f"], vec![attr_i("axis", 1)]),
            node("MatMul", "mm", &["f", "W"], &["m"], vec![]),
            node("Add", "bias", &["b", "m"], &["a"], vec![]),
            node(
                "Constant",
                "lo",
                &[],
                &["lo"],
                vec![attr_t("value", tensor("", &[], &[lo], Data::Raw))],
            ),
            node("Clip", "ht", &["a", "lo", "hi"], &["c"], vec![]),
            node("Identity", "id", &["c"], &["y"], vec![]),
        ],
        vec![
            tensor("W", &[3, 2], &transpose(&w1()), Data::Packed),
            tensor("b", &[2], &[0.25, 0.75], Data::Raw),
            tensor("hi", &[], &[hi], Data::Raw),
        ],
        x(3),
        y(2),
    )
}

#[test]
fn matmul_add_clip_is_a_hard_tanh_layer() {
    let l = layers(&matmul_add_clip(-1.0, 1.0)).unwrap();
    assert_eq!(l.len(), 1);
    assert_eq!(l[0].weights, w1());
    assert_eq!(l[0].bias, vec![0.25, 0.75]);
    assert_eq!(l[0].activation, Activation::HardTanh);
}

#[test]
fn clip_bounds_from_attributes_are_read() {
    let bytes = encode::model(
        vec![
            node("Gemm", "fc", &["x", "W"], &["h"], vec![attr_i("transB", 1)]),
            node(
                "Clip",
                "ht",
                &["h"],
                &["y"],
                vec![attr_f("min", -1.0), attr_f("max", 1.0)],
            ),
        ],
        vec![tensor("W", &[2, 3], &flat(&w1()), Data::Raw)],
        vec![value("x", &[Some(3)])],
        vec![value("y", &[Some(2)])],
    );
    let l = layers(&bytes).unwrap();
    assert_eq!(l[0].activation, Activation::HardTanh);
    assert_eq!(
        l[0].bias,
        vec![0.0, 0.0],
        "a Gemm without C has a zero bias"
    );
}

#[test]
fn a_clip_that_is_not_hard_tanh_is_refused() {
    let e = err(&matmul_add_clip(0.0, 6.0));
    assert!(e.contains("Clip \"ht\"") && e.contains("hard-tanh"), "{e}");
}

#[test]
fn an_op_outside_the_subset_is_refused_by_type_and_name() {
    let bytes = encode::model(
        vec![
            node("Gemm", "fc", &["x", "W"], &["h"], vec![attr_i("transB", 1)]),
            node("Sigmoid", "squash", &["h"], &["y"], vec![]),
        ],
        vec![tensor("W", &[2, 3], &flat(&w1()), Data::Raw)],
        x(3),
        y(2),
    );
    let e = err(&bytes);
    assert!(e.contains("Sigmoid \"squash\""), "{e}");
}

/// The first file's graph with one node or tensor changed.
fn edited(nodes: Vec<Msg>, inits: Vec<Msg>, inputs: Vec<Msg>, outputs: Vec<Msg>) -> String {
    err(&encode::model(nodes, inits, inputs, outputs))
}

fn fc(attrs: Vec<Msg>) -> Msg {
    node("Gemm", "fc", &["x", "W", "b"], &["y"], attrs)
}

fn good_w() -> Msg {
    tensor("W", &[2, 3], &flat(&w1()), Data::Raw)
}

fn good_b() -> Msg {
    tensor("b", &[2], &[0.0, 0.0], Data::Raw)
}

#[test]
fn a_non_float_tensor_is_refused() {
    let w_int = Msg::default()
        .varint(1, 2)
        .varint(1, 3)
        .varint(2, 7)
        .str(8, "W")
        .bytes(9, &[0; 48]);
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![w_int, good_b()],
        x(3),
        y(2),
    );
    assert!(e.contains("\"W\"") && e.contains("data type 7"), "{e}");
}

#[test]
fn a_missing_initializer_is_refused() {
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_b()],
        x(3),
        y(2),
    );
    assert!(
        e.contains("Gemm \"fc\"") && e.contains("\"W\" is not an initializer"),
        "{e}"
    );
}

#[test]
fn shapes_that_do_not_chain_are_refused() {
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_w(), good_b()],
        x(4),
        y(2),
    );
    assert!(e.contains("do not chain"), "{e}");
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_w(), good_b()],
        x(3),
        y(5),
    );
    assert!(e.contains("declared shape"), "{e}");
    let short_bias = tensor("b", &[3], &[0.0; 3], Data::Raw);
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_w(), short_bias],
        x(3),
        y(2),
    );
    assert!(e.contains("bias"), "{e}");
}

#[test]
fn more_than_one_input_or_output_is_refused() {
    let two_in = vec![
        value("x", &[Some(1), Some(3)]),
        value("z", &[Some(1), Some(3)]),
    ];
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_w(), good_b()],
        two_in,
        y(2),
    );
    assert!(e.contains("2 graph inputs"), "{e}");
    let two_out = vec![value("y", &[Some(2)]), value("x", &[Some(3)])];
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_w(), good_b()],
        x(3),
        two_out,
    );
    assert!(e.contains("2 graph outputs"), "{e}");
}

#[test]
fn initializers_listed_as_inputs_are_not_inputs() {
    let mut inputs = x(3);
    inputs.push(value("W", &[Some(2), Some(3)]));
    inputs.push(value("b", &[Some(2)]));
    let bytes = encode::model(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![good_w(), good_b()],
        inputs,
        y(2),
    );
    assert_eq!(layers(&bytes).unwrap().len(), 1);
}

#[test]
fn gemm_attributes_outside_the_subset_are_refused() {
    for (a, want) in [
        (attr_f("alpha", 2.0), "alpha"),
        (attr_f("beta", 0.5), "beta"),
        (attr_i("transA", 1), "transA"),
        (attr_i("broadcast", 1), "\"broadcast\" not read"),
    ] {
        let e = edited(
            vec![fc(vec![a, attr_i("transB", 1)])],
            vec![good_w(), good_b()],
            x(3),
            y(2),
        );
        assert!(e.contains("Gemm \"fc\"") && e.contains(want), "{e}");
    }
}

#[test]
fn a_matmul_without_its_add_is_refused() {
    let e = edited(
        vec![
            node("MatMul", "mm", &["x", "W"], &["m"], vec![]),
            node("Relu", "r", &["m"], &["y"], vec![]),
        ],
        vec![tensor("W", &[3, 2], &transpose(&w1()), Data::Raw)],
        x(3),
        y(2),
    );
    assert!(
        e.contains("MatMul \"mm\"") && e.contains("not an Add"),
        "{e}"
    );
    let e = edited(
        vec![node("MatMul", "mm", &["x", "W"], &["y"], vec![])],
        vec![tensor("W", &[3, 2], &transpose(&w1()), Data::Raw)],
        x(3),
        y(2),
    );
    assert!(e.contains("MatMul \"mm\""), "{e}");
}

#[test]
fn two_activations_in_a_row_are_refused() {
    let e = edited(
        vec![
            node(
                "Gemm",
                "fc",
                &["x", "W", "b"],
                &["h"],
                vec![attr_i("transB", 1)],
            ),
            node("Relu", "r1", &["h"], &["r"], vec![]),
            node("Relu", "r2", &["r"], &["y"], vec![]),
        ],
        vec![good_w(), good_b()],
        x(3),
        y(2),
    );
    assert!(
        e.contains("Relu \"r2\"") && e.contains("one per layer"),
        "{e}"
    );
}

#[test]
fn a_branch_off_the_chain_is_refused() {
    let e = edited(
        vec![
            node(
                "Gemm",
                "fc",
                &["x", "W", "b"],
                &["h"],
                vec![attr_i("transB", 1)],
            ),
            node("Relu", "side", &["x"], &["y"], vec![]),
        ],
        vec![good_w(), good_b()],
        x(3),
        y(2),
    );
    assert!(
        e.contains("Relu \"side\"") && e.contains("single chain"),
        "{e}"
    );
}

#[test]
fn weights_in_an_external_file_are_refused() {
    let ext = Msg::default()
        .varint(1, 2)
        .varint(1, 3)
        .varint(2, 1)
        .str(8, "W")
        .varint(14, 1);
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![ext, good_b()],
        x(3),
        y(2),
    );
    assert!(e.contains("external"), "{e}");
}

#[test]
fn a_tensor_whose_values_do_not_fill_its_dimensions_is_refused() {
    let short = tensor("W", &[2, 3], &[1.0; 5], Data::Raw);
    let e = edited(
        vec![fc(vec![attr_i("transB", 1)])],
        vec![short, good_b()],
        x(3),
        y(2),
    );
    assert!(e.contains("\"W\"") && e.contains("5 values"), "{e}");
}

#[test]
fn malformed_bytes_are_an_error() {
    // Truncated varint: field 1 (ir_version), a continuation byte, then the end.
    assert!(err(&[0x08, 0x80]).contains("truncated"));
    // The graph (field 7) as a varint, not a message.
    assert!(err(&[0x38, 0x01]).contains("varint on the wire"));
    // A length past the end.
    assert!(err(&[0x3A, 0x05, 0x00]).contains("left"));
    // Wire type 3 (a group).
    assert!(err(&[0x3B]).contains("wire type 3"));
    // Field number 0.
    assert!(err(&[0x00, 0x00]).contains("field number"));
    // Not an ONNX file at all: no graph.
    assert!(err(b"").contains("no graph"));
}

#[test]
fn every_truncation_or_corruption_of_a_file_is_an_error_not_a_panic() {
    let good = gemm_relu_gemm(Data::Raw, true);
    // The file ends with the opset import (4 bytes); a cut before it is
    // a cut through the graph or ahead of it.
    let graph_end = good.len() - 4;
    for k in 0..good.len() {
        let r = layers(&good[..k]);
        assert!(k >= graph_end || r.is_err(), "truncated at {k} accepted");
    }
    for k in 0..good.len() {
        for v in [0x00, 0x7F, 0x80, 0xFF] {
            let mut bad = good.clone();
            bad[k] = v;
            // Accepted or refused, never a panic.
            let _ = layers(&bad);
        }
    }
}

/// The ONNX equivalent of `models/example-mlp` (Gemm with transB, as
/// PyTorch's `Linear` exports) generates the same file, hash included,
/// as its `model.json`.
#[test]
fn the_example_model_from_onnx_generates_the_same_file() {
    let dir = crate::root().join("models/example-mlp");
    let from_json = crate::read::model(&dir.join("model.json"), None).unwrap();
    let golden = crate::read::golden(&dir.join("golden.json"), &from_json).unwrap();

    let mut nodes = Vec::new();
    let mut inits = Vec::new();
    let mut cur = "obs".to_string();
    for (k, l) in from_json.layers.iter().enumerate() {
        let (w, b, h) = (format!("w{k}"), format!("b{k}"), format!("h{k}"));
        nodes.push(node(
            "Gemm",
            &format!("fc{k}"),
            &[&cur, &w, &b],
            &[&h],
            vec![attr_i("transB", 1)],
        ));
        inits.push(tensor(
            &w,
            &[i64::from(l.outputs), i64::from(l.inputs)],
            &l.weights,
            Data::Raw,
        ));
        inits.push(tensor(&b, &[i64::from(l.outputs)], &l.bias, Data::Packed));
        cur = h;
        let a = format!("a{k}");
        match l.activation {
            Activation::Relu => {
                nodes.push(node("Relu", &format!("act{k}"), &[&cur], &[&a], vec![]))
            }
            Activation::HardTanh => nodes.push(node(
                "Clip",
                &format!("act{k}"),
                &[&cur],
                &[&a],
                vec![attr_f("min", -1.0), attr_f("max", 1.0)],
            )),
            Activation::Identity => {
                nodes.push(node("Identity", &format!("act{k}"), &[&cur], &[&a], vec![]))
            }
        }
        cur = a;
    }
    let n_in = from_json.inputs.len() as i64;
    let n_out = from_json.outputs.len() as i64;
    let onnx = encode::model(
        nodes,
        inits,
        vec![value("obs", &[None, Some(n_in)])],
        vec![value(&cur, &[None, Some(n_out)])],
    );

    let text = std::fs::read_to_string(dir.join("model.json")).unwrap();
    let mut json: serde_json::Value = serde_json::from_str(&text).unwrap();
    json.as_object_mut().unwrap().remove("layers");
    let tmp = std::env::temp_dir().join(format!("nngen-onnx-{}", std::process::id()));
    std::fs::create_dir_all(&tmp).unwrap();
    let (j, o) = (tmp.join("model.json"), tmp.join("model.onnx"));
    std::fs::write(&j, serde_json::to_string(&json).unwrap()).unwrap();
    std::fs::write(&o, &onnx).unwrap();

    let from_onnx = crate::read::model(&j, Some(&o)).unwrap();
    assert_eq!(
        crate::emit::model(&from_onnx, &golden),
        crate::emit::model(&from_json, &golden)
    );

    // Layers in both places, or in neither, are refused.
    let e = crate::read::model(&dir.join("model.json"), Some(&o))
        .err()
        .unwrap();
    assert!(e.contains("one of them"), "{e}");
    let e = crate::read::model(&j, None).err().unwrap();
    assert!(e.contains("no model.onnx"), "{e}");
}
