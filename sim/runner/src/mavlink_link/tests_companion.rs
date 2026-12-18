// SPDX-License-Identifier: BSD-3-Clause
//! A companion computer's snapshot and result (ADR-0054).

use super::*;

#[test]
fn a_companion_gets_the_snapshot_and_its_result_reaches_the_monitor() {
    // ADR-0054 NNc: the same messages the board sends and takes.
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    for (name, v) in [
        ("NN_ENABLE", 1),
        ("NN_MON_MODE", 1),
        ("NN_MON_SRC", 1),
        ("NN_MON_HASH", 0x1234),
        ("NN_TX_HZ", 50),
    ] {
        // One a step: the core takes a few changes a step.
        sim.set_param(ParamId::from_name(name), Value::I32(v));
        let _ = sim.step();
    }
    let mut out = Vec::new();
    for _ in 0..1000 {
        let rec = sim.step();
        br.after_step(&rec, &mut sim);
        out.extend(br.take_outbox());
    }
    let f = decode_all(&out);
    let snaps: Vec<OxiNnSnapshot> = f.iter().filter_map(Frame::parse).collect();
    assert!(
        (45..=51).contains(&snaps.len()),
        "{} snapshots in 1 s",
        snaps.len()
    );
    let s = snaps.last().expect("a snapshot");
    assert_eq!(s.schema, 1);
    assert!(s.x.0[4].is_finite(), "RATE_X is known");
    let mut y = [0.0; 8];
    y[0] = 0.25;
    let r = OxiNnResult {
        seq: s.seq,
        model_hash: 0x1234,
        y: oxi_mavlink::nn::ResultY(y),
        port: 0,
        len: 1,
        ood: 0,
    };
    br.handle(&frame_of(&r), &mut sim);
    let rec = sim.step();
    let mon = rec.outputs.nn[0];
    assert_eq!(mon.state, core_types::nn::NnPortState::Shadow);
    assert!(mon.age < 50, "age {}", mon.age);
    assert_eq!(mon.term[0], 0.25);
    assert_eq!(
        sim.autopilot().nn_tally(core_types::nn::NnPort::Monitor).ok,
        1
    );
}
