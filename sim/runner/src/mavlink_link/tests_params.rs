// SPDX-License-Identifier: BSD-3-Clause
//! The parameter protocol.

use super::*;

fn param_values(f: &[Frame]) -> Vec<ParamValue> {
    f.iter().filter_map(Frame::parse::<ParamValue>).collect()
}

fn set(name: &str, value: f32) -> ParamSet {
    ParamSet {
        param_value: value,
        target_system: 1,
        target_component: 1,
        param_id: Name16::from_name(name),
        param_type: param_type::REAL32,
    }
}

#[test]
fn param_list_sends_every_parameter_once() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(&frame_of(&ParamRequestList::default()), &mut sim);
    let v = param_values(&decode_all(&br.take_outbox()));
    let n = sim.autopilot().params().len();
    assert_eq!(v.len(), n);
    for (i, p) in v.iter().enumerate() {
        assert_eq!(usize::from(p.param_index), i);
        assert_eq!(usize::from(p.param_count), n);
    }
    assert!(
        v.iter()
            .any(|p| p.param_id.as_str() == Some("RTL_RETURN_ALT")
                && (p.param_value - 60.0).abs() < 1e-6)
    );
}

#[test]
fn param_read_by_name_and_by_index() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(
        &frame_of(&ParamRequestRead {
            param_index: -1,
            param_id: Name16::from_name("FS_HOLD_T"),
            ..ParamRequestRead::default()
        }),
        &mut sim,
    );
    br.handle(
        &frame_of(&ParamRequestRead {
            param_index: 0,
            ..ParamRequestRead::default()
        }),
        &mut sim,
    );
    let v = param_values(&decode_all(&br.take_outbox()));
    assert_eq!(v[0].param_id.as_str(), Some("FS_HOLD_T"));
    assert_eq!(v[1].param_index, 0);
}

#[test]
fn param_set_goes_through_the_core_and_reads_back_the_value_in_effect() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(&frame_of(&set("RTL_RETURN_ALT", 25.0)), &mut sim);
    let rec = sim.step();
    br.after_step(&rec, &mut sim);
    let v = param_values(&decode_all(&br.take_outbox()));
    assert_eq!(v.len(), 1);
    assert!((v[0].param_value - 25.0).abs() < 1e-6);
    let i = usize::from(v[0].param_index);
    assert_eq!(
        sim.autopilot().params().get(i),
        Some(core_types::ParamValue::F32(25.0))
    );

    // Out of range: refused by the core, the old value is read back.
    br.handle(&frame_of(&set("RTL_RETURN_ALT", 500.0)), &mut sim);
    let rec = sim.step();
    assert!(
        rec.outputs
            .events
            .iter()
            .any(|(_, e)| matches!(e, Event::ParamRejected { .. }))
    );
    br.after_step(&rec, &mut sim);
    let v = param_values(&decode_all(&br.take_outbox()));
    assert!((v[0].param_value - 25.0).abs() < 1e-6);

    // Unknown name: no answer at all.
    br.handle(&frame_of(&set("NO_SUCH_PARAM", 1.0)), &mut sim);
    let rec = sim.step();
    br.after_step(&rec, &mut sim);
    assert!(param_values(&decode_all(&br.take_outbox())).is_empty());
}

#[test]
fn disarmed_only_parameter_cannot_change_in_flight() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    assert_ne!(sim.autopilot().mode(), FlightMode::Disarmed);
    br.handle(&frame_of(&set("RC_TIMEOUT_T", 2.0)), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.02, joystick(0, 0, 0));
    let v = param_values(&f);
    assert!(
        v.iter()
            .any(|p| p.param_id.as_str() == Some("RC_TIMEOUT_T")
                && (p.param_value - 0.5).abs() < 1e-6)
    );
}
