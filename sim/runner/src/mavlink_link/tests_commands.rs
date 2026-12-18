// SPDX-License-Identifier: BSD-3-Clause
//! Commands: arming, modes, the joystick, the thrust hop.

use super::*;

#[test]
fn gcs_arms_selects_althold_and_climbs_with_the_joystick() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let low_throttle = joystick(0, 0, 0);
    let f = run_for(&mut sim, &mut br, 5.0, low_throttle);
    let hb = last_of::<Heartbeat>(&f).expect("no heartbeat");
    assert_eq!(hb.base_mode & mode_flag::SAFETY_ARMED, 0);
    assert_eq!(hb.system_status, state::STANDBY);

    br.handle(&frame_of(&arm_command()), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.3, low_throttle);
    let ack = last_of::<CommandAck>(&f).expect("no ack");
    assert_eq!(ack.command, cmd::COMPONENT_ARM_DISARM);
    assert_eq!(ack.result, result::ACCEPTED);

    br.handle(
        &frame_of(&SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            target_system: 1,
            base_mode: mode_flag::CUSTOM_MODE_ENABLED,
        }),
        &mut sim,
    );
    // Full throttle up (AltHold: 2.5 m/s climb), then centred.
    let _ = run_for(&mut sim, &mut br, 2.5, joystick(0, 0, 1000));
    let f = run_for(&mut sim, &mut br, 1.5, joystick(0, 0, 500));
    let hb = last_of::<Heartbeat>(&f).expect("no heartbeat");
    assert_ne!(hb.base_mode & mode_flag::SAFETY_ARMED, 0);
    assert_eq!(hb.custom_mode, custom_mode::ALT_HOLD);
    assert_eq!(hb.system_status, state::ACTIVE);
    let pos = last_of::<GlobalPositionInt>(&f).expect("no position");
    assert!(
        pos.relative_alt > 3_000,
        "relative altitude {} mm",
        pos.relative_alt
    );
    // Telemetry is consistent with the true state (estimate, within 0.5 m).
    #[allow(clippy::cast_possible_truncation, reason = "test, small altitude")]
    let true_mm = (sim.truth().altitude_m() * 1000.0) as i32;
    assert!(
        (pos.relative_alt - true_mm).abs() < 500,
        "{} / {true_mm}",
        pos.relative_alt
    );
    let att = last_of::<Attitude>(&f).expect("no attitude");
    assert!(att.roll.abs() < 0.05 && att.pitch.abs() < 0.05);
}

#[test]
fn arm_is_refused_and_reported_with_the_throttle_up() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 600));
    br.handle(&frame_of(&arm_command()), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 600));
    let ack = last_of::<CommandAck>(&f).expect("no ack");
    assert_eq!(ack.result, result::DENIED);
    assert_eq!(sim.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn unknown_command_gets_an_unsupported_reply() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(
        &frame_of(&CommandLong {
            command: 31_000,
            ..CommandLong::default()
        }),
        &mut sim,
    );
    let f = decode_all(&br.take_outbox());
    assert_eq!(
        last_of::<CommandAck>(&f).map(|a| a.result),
        Some(result::UNSUPPORTED)
    );
}

#[test]
fn mode_codes_are_the_mavlink_contract() {
    let contract = [
        (FlightMode::Disarmed, custom_mode::DISARMED),
        (FlightMode::Manual, custom_mode::MANUAL),
        (FlightMode::Stabilize, custom_mode::STABILIZE),
        (FlightMode::AltHold, custom_mode::ALT_HOLD),
        (FlightMode::PositionHold, custom_mode::POSITION_HOLD),
        (FlightMode::Mission, custom_mode::MISSION),
        (FlightMode::ReturnToLaunch, custom_mode::RETURN_TO_LAUNCH),
        (FlightMode::Land, custom_mode::LAND),
        (FlightMode::SafetyOverride, custom_mode::SAFETY_OVERRIDE),
        (FlightMode::Hold, custom_mode::HOLD),
        (FlightMode::Takeoff, custom_mode::TAKEOFF),
    ];
    assert_eq!(contract.len(), FlightMode::ALL.len());
    for (m, c) in contract {
        assert_eq!(m.code(), c, "{m:?}");
        assert_eq!(FlightMode::from_code(c), Some(m));
    }
}

#[test]
fn malformed_set_mode_is_denied_and_never_disarms() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let low_throttle = joystick(0, 0, 0);
    let _ = run_for(&mut sim, &mut br, 5.0, low_throttle);
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, low_throttle);
    let armed = sim.autopilot().mode();
    assert!(armed.allows_armed());
    // NaN, negative, 0 (Disarmed), 8 (SafetyOverride), unknown, fraction.
    for p in [f32::NAN, -1.0, 0.0, 8.0, 11.0, 2.5] {
        br.handle(&frame_of(&set_mode_command(p)), &mut sim);
        let f = decode_all(&br.take_outbox());
        assert_eq!(
            last_of::<CommandAck>(&f).map(|a| a.result),
            Some(result::DENIED),
            "param2 {p}"
        );
        let _ = run_for(&mut sim, &mut br, 0.05, low_throttle);
        assert_eq!(sim.autopilot().mode(), armed, "param2 {p}");
    }
}

#[test]
fn joystick_silence_becomes_rc_loss_and_failsafe() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(
        &frame_of(&SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            ..SetMode::default()
        }),
        &mut sim,
    );
    let _ = run_for(&mut sim, &mut br, 2.0, joystick(0, 0, 1000));
    // The joystick goes silent: after 0.5 s the RC is cut, and after another 0.5 s the core sees the RC
    // loss. The heartbeat is 1 Hz, so the window is 2.5 s.
    let mut out = Vec::new();
    for _ in 0..2500 {
        let rec = sim.step();
        br.after_step(&rec, &mut sim);
        out.extend(br.take_outbox());
    }
    let hb = last_of::<Heartbeat>(&decode_all(&out)).expect("no heartbeat");
    assert_eq!(hb.custom_mode, custom_mode::SAFETY_OVERRIDE);
    assert_eq!(hb.system_status, state::CRITICAL);
    assert_eq!(sim.autopilot().mode(), FlightMode::SafetyOverride);
}

#[test]
fn set_mode_is_answered_like_do_set_mode() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(
        &frame_of(&SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            target_system: 1,
            base_mode: mode_flag::CUSTOM_MODE_ENABLED,
        }),
        &mut sim,
    );
    let f = run_for(&mut sim, &mut br, 0.1, joystick(0, 0, 0));
    let ack = last_of::<CommandAck>(&f).expect("no ack");
    assert_eq!(ack.command, cmd::DO_SET_MODE);
    assert_eq!(ack.result, result::ACCEPTED);
    assert_eq!(sim.autopilot().mode(), FlightMode::AltHold);
}

fn hop_command(ceiling: f32, ramp_s: f32, hold_s: f32) -> CommandLong {
    CommandLong {
        param1: ceiling,
        param2: ramp_s,
        param3: hold_s,
        command: cmd::THRUST_HOP,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    }
}

#[test]
fn a_thrust_hop_is_acknowledged_said_and_ends_by_itself() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    // Not a number in param2: refused before the core, said why.
    br.handle(&frame_of(&hop_command(0.3, f32::NAN, 0.5)), &mut sim);
    let f = decode_all(&br.take_outbox());
    assert_eq!(
        last_of::<CommandAck>(&f).map(|a| (a.command, a.result)),
        Some((cmd::THRUST_HOP, result::DENIED))
    );
    assert!(
        texts(&f)
            .iter()
            .any(|t| t.starts_with("refused: thrust hop"))
    );
    // Disarmed: the core refuses it, with its reason.
    br.handle(&frame_of(&hop_command(0.3, 1.0, 0.5)), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.1, joystick(0, 0, 0));
    assert_eq!(
        last_of::<CommandAck>(&f).map(|a| a.result),
        Some(result::DENIED)
    );
    assert!(
        texts(&f).iter().any(|t| t == "refused: not armed"),
        "{:?}",
        texts(&f)
    );
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(&frame_of(&hop_command(0.3, 1.0, 0.5)), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.1, joystick(0, 0, 0));
    assert_eq!(
        last_of::<CommandAck>(&f).map(|a| (a.command, a.result)),
        Some((cmd::THRUST_HOP, result::ACCEPTED))
    );
    assert!(
        texts(&f)
            .iter()
            .any(|t| t == "thrust hop: to 30%, ramp 1.0 s, hold 0.5 s"),
        "{:?}",
        texts(&f)
    );
    // Up 1 s, hold 0.5 s, down 1 s: disarmed by itself.
    let f = run_for(&mut sim, &mut br, 3.0, joystick(0, 0, 0));
    assert!(
        texts(&f)
            .iter()
            .any(|t| t == "thrust hop: hold done, ramping down")
    );
    assert_eq!(sim.autopilot().mode(), FlightMode::Disarmed);
}
