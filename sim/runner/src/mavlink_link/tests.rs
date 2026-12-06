// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink bridge tests: a fake ground station flies the SITL.

use super::*;
use crate::SimConfig;
use oxi_mavlink::{
    MissionAck, MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt,
    MissionRequestList, custom_mode, frame, mission_result, mission_type,
};

const GCS: Endpoint = Endpoint {
    sysid: 255,
    compid: 190,
};

fn frame_of<M: Message>(m: &M) -> Frame {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(m, 0, GCS, &mut b);
    let mut p = Parser::new();
    b[..n].iter().find_map(|&x| p.push(x)).expect("frame")
}

fn decode_all(outbox: &[Vec<u8>]) -> Vec<Frame> {
    let mut p = Parser::new();
    let mut v = Vec::new();
    for d in outbox {
        for &b in d {
            if let Some(f) = p.push(b) {
                v.push(f);
            }
        }
        while let Some(f) = p.end_of_datagram() {
            v.push(f);
        }
    }
    v
}

/// Runs for `seconds` driving the joystick at 50 Hz; returns the outgoing frames.
fn run_for(sim: &mut Sim, br: &mut MavlinkBridge, seconds: f32, js: ManualControl) -> Vec<Frame> {
    let mut out = Vec::new();
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test"
    )]
    let n = (seconds * 1000.0) as u64;
    for i in 0..n {
        if i % 20 == 0 {
            br.handle(&frame_of(&js), sim);
        }
        let rec = sim.step();
        br.after_step(&rec, sim);
        out.extend(br.take_outbox());
    }
    decode_all(&out)
}

fn joystick(x: i16, y: i16, z: i16) -> ManualControl {
    ManualControl {
        x,
        y,
        z,
        r: 0,
        buttons: 0,
        target: 1,
    }
}

fn arm_command() -> CommandLong {
    CommandLong {
        param1: 1.0,
        command: cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    }
}

fn last_of<M: Message>(f: &[Frame]) -> Option<M> {
    f.iter().rev().find_map(Frame::parse::<M>)
}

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

fn set_mode_command(param2: f32) -> CommandLong {
    CommandLong {
        param2,
        command: cmd::DO_SET_MODE,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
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
fn heartbeat_arrives_over_udp() {
    let gcs = UdpSocket::bind("127.0.0.1:0").unwrap();
    gcs.set_read_timeout(Some(StdDuration::from_secs(5)))
        .unwrap();
    let addr = gcs.local_addr().unwrap();
    let h = std::thread::spawn(move || {
        run(Sim::new(SimConfig::default()), addr, false, Some(2.0), None)
    });
    let mut buf = [0u8; 512];
    let (n, _) = gcs.recv_from(&mut buf).expect("no datagram arrived");
    let f = decode_all(&[buf[..n].to_vec()]);
    assert!(
        f.iter().any(|x| x.parse::<Heartbeat>().is_some()),
        "no heartbeat in the first datagram: {f:?}"
    );
    h.join().unwrap().unwrap();
}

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

fn first<M: Message>(f: &[Frame]) -> Option<M> {
    f.iter().find_map(Frame::parse::<M>)
}

/// GCS side of a mission upload: answers every MISSION_REQUEST_INT.
fn upload(sim: &mut Sim, br: &mut MavlinkBridge, items: &[MissionItemInt]) -> MissionAck {
    br.handle(
        &frame_of(&MissionCount {
            count: u16::try_from(items.len()).unwrap(),
            target_system: 1,
            ..MissionCount::default()
        }),
        sim,
    );
    for _ in 0..200 {
        let rec = sim.step();
        br.after_step(&rec, sim);
        let f = decode_all(&br.take_outbox());
        if let Some(a) = first::<MissionAck>(&f) {
            return a;
        }
        if let Some(r) = first::<MissionRequestInt>(&f) {
            br.handle(&frame_of(&items[usize::from(r.seq)]), sim);
        }
    }
    panic!("no MISSION_ACK");
}

fn item(seq: u16, command: u16, z: f32) -> MissionItemInt {
    MissionItemInt {
        seq,
        command,
        z,
        x: 410_000_000,
        y: 290_000_000,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        target_system: 1,
        autocontinue: 1,
        ..MissionItemInt::default()
    }
}

#[test]
fn mission_upload_is_acked_after_the_core_accepts_and_downloads_back() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let items = [
        item(0, cmd::NAV_TAKEOFF, 8.0),
        item(1, cmd::NAV_WAYPOINT, 12.0),
        item(2, cmd::NAV_RETURN_TO_LAUNCH, 0.0),
    ];
    let a = upload(&mut sim, &mut br, &items);
    assert_eq!(a.result, mission_result::ACCEPTED);
    assert_eq!(sim.autopilot().mission().len(), 3);

    br.handle(&frame_of(&MissionRequestList::default()), &mut sim);
    let f = decode_all(&br.take_outbox());
    assert_eq!(first::<MissionCount>(&f).map(|c| c.count), Some(3));
    br.handle(
        &frame_of(&MissionRequestInt {
            seq: 1,
            ..MissionRequestInt::default()
        }),
        &mut sim,
    );
    let back = first::<MissionItemInt>(&decode_all(&br.take_outbox())).expect("item 1");
    assert_eq!(
        (back.command, back.x, back.y, back.z),
        (cmd::NAV_WAYPOINT, 410_000_000, 290_000_000, 12.0)
    );
}

#[test]
fn unsupported_item_aborts_the_upload_and_keeps_the_old_mission() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let a = upload(&mut sim, &mut br, &[item(0, cmd::NAV_TAKEOFF, 5.0)]);
    assert_eq!(a.result, mission_result::ACCEPTED);
    let mut bad = item(0, cmd::NAV_WAYPOINT, 5.0);
    bad.frame = 0; // MAV_FRAME_GLOBAL (absolute altitude)
    let a = upload(&mut sim, &mut br, &[bad]);
    assert_eq!(a.result, mission_result::UNSUPPORTED_FRAME);
    assert_eq!(sim.autopilot().mission().len(), 1);
    let a = upload(&mut sim, &mut br, &[item(0, 31_000, 5.0)]);
    assert_eq!(a.result, mission_result::UNSUPPORTED);
}

#[test]
fn mission_start_command_flies_and_reports_the_current_item() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    let a = upload(&mut sim, &mut br, &[item(0, cmd::NAV_TAKEOFF, 4.0)]);
    assert_eq!(a.result, mission_result::ACCEPTED);
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(
        &frame_of(&CommandLong {
            command: cmd::MISSION_START,
            ..CommandLong::default()
        }),
        &mut sim,
    );
    let f = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    assert_eq!(first::<MissionCurrent>(&f).map(|c| c.seq), Some(0));
    assert_eq!(
        f.iter()
            .filter_map(Frame::parse::<CommandAck>)
            .find(|a| a.command == cmd::MISSION_START)
            .map(|a| a.result),
        Some(result::ACCEPTED)
    );
    assert_eq!(sim.autopilot().mode(), FlightMode::Mission);
    assert!(
        sim.truth().altitude_m() > 3.0,
        "{}",
        sim.truth().altitude_m()
    );
}

fn texts(f: &[Frame]) -> Vec<String> {
    f.iter()
        .filter_map(Frame::parse::<oxi_mavlink::StatusText>)
        .map(|t| t.text.as_str().unwrap_or("").to_string())
        .collect()
}

#[test]
fn the_sitl_sends_the_boards_pre_arm_report() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    // Throttle up: an arm request would be refused.
    let f = run_for(&mut sim, &mut br, 6.0, joystick(0, 0, 600));
    let st = last_of::<oxi_mavlink::SysStatus>(&f).expect("no SYS_STATUS");
    let always = oxi_mavlink::SysStatus::SENSOR_AHRS | oxi_mavlink::SysStatus::SENSOR_PREARM_CHECK;
    let imu = oxi_mavlink::SysStatus::SENSOR_GYRO | oxi_mavlink::SysStatus::SENSOR_ACCEL;
    let rc = oxi_mavlink::SysStatus::SENSOR_RC_RECEIVER;
    assert_eq!(
        st.onboard_control_sensors_present & (always | imu | rc),
        always | imu | rc
    );
    // The estimate is good, the IMU and the sticks healthy; the arm check not.
    let health = st.onboard_control_sensors_health;
    assert_ne!(health & oxi_mavlink::SysStatus::SENSOR_AHRS, 0);
    assert_eq!(health & (imu | rc), imu | rc);
    assert_eq!(health & oxi_mavlink::SysStatus::SENSOR_PREARM_CHECK, 0);
    let t = texts(&f);
    assert_eq!(
        t.first().map(String::as_str),
        Some("Oxipilot ready, reset: power-on")
    );
    assert!(t.iter().any(|x| x == "prearm: throttle not low"), "{t:?}");
    // Throttle down: the check passes and the line stops.
    let f = run_for(&mut sim, &mut br, 3.0, joystick(0, 0, 0));
    let st = last_of::<oxi_mavlink::SysStatus>(&f).expect("no SYS_STATUS");
    assert_ne!(
        st.onboard_control_sensors_health & oxi_mavlink::SysStatus::SENSOR_PREARM_CHECK,
        0
    );
    let late: Vec<_> = texts(&f[f.len() / 2..]);
    assert!(late.iter().all(|x| !x.starts_with("prearm:")), "{late:?}");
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

#[test]
fn the_height_message_comes_only_with_a_valid_height() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let f = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    let n = f
        .iter()
        .filter(|x| x.parse::<oxi_mavlink::LocalPositionNed>().is_some())
        .count();
    // 5 Hz once the height is valid (a few hundred ms after start).
    assert!((15..=25).contains(&n), "{n} height messages in 5 s");
    let p = last_of::<oxi_mavlink::LocalPositionNed>(&f).expect("no height");
    assert!(p.z.abs() < 0.5, "on the ground: z {}", p.z);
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

/// GCS side of an upload of plan `ty` (ADR-0057 NP1).
fn upload_plan(sim: &mut Sim, br: &mut MavlinkBridge, ty: u8, items: &[MissionItemInt]) -> u8 {
    br.handle(
        &frame_of(&MissionCount {
            count: u16::try_from(items.len()).unwrap(),
            target_system: 1,
            mission_type: ty,
            ..MissionCount::default()
        }),
        sim,
    );
    for _ in 0..200 {
        let rec = sim.step();
        br.after_step(&rec, sim);
        let f = decode_all(&br.take_outbox());
        if let Some(a) = first::<MissionAck>(&f) {
            assert_eq!(a.mission_type, ty);
            return a.result;
        }
        if let Some(r) = first::<MissionRequestInt>(&f) {
            assert_eq!(r.mission_type, ty);
            let it = MissionItemInt {
                mission_type: ty,
                ..items[usize::from(r.seq)]
            };
            br.handle(&frame_of(&it), sim);
        }
    }
    panic!("no MISSION_ACK");
}

/// GCS side of a download of plan `ty`.
fn download_plan(sim: &mut Sim, br: &mut MavlinkBridge, ty: u8) -> Vec<MissionItemInt> {
    br.handle(
        &frame_of(&MissionRequestList {
            mission_type: ty,
            ..MissionRequestList::default()
        }),
        sim,
    );
    let n = first::<MissionCount>(&decode_all(&br.take_outbox())).expect("count");
    assert_eq!(n.mission_type, ty);
    (0..n.count)
        .map(|seq| {
            br.handle(
                &frame_of(&MissionRequestInt {
                    seq,
                    mission_type: ty,
                    ..MissionRequestInt::default()
                }),
                sim,
            );
            first::<MissionItemInt>(&decode_all(&br.take_outbox())).expect("item")
        })
        .collect()
}

fn fence_plan() -> Vec<MissionItemInt> {
    let v = |seq: u16, dx: i32| MissionItemInt {
        seq,
        command: cmd::NAV_FENCE_POLYGON_VERTEX_INCLUSION,
        frame: frame::GLOBAL_INT,
        param1: 3.0,
        x: 410_000_000 + dx,
        y: 290_000_000,
        ..MissionItemInt::default()
    };
    vec![
        v(0, 0),
        v(1, 1000),
        v(2, 2000),
        MissionItemInt {
            seq: 3,
            command: cmd::NAV_FENCE_CIRCLE_EXCLUSION,
            frame: frame::GLOBAL_INT,
            param1: 15.0,
            x: 410_000_500,
            y: 290_000_500,
            ..MissionItemInt::default()
        },
    ]
}

fn rally_plan() -> Vec<MissionItemInt> {
    vec![MissionItemInt {
        seq: 0,
        command: cmd::NAV_RALLY_POINT,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        x: 410_001_000,
        y: 290_001_000,
        z: 25.0,
        ..MissionItemInt::default()
    }]
}

#[test]
fn fence_and_rally_upload_and_download_by_type_without_touching_the_mission() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let ok = mission_result::ACCEPTED;
    let takeoff = [item(0, cmd::NAV_TAKEOFF, 5.0)];
    assert_eq!(upload(&mut sim, &mut br, &takeoff).result, ok);
    let fence = fence_plan();
    assert_eq!(
        upload_plan(&mut sim, &mut br, mission_type::FENCE, &fence),
        ok
    );
    let rally = rally_plan();
    assert_eq!(
        upload_plan(&mut sim, &mut br, mission_type::RALLY, &rally),
        ok
    );
    assert_eq!(sim.autopilot().mission().len(), 1);
    let fence = download_plan(&mut sim, &mut br, mission_type::FENCE);
    assert_eq!(fence.len(), 4);
    assert_eq!(
        (fence[3].command, fence[3].param1, fence[3].x),
        (cmd::NAV_FENCE_CIRCLE_EXCLUSION, 15.0, 410_000_500)
    );
    let rally = download_plan(&mut sim, &mut br, mission_type::RALLY);
    assert_eq!((rally.len(), rally[0].z), (1, 25.0));
    // A clear of the fence leaves the mission and the rally points.
    br.handle(
        &frame_of(&MissionClearAll {
            mission_type: mission_type::FENCE,
            ..MissionClearAll::default()
        }),
        &mut sim,
    );
    let ack = first::<MissionAck>(&decode_all(&br.take_outbox())).expect("ack");
    assert_eq!(ack.result, ok);
    assert!(download_plan(&mut sim, &mut br, mission_type::FENCE).is_empty());
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::RALLY).len(),
        1
    );
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::MISSION).len(),
        1
    );
}

#[test]
fn a_mission_too_large_for_the_vehicle_is_refused_with_no_space() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(
        &frame_of(&MissionCount {
            count: u16::try_from(crate::SITL_MISSION_ITEMS + 1).unwrap(),
            ..MissionCount::default()
        }),
        &mut sim,
    );
    let a = first::<MissionAck>(&decode_all(&br.take_outbox())).expect("ack");
    assert_eq!(a.result, mission_result::NO_SPACE);
}

#[test]
fn a_restart_with_the_plans_file_keeps_each_plan_and_hands_the_mission_to_the_core() {
    let path = std::env::temp_dir().join(format!("oxi-plans-{}.bin", std::process::id()));
    let _ = std::fs::remove_file(&path);
    {
        let mut sim = Sim::new(SimConfig::default());
        let mut br = MavlinkBridge::new();
        br.keep_plans_in(plans::FileMedium::open(path.clone()), &mut sim);
        let ok = mission_result::ACCEPTED;
        let items = [item(0, cmd::NAV_TAKEOFF, 4.0), item(1, cmd::NAV_LAND, 0.0)];
        assert_eq!(upload(&mut sim, &mut br, &items).result, ok);
        let fence = fence_plan();
        assert_eq!(
            upload_plan(&mut sim, &mut br, mission_type::FENCE, &fence),
            ok
        );
        let rally = rally_plan();
        assert_eq!(
            upload_plan(&mut sim, &mut br, mission_type::RALLY, &rally),
            ok
        );
    }
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.keep_plans_in(plans::FileMedium::open(path.clone()), &mut sim);
    let rec = sim.step();
    br.after_step(&rec, &mut sim);
    // The loaded mission is in the core, without an ack to anyone.
    assert_eq!(sim.autopilot().mission().len(), 2);
    assert!(first::<MissionAck>(&decode_all(&br.take_outbox())).is_none());
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::MISSION).len(),
        2
    );
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::FENCE).len(),
        4
    );
    assert_eq!(
        download_plan(&mut sim, &mut br, mission_type::RALLY).len(),
        1
    );
    let _ = std::fs::remove_file(&path);
}

fn ack_of(f: &[Frame], command: u16) -> Option<u8> {
    f.iter()
        .filter_map(Frame::parse::<CommandAck>)
        .filter(|a| a.command == command)
        .map(|a| a.result)
        .next_back()
}

/// `DO_REPOSITION` as `COMMAND_INT` from a map click: the point north and
/// east of the simulation origin, the height above home, the change-mode
/// flag set, the speed and the heading left to the vehicle.
fn go_here(north_m: f32, east_m: f32, alt_m: f32) -> CommandInt {
    let (x, y) = crate::scenario::ne_to_global(&SimConfig::default().origin, north_m, east_m);
    CommandInt {
        param1: -1.0,
        param2: 1.0,
        param4: f32::NAN,
        x,
        y,
        z: alt_m,
        command: cmd::DO_REPOSITION,
        target_system: 1,
        target_component: 1,
        frame: frame::GLOBAL_RELATIVE_ALT_INT,
        ..CommandInt::default()
    }
}

/// The ground station's "go here" (ADR-0057 NP4) as OxiDeck and
/// QGroundControl send it: Takeoff (mode 10) ends in Hold, a
/// `DO_REPOSITION` flies to the map point and holds there, a
/// `DO_CHANGE_ALTITUDE` changes only the height.
#[test]
fn go_here_from_the_map_flies_to_the_point_and_holds() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    #[allow(clippy::cast_precision_loss, reason = "a small mode code")]
    let takeoff = set_mode_command(custom_mode::TAKEOFF as f32);
    br.handle(&frame_of(&takeoff), &mut sim);
    let f = run_for(&mut sim, &mut br, 8.0, joystick(0, 0, 0));
    assert_eq!(ack_of(&f, cmd::DO_SET_MODE), Some(result::ACCEPTED));
    assert_eq!(sim.autopilot().mode(), FlightMode::Hold);
    br.handle(&frame_of(&go_here(15.0, -10.0, 6.0)), &mut sim);
    let f = run_for(&mut sim, &mut br, 15.0, joystick(0, 0, 0));
    assert_eq!(ack_of(&f, cmd::DO_REPOSITION), Some(result::ACCEPTED));
    assert_eq!(sim.autopilot().mode(), FlightMode::Hold);
    let p = sim.truth().pos_ned_m;
    assert!(
        (p.x - 15.0).abs() < 1.5 && (p.y + 10.0).abs() < 1.5,
        "{p:?}"
    );
    let h = sim.truth().altitude_m();
    assert!((h - 6.0).abs() < 1.0, "height {h}");
    let up = CommandLong {
        param1: 9.0,
        param2: f32::from(frame::GLOBAL_RELATIVE_ALT),
        command: cmd::DO_CHANGE_ALTITUDE,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    };
    br.handle(&frame_of(&up), &mut sim);
    let f = run_for(&mut sim, &mut br, 8.0, joystick(0, 0, 0));
    assert_eq!(ack_of(&f, cmd::DO_CHANGE_ALTITUDE), Some(result::ACCEPTED));
    let h = sim.truth().altitude_m();
    assert!((h - 9.0).abs() < 1.0, "height {h}");
    let p = sim.truth().pos_ned_m;
    assert!(
        (p.x - 15.0).abs() < 1.5 && (p.y + 10.0).abs() < 1.5,
        "{p:?}"
    );
}

/// A "go here" disarmed or on the ground is refused, with its reason.
#[test]
fn go_here_disarmed_or_on_the_ground_is_denied_and_said() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = run_for(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&frame_of(&go_here(5.0, 0.0, 5.0)), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.2, joystick(0, 0, 0));
    assert_eq!(ack_of(&f, cmd::DO_REPOSITION), Some(result::DENIED));
    assert!(
        texts(&f).iter().any(|t| t == "refused: not armed"),
        "{:?}",
        texts(&f)
    );
    br.handle(&frame_of(&arm_command()), &mut sim);
    let _ = run_for(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(&frame_of(&go_here(5.0, 0.0, 5.0)), &mut sim);
    let f = run_for(&mut sim, &mut br, 0.2, joystick(0, 0, 0));
    assert_eq!(ack_of(&f, cmd::DO_REPOSITION), Some(result::DENIED));
    assert!(
        texts(&f)
            .iter()
            .any(|t| t == "refused: on the ground: take off first"),
        "{:?}",
        texts(&f)
    );
    // A frame the vehicle does not take never reaches the core.
    let local = CommandInt {
        frame: 1,
        ..go_here(5.0, 0.0, 5.0)
    };
    br.handle(&frame_of(&local), &mut sim);
    let f = decode_all(&br.take_outbox());
    assert_eq!(ack_of(&f, cmd::DO_REPOSITION), Some(result::UNSUPPORTED));
}
