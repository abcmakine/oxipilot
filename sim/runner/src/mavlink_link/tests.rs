// SPDX-License-Identifier: GPL-3.0-or-later
//! MAVLink köprüsü testleri: sahte bir yer istasyonu SITL'i uçurur.

use super::*;
use crate::SimConfig;

const GCS: Endpoint = Endpoint {
    sysid: 255,
    compid: 190,
};

fn cerceve<M: Message>(m: &M) -> Frame {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = encode(m, 0, GCS, &mut b);
    let mut p = Parser::new();
    b[..n].iter().find_map(|&x| p.push(x)).expect("çerçeve")
}

fn coz(outbox: &[Vec<u8>]) -> Vec<Frame> {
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

/// Joystick'i 50 Hz'de sürerek `saniye` koşar; giden çerçeveleri döner.
fn kos(sim: &mut Sim, br: &mut MavlinkBridge, saniye: f32, js: ManualControl) -> Vec<Frame> {
    let mut out = Vec::new();
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "test"
    )]
    let n = (saniye * 1000.0) as u64;
    for i in 0..n {
        if i % 20 == 0 {
            br.handle(&cerceve(&js), sim);
        }
        let rec = sim.step();
        br.after_step(&rec, sim);
        out.extend(br.take_outbox());
    }
    coz(&out)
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

fn arm_komutu() -> CommandLong {
    CommandLong {
        param1: 1.0,
        command: cmd::COMPONENT_ARM_DISARM,
        target_system: 1,
        target_component: 1,
        ..CommandLong::default()
    }
}

fn son<M: Message>(f: &[Frame]) -> Option<M> {
    f.iter().rev().find_map(Frame::parse::<M>)
}

#[test]
fn gcs_arm_eder_althold_secer_joystickle_tirmanir() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let alt_gaz = joystick(0, 0, 0);
    let f = kos(&mut sim, &mut br, 5.0, alt_gaz);
    let hb = son::<Heartbeat>(&f).expect("heartbeat yok");
    assert_eq!(hb.base_mode & mode_flag::SAFETY_ARMED, 0);
    assert_eq!(hb.system_status, state::STANDBY);

    br.handle(&cerceve(&arm_komutu()), &mut sim);
    let f = kos(&mut sim, &mut br, 0.3, alt_gaz);
    let ack = son::<CommandAck>(&f).expect("ack yok");
    assert_eq!(ack.command, cmd::COMPONENT_ARM_DISARM);
    assert_eq!(ack.result, result::ACCEPTED);

    br.handle(
        &cerceve(&SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            target_system: 1,
            base_mode: mode_flag::CUSTOM_MODE_ENABLED,
        }),
        &mut sim,
    );
    // Tam gaz yukarı (AltHold: 2.5 m/s tırmanma), sonra orta.
    let _ = kos(&mut sim, &mut br, 2.5, joystick(0, 0, 1000));
    let f = kos(&mut sim, &mut br, 1.5, joystick(0, 0, 500));
    let hb = son::<Heartbeat>(&f).expect("heartbeat yok");
    assert_ne!(hb.base_mode & mode_flag::SAFETY_ARMED, 0);
    assert_eq!(hb.custom_mode, custom_mode::ALT_HOLD);
    assert_eq!(hb.system_status, state::ACTIVE);
    let pos = son::<GlobalPositionInt>(&f).expect("konum yok");
    assert!(
        pos.relative_alt > 3_000,
        "göreli irtifa {} mm",
        pos.relative_alt
    );
    // Telemetri gerçek durumla tutarlı (kestirim, 0.5 m içinde).
    #[allow(clippy::cast_possible_truncation, reason = "test, küçük irtifa")]
    let gercek_mm = (sim.truth().altitude_m() * 1000.0) as i32;
    assert!(
        (pos.relative_alt - gercek_mm).abs() < 500,
        "{} / {gercek_mm}",
        pos.relative_alt
    );
    let att = son::<Attitude>(&f).expect("yönelim yok");
    assert!(att.roll.abs() < 0.05 && att.pitch.abs() < 0.05);
}

#[test]
fn gaz_yukaridayken_arm_reddedilir_ve_bildirilir() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = kos(&mut sim, &mut br, 5.0, joystick(0, 0, 600));
    br.handle(&cerceve(&arm_komutu()), &mut sim);
    let f = kos(&mut sim, &mut br, 0.3, joystick(0, 0, 600));
    let ack = son::<CommandAck>(&f).expect("ack yok");
    assert_eq!(ack.result, result::DENIED);
    assert_eq!(sim.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn bilinmeyen_komut_desteklenmiyor_yaniti_alir() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(
        &cerceve(&CommandLong {
            command: 31_000,
            ..CommandLong::default()
        }),
        &mut sim,
    );
    let f = coz(&br.take_outbox());
    assert_eq!(
        son::<CommandAck>(&f).map(|a| a.result),
        Some(result::UNSUPPORTED)
    );
}

#[test]
fn joystick_susarsa_rc_kaybi_failsafe_e_gecer() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = kos(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&cerceve(&arm_komutu()), &mut sim);
    let _ = kos(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(
        &cerceve(&SetMode {
            custom_mode: custom_mode::ALT_HOLD,
            ..SetMode::default()
        }),
        &mut sim,
    );
    let _ = kos(&mut sim, &mut br, 2.0, joystick(0, 0, 1000));
    // Joystick susar: 0.5 s sonra RC kesilir, 0.5 s sonra çekirdek RC
    // kaybını görür. Heartbeat 1 Hz olduğundan pencere 2.5 s.
    let mut out = Vec::new();
    for _ in 0..2500 {
        let rec = sim.step();
        br.after_step(&rec, &mut sim);
        out.extend(br.take_outbox());
    }
    let hb = son::<Heartbeat>(&coz(&out)).expect("heartbeat yok");
    assert_eq!(hb.custom_mode, custom_mode::SAFETY_OVERRIDE);
    assert_eq!(hb.system_status, state::CRITICAL);
    assert_eq!(sim.autopilot().mode(), FlightMode::SafetyOverride);
}

#[test]
fn udp_uzerinden_heartbeat_gelir() {
    let gcs = UdpSocket::bind("127.0.0.1:0").unwrap();
    gcs.set_read_timeout(Some(StdDuration::from_secs(5)))
        .unwrap();
    let addr = gcs.local_addr().unwrap();
    let h = std::thread::spawn(move || run(Sim::new(SimConfig::default()), addr, false, Some(2.0)));
    let mut buf = [0u8; 512];
    let (n, _) = gcs.recv_from(&mut buf).expect("datagram gelmedi");
    let f = coz(&[buf[..n].to_vec()]);
    assert!(
        f.iter().any(|x| x.parse::<Heartbeat>().is_some()),
        "ilk datagramda heartbeat yok: {f:?}"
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
    br.handle(&cerceve(&ParamRequestList::default()), &mut sim);
    let v = param_values(&coz(&br.take_outbox()));
    let n = sim.autopilot().params().len();
    assert_eq!(v.len(), n);
    for (i, p) in v.iter().enumerate() {
        assert_eq!(usize::from(p.param_index), i);
        assert_eq!(usize::from(p.param_count), n);
    }
    assert!(
        v.iter()
            .any(|p| p.param_id.as_str() == Some("RTL_RETURN_ALT")
                && (p.param_value - 10.0).abs() < 1e-6)
    );
}

#[test]
fn param_read_by_name_and_by_index() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(
        &cerceve(&ParamRequestRead {
            param_index: -1,
            param_id: Name16::from_name("FS_HOLD_T"),
            ..ParamRequestRead::default()
        }),
        &mut sim,
    );
    br.handle(
        &cerceve(&ParamRequestRead {
            param_index: 0,
            ..ParamRequestRead::default()
        }),
        &mut sim,
    );
    let v = param_values(&coz(&br.take_outbox()));
    assert_eq!(v[0].param_id.as_str(), Some("FS_HOLD_T"));
    assert_eq!(v[1].param_index, 0);
}

#[test]
fn param_set_goes_through_the_core_and_reads_back_the_value_in_effect() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    br.handle(&cerceve(&set("RTL_RETURN_ALT", 25.0)), &mut sim);
    let rec = sim.step();
    br.after_step(&rec, &mut sim);
    let v = param_values(&coz(&br.take_outbox()));
    assert_eq!(v.len(), 1);
    assert!((v[0].param_value - 25.0).abs() < 1e-6);
    let i = usize::from(v[0].param_index);
    assert_eq!(sim.autopilot().params().f32(i), 25.0);

    // Out of range: refused by the core, the old value is read back.
    br.handle(&cerceve(&set("RTL_RETURN_ALT", 500.0)), &mut sim);
    let rec = sim.step();
    assert!(
        rec.outputs
            .events
            .iter()
            .any(|(_, e)| matches!(e, Event::ParamRejected { .. }))
    );
    br.after_step(&rec, &mut sim);
    let v = param_values(&coz(&br.take_outbox()));
    assert!((v[0].param_value - 25.0).abs() < 1e-6);

    // Unknown name: no answer at all.
    br.handle(&cerceve(&set("NO_SUCH_PARAM", 1.0)), &mut sim);
    let rec = sim.step();
    br.after_step(&rec, &mut sim);
    assert!(param_values(&coz(&br.take_outbox())).is_empty());
}

#[test]
fn disarmed_only_parameter_cannot_change_in_flight() {
    let mut sim = Sim::new(SimConfig::default());
    let mut br = MavlinkBridge::new();
    let _ = kos(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    br.handle(&cerceve(&arm_komutu()), &mut sim);
    let _ = kos(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    assert_ne!(sim.autopilot().mode(), FlightMode::Disarmed);
    br.handle(&cerceve(&set("RC_TIMEOUT_T", 2.0)), &mut sim);
    let f = kos(&mut sim, &mut br, 0.02, joystick(0, 0, 0));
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
        &cerceve(&MissionCount {
            count: u16::try_from(items.len()).unwrap(),
            target_system: 1,
            ..MissionCount::default()
        }),
        sim,
    );
    for _ in 0..200 {
        let rec = sim.step();
        br.after_step(&rec, sim);
        let f = coz(&br.take_outbox());
        if let Some(a) = first::<MissionAck>(&f) {
            return a;
        }
        if let Some(r) = first::<MissionRequestInt>(&f) {
            br.handle(&cerceve(&items[usize::from(r.seq)]), sim);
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

    br.handle(&cerceve(&MissionRequestList::default()), &mut sim);
    let f = coz(&br.take_outbox());
    assert_eq!(first::<MissionCount>(&f).map(|c| c.count), Some(3));
    br.handle(
        &cerceve(&MissionRequestInt {
            seq: 1,
            ..MissionRequestInt::default()
        }),
        &mut sim,
    );
    let back = first::<MissionItemInt>(&coz(&br.take_outbox())).expect("item 1");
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
    let _ = kos(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
    let a = upload(&mut sim, &mut br, &[item(0, cmd::NAV_TAKEOFF, 4.0)]);
    assert_eq!(a.result, mission_result::ACCEPTED);
    br.handle(&cerceve(&arm_komutu()), &mut sim);
    let _ = kos(&mut sim, &mut br, 0.3, joystick(0, 0, 0));
    br.handle(
        &cerceve(&CommandLong {
            command: cmd::MISSION_START,
            ..CommandLong::default()
        }),
        &mut sim,
    );
    let f = kos(&mut sim, &mut br, 5.0, joystick(0, 0, 0));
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
