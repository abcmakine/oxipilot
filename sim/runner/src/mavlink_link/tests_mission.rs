// SPDX-License-Identifier: BSD-3-Clause
//! The mission protocol and mission flight.

use super::*;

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
