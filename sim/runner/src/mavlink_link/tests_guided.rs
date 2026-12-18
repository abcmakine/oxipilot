// SPDX-License-Identifier: BSD-3-Clause
//! Guided: go here from the map.

use super::*;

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
