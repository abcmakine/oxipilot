// SPDX-License-Identifier: BSD-3-Clause
//! Land.

use super::*;

/// Lands with `Command::Land` from the current hover: returns the drift
/// from where Land started to the touchdown, and the touchdown speed.
fn land_here(s: &mut Sim) -> (f32, f32) {
    let start = horizontal_pos(s.truth());
    s.send_command(Command::Land);
    run_for(s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Land, "Land not entered");
    let mut contact = None;
    let mut modes_ok = true;
    run_for(s, 30.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            contact.get_or_insert((horizontal_pos(&r.truth), v));
        }
        modes_ok &= matches!(r.outputs.mode, FlightMode::Land | FlightMode::Disarmed);
    });
    assert!(modes_ok, "left Land before the disarm");
    let (spot, v) = contact.expect("did not touch down");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed, "did not disarm");
    (distance(spot, start), v)
}

#[test]
fn land_from_position_hold_descends_in_place_and_disarms() {
    let mut s = sim(61);
    poshold_take_off(&mut s, 6.0);
    run_for(&mut s, 2.0, |_| {});
    let (drift, v) = land_here(&mut s);
    assert!(drift < 1.0, "drifted {drift:.2} m while landing");
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
}

#[test]
fn land_without_a_position_estimate_stays_level_touches_down_and_disarms() {
    // No GNSS: Land holds the attitude level (no position to hold) and
    // still detects the touchdown on the barometer's height.
    let mut s = without_gnss(62);
    take_off(&mut s, 5.0);
    run_for(&mut s, 1.0, |_| {});
    let mut max_tilt: f32 = 0.0;
    let start = horizontal_pos(s.truth());
    s.send_command(Command::Land);
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Land);
    let mut contact = None;
    run_for(&mut s, 30.0, |r| {
        if contact.is_none() {
            max_tilt = max_tilt.max(tilt_deg(&r.truth));
        }
        if let Some(v) = r.impact_speed_mps {
            contact.get_or_insert((horizontal_pos(&r.truth), v));
        }
    });
    let (spot, v) = contact.expect("did not touch down");
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
    assert!(max_tilt < 5.0, "tilt while landing {max_tilt:.2} deg");
    assert!(
        distance(spot, start) < 3.0,
        "drifted {:.2} m",
        distance(spot, start)
    );
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn land_is_refused_on_a_disarmed_vehicle() {
    let mut s = sim(63);
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 3.0, |_| {});
    s.send_command(Command::SetMode(FlightMode::Land));
    let mut refused = false;
    run_for(&mut s, 0.1, |r| {
        refused |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::NotArmed,
            }
        });
    });
    assert!(refused);
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}
