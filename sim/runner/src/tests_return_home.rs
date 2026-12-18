// SPDX-License-Identifier: BSD-3-Clause
//! RC loss actions and Return.

use super::*;

#[test]
fn rc_loss_holds_first_and_restores_the_mode_if_rc_returns() {
    let mut s = sim(51);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    let point = horizontal_pos(s.truth());
    let altitude = s.truth().altitude_m();
    s.set_rc(None);
    // Hold: stays in place and at altitude for 4 s.
    let (mut max_horiz, mut max_vert): (f32, f32) = (0.0, 0.0);
    run_for(&mut s, 4.0, |r| {
        max_horiz = max_horiz.max(distance(horizontal_pos(&r.truth), point));
        max_vert = max_vert.max((r.truth.altitude_m() - altitude).abs());
    });
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    assert!(
        max_horiz < 0.5 && max_vert < 0.4,
        "Hold: horizontal {max_horiz:.2} m, vertical {max_vert:.2} m"
    );
    // RC returns during Hold: the previous mode (PositionHold) is restored.
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
}

#[test]
fn rc_loss_returns_home_after_hold_and_the_action_continues_if_rc_returns() {
    let mut s = sim(52);
    poshold_take_off(&mut s, 5.0);
    run_for(&mut s, 3.0, |_| {});
    let altitude = s.truth().altitude_m();
    s.set_rc(None);
    run_for(&mut s, 7.0, |_| {});
    // Hold (5 s) is over, the action (Return) has started: climbing to the return altitude.
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    assert!(
        s.truth().altitude_m() > altitude + 0.5,
        "did not start climbing"
    );
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(&mut s, 0.5, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::ReturnToLaunch,
        "the action was cancelled"
    );
    // If the operator explicitly selects a mode, they take control (PX4: change the mode from RC/GCS).
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
}

/// Takes off in PositionHold, moves away from home with the forward stick and stops.
/// Returns: the true home position (the take-off point).
fn move_away(s: &mut Sim, alt_m: f32, duration_s: f32) -> [f32; 2] {
    let home = horizontal_pos(s.truth());
    poshold_take_off(s, alt_m);
    run_for(s, 2.0, |_| {});
    s.set_rc(Some([MID, 2000, MID, MID]));
    run_for(s, duration_s, |_| {});
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(s, 4.0, |_| {});
    assert!(
        distance(horizontal_pos(s.truth()), home) > 10.0,
        "did not move far enough from home"
    );
    home
}

/// Highest altitude during the return, and the position and speed of the first touchdown.
fn watch_return(s: &mut Sim, duration_s: f32) -> (f32, Option<([f32; 2], f32)>) {
    let mut max_alt: f32 = 0.0;
    let mut contact = None;
    run_for(s, duration_s, |r| {
        max_alt = max_alt.max(r.truth.altitude_m());
        if let Some(v) = r.impact_speed_mps {
            contact.get_or_insert((horizontal_pos(&r.truth), v));
        }
    });
    (max_alt, contact)
}

#[test]
fn rtl_command_climbs_returns_home_lands_and_disarms() {
    // PX4's defaults: RTL_RETURN_ALT 60 m, and the landing descends at
    // ALT_VEL_DOWN (1.5 m/s) above LAND_SLOW_ALT (10 m), slowing to
    // FS_DESCENT_VEL (0.7 m/s) at LAND_FINAL_ALT (5 m).
    let mut s = sim(41);
    let home = move_away(&mut s, 5.0, 3.0);
    s.send_command(Command::ReturnToLaunch);
    run_for(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    let mut max_alt: f32 = 0.0;
    let mut top_s = 0.0;
    let mut touchdown = None;
    let mut fast_dn: f32 = 0.0;
    let mut last_dn: f32 = 0.0;
    let mut k = 0u32;
    while touchdown.is_none() && k < 150_000 {
        let r = s.step();
        #[allow(clippy::cast_precision_loss, reason = "a step count")]
        let t = k as f32 / 1000.0;
        let a = r.truth.altitude_m();
        if a > max_alt {
            max_alt = a;
            top_s = t;
        }
        let dn = r.truth.vel_ned_mps.z;
        if a > 20.0 && a < 50.0 && t > top_s {
            fast_dn = fast_dn.max(dn);
        }
        if a > 1.0 && a < 4.0 {
            last_dn = last_dn.max(dn);
        }
        if let Some(v) = r.impact_speed_mps {
            touchdown = Some((horizontal_pos(&r.truth), v, t));
        }
        k += 1;
    }
    // It started from 5 m: climbed to the return altitude of home + 60 m.
    assert!(max_alt > 59.3, "return altitude {max_alt:.2} m");
    let (spot, v, t) = touchdown.expect("did not land in 150 s");
    // From the top to touchdown: 50 m at 1.5 m/s, the slowing stage and
    // 5 m at 0.7 m/s make 45 s (one rate of 0.7 m/s all the way: 86 s).
    let descent_s = t - top_s;
    std::println!("Return from 60 m: {t:.1} s, descent {descent_s:.1} s");
    assert!(
        (40.0..52.0).contains(&descent_s),
        "descent from {max_alt:.1} m took {descent_s:.1} s"
    );
    assert!(
        (fast_dn - 1.5).abs() < 0.3,
        "upper descent {fast_dn:.2} m/s"
    );
    assert!(last_dn < 0.9, "descent below 4 m {last_dn:.2} m/s");
    assert!(
        distance(spot, home) < 1.5,
        "landed {:.2} m from home",
        distance(spot, home)
    );
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
    run_for(&mut s, 3.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn rtl_from_high_returns_without_descending() {
    let mut s = sim(42);
    let home = move_away(&mut s, 14.0, 3.0);
    let start = s.truth().altitude_m();
    s.send_command(Command::ReturnToLaunch);
    // Altitude must be kept during the horizontal return home.
    let mut min_alt = f32::INFINITY;
    let mut step_count = 0;
    while distance(horizontal_pos(s.truth()), home) > 2.0 {
        let _ = s.step();
        min_alt = min_alt.min(s.truth().altitude_m());
        step_count += 1;
        assert!(step_count < 40_000, "did not return home");
    }
    assert!(
        min_alt > start - 0.8,
        "descended during the return: {start:.2} → {min_alt:.2} m"
    );
}

#[test]
fn rc_loss_holds_then_returns_home() {
    let mut s = sim(43);
    short_return(&mut s);
    let home = move_away(&mut s, 5.0, 3.0);
    let departure = horizontal_pos(s.truth());
    s.set_rc(None);
    // Hold: stays in place for 5 s.
    run_for(&mut s, 4.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    assert!(distance(horizontal_pos(s.truth()), departure) < 0.6);
    run_for(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    let (_, contact) = watch_return(&mut s, 60.0);
    let (spot, v) = contact.expect("did not land");
    assert!(
        distance(spot, home) < 1.5,
        "landed {:.2} m from home",
        distance(spot, home)
    );
    assert!(v < 1.5, "touchdown speed {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn rtl_is_rejected_without_a_position() {
    let mut s = without_gnss(44);
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    run_for(&mut s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    s.send_command(Command::ReturnToLaunch);
    let mut rejected = false;
    run_for(&mut s, 0.1, |r| {
        rejected |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(rejected, "RTL was not rejected without a position");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}
