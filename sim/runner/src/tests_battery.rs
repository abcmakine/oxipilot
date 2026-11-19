// SPDX-License-Identifier: GPL-3.0-or-later
//! Battery monitoring in closed loop (roadmap B2, ADR-0023): the simulated
//! 4S 5 Ah pack (`sim_vehicles::battery`, 0.03 ohm: about 0.8 V of sag in
//! a hover, 3 V at full throttle) against the core's rules.

use super::*;
use core_types::{Event, FlightMode, RejectReason};
use sim_vehicles::battery::BatteryParams;

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;

fn sim_with_battery(seed: u64, battery: Option<BatteryParams>) -> Sim {
    Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        battery,
        ..SimConfig::default()
    })
}

fn pack(charge: f32) -> Option<BatteryParams> {
    Some(BatteryParams {
        charge,
        ..BatteryParams::lipo_4s_5ah()
    })
}

/// Battery events seen while running.
#[derive(Debug, Default)]
struct Seen {
    detected: u32,
    warnings: u32,
    criticals: u32,
    refused_low: u32,
    modes: Vec<FlightMode>,
}

impl Seen {
    fn add(&mut self, r: &StepRecord) {
        for (_, e) in r.outputs.events.iter() {
            match e {
                Event::BatteryDetected { .. } => self.detected += 1,
                Event::BatteryWarning { .. } => self.warnings += 1,
                Event::BatteryCritical { .. } => self.criticals += 1,
                Event::ArmRejected {
                    reason: RejectReason::BatteryLow,
                } => self.refused_low += 1,
                Event::ModeChanged { to, .. } => self.modes.push(to),
                _ => {}
            }
        }
    }
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test durations are small and positive"
)]
fn run_for(s: &mut Sim, seconds: f32, seen: &mut Seen) {
    for _ in 0..(seconds * 1000.0) as usize {
        let r = s.step();
        seen.add(&r);
    }
}

/// Arms on the ground after the estimate converged; AltHold up to `alt_m`.
fn althold_take_off(s: &mut Sim, alt_m: f32, seen: &mut Seen) {
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(s, 5.0, seen);
    s.send_command(Command::Arm);
    run_for(s, 0.3, seen);
    s.send_command(Command::SetMode(FlightMode::AltHold));
    run_for(s, 0.1, seen);
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold, "did not arm");
    s.set_rc(Some([MID, MID, 1900, MID]));
    let mut n = 0;
    while s.truth().altitude_m() < alt_m {
        let r = s.step();
        seen.add(&r);
        n += 1;
        assert!(n < 20_000, "did not reach {alt_m} m in 20 s");
    }
    s.set_rc(Some([MID, MID, MID, MID]));
    run_for(s, 2.0, seen);
}

fn set_charge(s: &mut Sim, charge: f32) {
    s.battery_mut().expect("no pack").set_charge(charge);
}

/// Runs until disarmed (at most `max_s`); the true horizontal position at
/// touchdown.
fn until_disarmed(s: &mut Sim, max_s: f32, seen: &mut Seen) -> [f32; 2] {
    let mut at = [s.truth().pos_ned_m.x, s.truth().pos_ned_m.y];
    let mut t = 0.0;
    while s.autopilot().mode() != FlightMode::Disarmed {
        let r = s.step();
        seen.add(&r);
        if r.impact_speed_mps.is_some() {
            at = [r.truth.pos_ned_m.x, r.truth.pos_ned_m.y];
        }
        t += 1e-3;
        assert!(
            t < max_s,
            "not disarmed in {max_s} s: {:?}",
            s.autopilot().mode()
        );
    }
    at
}

#[test]
fn without_a_battery_sample_the_vehicle_arms_and_nothing_about_the_battery_happens() {
    // No sensor, a pack-less divider on USB power (0 V), and a sensor
    // that never sends.
    let usb = Some(BatteryParams {
        cells: 0,
        ..BatteryParams::lipo_4s_5ah()
    });
    for (name, battery, silent) in [
        ("no sensor", None, false),
        ("USB power, 0 V", usb, false),
        ("silent sensor", pack(1.0), true),
    ] {
        let mut s = sim_with_battery(41, battery);
        s.set_battery_silent(silent);
        let mut seen = Seen::default();
        althold_take_off(&mut s, 3.0, &mut seen);
        run_for(&mut s, 10.0, &mut seen);
        assert_eq!(s.autopilot().mode(), FlightMode::AltHold, "{name}");
        assert_eq!(
            (
                seen.detected,
                seen.warnings,
                seen.criticals,
                seen.refused_low
            ),
            (0, 0, 0, 0),
            "{name}: {seen:?}"
        );
    }
}

#[test]
fn arming_is_refused_under_the_warning_level_and_allowed_on_a_charged_pack() {
    // 12 % charge: 3.47 V a cell at rest, under the 3.5 V warning level.
    let mut s = sim_with_battery(42, pack(0.12));
    let mut seen = Seen::default();
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    run_for(&mut s, 5.0, &mut seen);
    assert_eq!(seen.detected, 1);
    s.send_command(Command::Arm);
    run_for(&mut s, 0.1, &mut seen);
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
    assert_eq!(seen.refused_low, 1, "{seen:?}");
    // A charged pack (the filter needs a few seconds to follow).
    set_charge(&mut s, 1.0);
    run_for(&mut s, 5.0, &mut seen);
    s.send_command(Command::Arm);
    run_for(&mut s, 0.1, &mut seen);
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

#[test]
fn a_low_battery_in_flight_warns_once_and_the_flight_goes_on() {
    let mut s = sim_with_battery(43, pack(1.0));
    let mut seen = Seen::default();
    althold_take_off(&mut s, 3.0, &mut seen);
    // 20 %: 3.53 V a cell at rest, about 3.33 in the hover (warning 3.5,
    // critical 3.3).
    set_charge(&mut s, 0.2);
    run_for(&mut s, 20.0, &mut seen);
    assert_eq!((seen.warnings, seen.criticals), (1, 0), "{seen:?}");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

#[test]
fn a_critical_battery_in_flight_lands_where_it_is_and_disarms() {
    let mut s = sim_with_battery(44, pack(1.0));
    let mut seen = Seen::default();
    althold_take_off(&mut s, 5.0, &mut seen);
    // 5 %: about 3.0 V a cell in the hover.
    set_charge(&mut s, 0.05);
    let mut landed_in = None;
    let mut here = [0.0; 2];
    for k in 0..6000 {
        let r = s.step();
        seen.add(&r);
        if r.outputs.mode == FlightMode::Land {
            landed_in = Some(k);
            here = [r.truth.pos_ned_m.x, r.truth.pos_ned_m.y];
            break;
        }
    }
    let k = landed_in.expect("no landing");
    println!("critical battery: Land {k} ms after the charge dropped");
    assert!(
        (2000..4000).contains(&k),
        "Land after {k} ms (filter and 2 s confirm)"
    );
    assert_eq!(seen.criticals, 1);
    let at = until_disarmed(&mut s, 30.0, &mut seen);
    let d = libm::hypotf(at[0] - here[0], at[1] - here[1]);
    println!("critical battery: landed {d:.2} m from where Land started");
    assert!(d < 1.0, "landed {d:.2} m away");
    assert!(s.truth().altitude_m() < 0.05);
}

#[test]
fn a_throttle_punch_does_not_trigger_a_battery_level() {
    // Half charge: 3.75 V a cell at rest, 3.55 in the hover; a full
    // throttle punch sags it to about 3.0 V a cell for half a second.
    let mut s = sim_with_battery(45, pack(0.5));
    let mut seen = Seen::default();
    althold_take_off(&mut s, 5.0, &mut seen);
    s.send_command(Command::SetMode(FlightMode::Stabilize));
    s.set_rc(Some([MID, MID, 1639, MID]));
    run_for(&mut s, 2.0, &mut seen);
    let mut min_v: f32 = f32::MAX;
    s.set_rc(Some([MID, MID, 2000, MID]));
    for _ in 0..500 {
        let r = s.step();
        seen.add(&r);
        min_v = min_v.min(s.battery_mut().map_or(f32::MAX, |b| b.voltage_v()));
    }
    s.set_rc(Some([MID, MID, 1570, MID]));
    run_for(&mut s, 1.0, &mut seen);
    s.set_rc(Some([MID, MID, 1639, MID]));
    run_for(&mut s, 5.0, &mut seen);
    println!(
        "punch: pack down to {min_v:.2} V ({:.2} V a cell)",
        min_v / 4.0
    );
    assert!(
        min_v < 4.0 * 3.3,
        "the punch did not sag under critical: {min_v}"
    );
    assert_eq!((seen.warnings, seen.criticals), (0, 0), "{seen:?}");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

/// AltHold or PositionHold hover with the critical level reached under
/// `BAT_CRIT_ACT = act`; the modes entered after it.
fn critical_with_action(act: i32, mode: FlightMode) -> (Sim, Seen) {
    let mut s = sim_with_battery(46, pack(1.0));
    s.set_param(ParamId::from_name("BAT_CRIT_ACT"), ParamValue::I32(act));
    let mut seen = Seen::default();
    althold_take_off(&mut s, 5.0, &mut seen);
    if mode != FlightMode::AltHold {
        s.send_command(Command::SetMode(mode));
        run_for(&mut s, 1.0, &mut seen);
        assert_eq!(s.autopilot().mode(), mode);
    }
    seen.modes.clear();
    set_charge(&mut s, 0.05);
    run_for(&mut s, 5.0, &mut seen);
    assert_eq!(seen.criticals, 1, "{seen:?}");
    (s, seen)
}

#[test]
fn bat_crit_act_zero_only_warns() {
    let (s, seen) = critical_with_action(0, FlightMode::AltHold);
    assert!(seen.modes.is_empty(), "{seen:?}");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

#[test]
fn bat_crit_act_two_returns_home_when_it_can() {
    let (_, seen) = critical_with_action(2, FlightMode::PositionHold);
    assert_eq!(
        seen.modes.first(),
        Some(&FlightMode::ReturnToLaunch),
        "{seen:?}"
    );
}

#[test]
fn a_battery_landing_goes_on_when_rc_is_lost() {
    let (mut s, mut seen) = critical_with_action(1, FlightMode::AltHold);
    assert_eq!(s.autopilot().mode(), FlightMode::Land);
    s.set_rc(None);
    let _ = until_disarmed(&mut s, 30.0, &mut seen);
    // Land to Disarmed, no failsafe in between.
    assert_eq!(
        seen.modes,
        [FlightMode::Land, FlightMode::Disarmed],
        "{seen:?}"
    );
}

#[test]
fn a_critical_battery_during_an_rc_loss_return_lands_instead() {
    let mut s = sim_with_battery(47, pack(1.0));
    let mut seen = Seen::default();
    althold_take_off(&mut s, 5.0, &mut seen);
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    run_for(&mut s, 1.0, &mut seen);
    s.set_rc(None);
    // RC_TIMEOUT_T, then the 5 s hold, then Return.
    run_for(&mut s, 7.0, &mut seen);
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch, "{seen:?}");
    seen.modes.clear();
    set_charge(&mut s, 0.05);
    run_for(&mut s, 5.0, &mut seen);
    assert_eq!(seen.modes, [FlightMode::Land], "{seen:?}");
    let _ = until_disarmed(&mut s, 30.0, &mut seen);
}
