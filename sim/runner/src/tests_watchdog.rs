// SPDX-License-Identifier: GPL-3.0-or-later
//! Virtual watchdog: a hung core is restarted, and the restarted core
//! refuses to arm.

use super::*;
use core_types::{Event, FlightMode, RejectReason};

const MID: u16 = 1500;
const THROTTLE_LOW: u16 = 1000;

fn steps(s: &mut Sim, ms: u32) -> Vec<StepRecord> {
    (0..ms).map(|_| s.step()).collect()
}

fn armed_on_ground() -> Sim {
    let mut s = Sim::new(SimConfig {
        initial_alt_m: 0.0,
        ..SimConfig::default()
    });
    s.set_rc(Some([MID, MID, THROTTLE_LOW, MID]));
    steps(&mut s, 5000);
    s.send_command(Command::Arm);
    steps(&mut s, 300);
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "not armed");
    s
}

#[test]
fn a_hang_shorter_than_the_timeout_does_not_reset() {
    let mut s = armed_on_ground();
    s.hang_core(watchdog::WATCHDOG_TIMEOUT_US / 2);
    steps(&mut s, 100);
    assert_eq!(s.watchdog_resets(), 0);
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

#[test]
fn a_hung_core_is_restarted_disarmed_with_motors_stopped() {
    let mut s = armed_on_ground();
    s.hang_core(1_000_000);
    let after = steps(&mut s, 200);
    assert_eq!(s.watchdog_resets(), 1);
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
    let last = after.last().unwrap();
    assert!(last.outputs.actuators.motors.iter().all(|&m| m == 0.0));
}

#[test]
fn after_a_watchdog_reset_arming_is_refused() {
    let mut s = armed_on_ground();
    s.hang_core(1_000_000);
    steps(&mut s, 5000);
    s.send_command(Command::Arm);
    let r = s.step();
    assert!(r.outputs.events.iter().any(|(_, e)| matches!(
        e,
        Event::ArmRejected {
            reason: RejectReason::UnexpectedReset
        }
    )));
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}
