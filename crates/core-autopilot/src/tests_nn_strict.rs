// SPDX-License-Identifier: BSD-3-Clause
//! `NN_STRICT`'s arm refusal (ADR-0054 section 7) at the `step()`
//! contract: one test per refusal, and the hobby profile, a port in
//! shadow and the door off never refuse.

use super::*;
use crate::nn::{NnPlatform, NnRunner};
use crate::tests_nn::{HASH, rc8, result, set, step};
use core_types::nn::NnPort;

/// The runner of an image whose model is `HASH`.
const RUNNER: NnPlatform = NnPlatform {
    runner: Some(NnRunner {
        #[allow(clippy::cast_sign_loss)]
        hash: HASH as u32,
        macs: 64,
        inputs: 6,
    }),
    step_macs_per_ms: 500,
};

/// A SITL autopilot after 3001 still steps, disarmed and otherwise ready
/// to arm, the door on, the hover port in `mode` with `HASH` and
/// `NN_STRICT` `strict`; the hover port is fed a result every step while
/// `fed`.
fn ready(strict: i32, mode: i32, fed: bool) -> Autopilot {
    let mut a = Autopilot::new(Config::sitl());
    set(&mut a, "NN_ENABLE", 1);
    set(&mut a, "NN_STRICT", strict);
    set(&mut a, "NN_HOVER_MODE", mode);
    set(&mut a, "NN_HOVER_HASH", HASH);
    feed(&mut a, 0, 3001, fed);
    a
}

/// Steps `from..to`, disarmed, a hover result each step while `fed`.
fn feed(a: &mut Autopilot, from: u64, to: u64, fed: bool) {
    for k in from..to {
        let r = fed.then(|| hover(a));
        step(a, k, rc8(1000, 1000), r);
    }
}

fn hover(a: &Autopilot) -> core_types::nn::NnResult {
    let mut r = result(a, NnPort::HoverThrust, 0.01);
    r.len = crate::nn::port_len(NnPort::HoverThrust);
    r
}

fn now(a: &Autopilot) -> Timestamp {
    Timestamp::from_micros(a.step_count() * 1000)
}

/// The arm switch at step `k`: the reason it was refused, if it was.
fn arm(a: &mut Autopilot, k: u64, fed: bool) -> Option<RejectReason> {
    let r = fed.then(|| hover(a));
    let o = step(a, k, rc8(1000, 2000), r);
    let refused = o.events.iter().find_map(|(_, e)| match e {
        Event::ArmRejected { reason } => Some(reason),
        _ => None,
    });
    assert_eq!(refused.is_none(), a.mode().allows_armed());
    refused
}

#[test]
fn nn_strict_0_never_refuses() {
    // Every condition the strict profile refuses for, at once: an active
    // port with no result, a runner of another model, a monitor that
    // watches nothing.
    let mut a = ready(0, 2, false);
    a.set_nn_platform(NnPlatform {
        step_macs_per_ms: 1,
        ..RUNNER
    });
    set(&mut a, "NN_RUN_PORT", NnPort::HoverThrust as i32);
    set(&mut a, "NN_HOVER_HASH", 1);
    set(&mut a, "NN_MON_MODE", 2);
    feed(&mut a, 3001, 3002, false);
    assert!(a.nn_off(NnPort::HoverThrust).is_some());
    assert_eq!(a.arm_refusal(now(&a)), None);
    assert_eq!(arm(&mut a, 3002, false), None);
}

#[test]
fn the_door_off_never_refuses_under_nn_strict_1() {
    let mut a = ready(1, 2, false);
    set(&mut a, "NN_ENABLE", 0);
    feed(&mut a, 3001, 3002, false);
    assert_eq!(arm(&mut a, 3002, false), None);
}

#[test]
fn an_active_port_without_a_result_refuses_arming() {
    let mut a = ready(1, 2, false);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnNoSource));
    assert_eq!(arm(&mut a, 3001, false), Some(RejectReason::NnNoSource));
}

#[test]
fn an_active_port_fed_by_its_model_arms() {
    let mut a = ready(1, 2, true);
    assert_eq!(a.arm_refusal(now(&a)), None);
    assert_eq!(arm(&mut a, 3001, true), None);
}

#[test]
fn a_silent_source_refuses_again_after_its_maximum_age() {
    let mut a = ready(1, 2, true);
    // The hover port keeps a result 200 steps.
    feed(&mut a, 3001, 3151, false);
    assert_eq!(a.arm_refusal(now(&a)), None);
    feed(&mut a, 3151, 3301, false);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnNoSource));
}

#[test]
fn another_models_result_refuses_arming() {
    let mut a = ready(1, 2, true);
    let mut r = hover(&a);
    r.model_hash ^= 1;
    step(&mut a, 3001, rc8(1000, 1000), Some(r));
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnModelMismatch));
    assert_eq!(
        arm(&mut a, 3002, false),
        Some(RejectReason::NnModelMismatch)
    );
    // Its own model's result clears it.
    feed(&mut a, 3003, 3004, true);
    assert_eq!(a.arm_refusal(now(&a)), None);
}

#[test]
fn a_runner_of_another_model_refuses_arming() {
    let mut a = ready(1, 2, true);
    a.set_nn_platform(RUNNER);
    set(&mut a, "NN_RUN_PORT", NnPort::HoverThrust as i32);
    set(&mut a, "NN_HOVER_HASH", HASH ^ 1);
    feed(&mut a, 3001, 3002, false);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnModelMismatch));
}

#[test]
fn a_runner_over_the_budget_or_too_slow_refuses_arming() {
    let mut a = ready(1, 2, true);
    a.set_nn_platform(RUNNER);
    set(&mut a, "NN_RUN_PORT", NnPort::HoverThrust as i32);
    set(&mut a, "NN_RUN_HZ", 1000);
    set(&mut a, "NN_DUTY_MAX", 10);
    feed(&mut a, 3001, 3002, true);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnBudget));
    // The rate feedforward fed at 50 Hz is too slow for its 2 steps.
    let mut a = ready(1, 0, false);
    a.set_nn_platform(RUNNER);
    set(&mut a, "NN_RATE_FF_MODE", 2);
    set(&mut a, "NN_RATE_FF_HASH", HASH);
    set(&mut a, "NN_RUN_PORT", NnPort::RateFeedforward as i32);
    feed(&mut a, 3001, 3002, false);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnBudget));
}

#[test]
fn a_port_its_source_does_not_feed_refuses_arming() {
    // The runner runs for the monitor (NN_RUN_PORT 0, the default).
    let mut a = ready(1, 2, true);
    a.set_nn_platform(RUNNER);
    feed(&mut a, 3001, 3002, true);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnNoSource));
}

#[test]
fn an_active_monitor_that_watches_nothing_refuses_arming() {
    let mut a = ready(1, 0, false);
    set(&mut a, "NN_MON_MODE", 2);
    feed(&mut a, 3001, 3002, false);
    assert_eq!(a.arm_refusal(now(&a)), Some(RejectReason::NnNoSource));
}

#[test]
fn a_shadow_port_never_refuses() {
    let mut a = ready(1, 1, false);
    a.set_nn_platform(RUNNER);
    set(&mut a, "NN_HOVER_HASH", HASH ^ 1);
    feed(&mut a, 3001, 3002, false);
    assert_eq!(arm(&mut a, 3002, false), None);
}
