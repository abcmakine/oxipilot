// SPDX-License-Identifier: BSD-3-Clause
//! A forced Return that does not work out (D7c, review item F2): it is
//! escalated to the forced landing, and a return or a climb that gains
//! nothing stalls and lands.

use super::*;

/// A forced Return 40 m north of home, in its cruise.
fn forced_return() -> Autopilot {
    let mut a = flying();
    a.fence_forced = true;
    a.nav.home_ne = Some([0.0, 0.0]);
    a.enter_return(t(3_000_000), &mut EventQueue::default());
    a.nav.rtl_phase = RtlPhase::Return;
    a
}

fn escalate(a: &mut Autopilot) -> EventQueue {
    let mut q = EventQueue::default();
    a.fence_step = StepResult {
        escalated: Some(0),
        ..StepResult::default()
    };
    a.supervise_fence(t(3_000_000), &mut q);
    q
}

#[test]
fn a_return_that_keeps_going_out_becomes_the_forced_landing_then_a_level_one() {
    let mut a = forced_return();
    let q = escalate(&mut a);
    assert!(q.iter().any(|(_, e)| e
        == Event::GeofenceEscalated {
            zone: 0,
            level: false
        }));
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(!a.fs_hold && a.brake_to_stop && !a.level_landing);
    assert!(a.fence_forced, "mode changes stay refused");
    // Still going out 20 m on: level, never a motor cut.
    let q = escalate(&mut a);
    assert!(q.iter().any(|(_, e)| e
        == Event::GeofenceEscalated {
            zone: 0,
            level: true
        }));
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(a.level_landing);
    // A later escalation keeps it so.
    let _ = escalate(&mut a);
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(a.level_landing);
}

#[test]
fn an_escalation_without_a_forced_action_or_on_the_ground_does_nothing() {
    let mut a = forced_return();
    a.fence_forced = false;
    let q = escalate(&mut a);
    assert_eq!(a.mode, FlightMode::ReturnToLaunch);
    assert!(q.iter().next().is_none());
    let mut a = forced_return();
    a.landed = true;
    let _ = escalate(&mut a);
    assert_eq!(a.mode, FlightMode::ReturnToLaunch);
}

#[test]
fn a_breach_found_during_a_landing_does_not_start_return() {
    // PX4: "if already landing, do not go into Return".
    let mut a = flying();
    a.nav.home_ne = Some([0.0, 0.0]);
    a.enter_failsafe(t(3_000_000), false, &mut EventQueue::default());
    let mut q = EventQueue::default();
    a.fence_step = StepResult {
        breached: Some(0),
        ..StepResult::default()
    };
    a.supervise_fence(t(3_000_000), &mut q);
    assert_eq!(a.mode, FlightMode::SafetyOverride);
    assert!(a.fence_forced);
}

#[test]
fn a_breach_after_the_pilot_left_the_battery_action_is_acted_on() {
    let breach = |a: &mut Autopilot| {
        a.fence_step = StepResult {
            breached: Some(0),
            ..StepResult::default()
        };
        a.supervise_fence(t(3_000_000), &mut EventQueue::default());
    };
    // The battery's Return in force: the fence does not replace it.
    let mut a = flying();
    a.nav.home_ne = Some([0.0, 0.0]);
    a.bat_forced = true;
    a.enter_return(t(3_000_000), &mut EventQueue::default());
    breach(&mut a);
    assert_eq!(a.mode, FlightMode::ReturnToLaunch);
    // The pilot took the vehicle back from the battery's action (still
    // Stabilize here): a later breach forces the fence's action.
    let mut a = flying();
    a.nav.home_ne = Some([0.0, 0.0]);
    a.bat_forced = true;
    breach(&mut a);
    assert!(a.fence_forced);
    assert_ne!(a.mode, FlightMode::Stabilize);
}

#[test]
fn a_return_that_gets_no_closer_for_20_seconds_stalls() {
    let mut a = forced_return();
    a.fence_forced = false;
    let mut k = 0u64;
    let mut stalled = false;
    // 30 m from home, not moving: the first check only takes the reference.
    while !stalled {
        k += 1;
        stalled = a
            .nav
            .return_stalled(t(3_000_000 + k * 1_000_000), 30.0, false);
        assert!(k <= 21, "no landing after {k} s");
    }
    assert_eq!(k, 21, "the reference, then 20 bad seconds");
}

#[test]
fn a_gusty_return_that_makes_progress_on_the_whole_does_not_stall() {
    let mut a = forced_return();
    let mut d = 60.0;
    for k in 1..=120u64 {
        // One second 2 m closer, the next 0.5 m further (a gust): 0.75 m/s
        // on the whole, above the fifth of the cruise speed.
        d += if k % 2 == 0 { -2.0 } else { 0.5 };
        assert!(
            !a.nav.return_stalled(t(3_000_000 + k * 1_000_000), d, false),
            "stalled at {k} s, {d} m"
        );
        if d < 2.0 {
            break;
        }
    }
}

#[test]
fn a_climb_that_gains_nothing_for_10_seconds_stalls_and_a_slow_one_does_not() {
    let mut a = forced_return();
    a.nav.rtl_phase = RtlPhase::Climb;
    let n = (1..=20u64)
        .position(|k| {
            a.nav
                .return_stalled(t(3_000_000 + k * 1_000_000), 3.0, true)
        })
        .map(|i| i + 1);
    assert_eq!(n, Some(11));
    let mut a = forced_return();
    a.nav.rtl_phase = RtlPhase::Climb;
    a.nav.restart_return_check(t(3_000_000));
    for k in 1..=40u64 {
        #[allow(clippy::cast_precision_loss, reason = "small counts")]
        let h = 3.0 + 0.3 * k as f32;
        assert!(!a.nav.return_stalled(t(3_000_000 + k * 1_000_000), h, true));
    }
}

#[test]
fn a_stalled_return_lands_where_it_is_and_a_forced_one_in_the_forced_landing() {
    for (climb, forced) in [(true, false), (false, false), (false, true)] {
        let mut a = forced_return();
        a.fence_forced = forced;
        let k = 3500;
        let _ = run(&mut a, 3001, k - 3001, true);
        a.landed = false;
        a.fence_forced = forced;
        a.mode = FlightMode::ReturnToLaunch;
        a.nav.rtl_phase = if climb {
            RtlPhase::Climb
        } else {
            RtlPhase::Return
        };
        a.nav.rtl_bad_s = if climb {
            RTL_CLIMB_STALL_S
        } else {
            RTL_PROGRESS_STALL_S
        };
        // The last check saw it higher (or closer): this one is bad too.
        a.nav.rtl_check_ref = if climb { 100.0 } else { 0.0 };
        a.nav.rtl_check_t = Timestamp::ZERO;
        let mut q = EventQueue::default();
        a.supervise_return(t(k * 1000), &mut q);
        assert!(
            q.iter()
                .any(|(_, e)| e == Event::ReturnStalled { climbing: climb })
        );
        if forced {
            assert_eq!(a.mode, FlightMode::SafetyOverride);
            assert!(a.brake_to_stop && !a.level_landing && a.fence_forced);
        } else {
            assert_eq!(a.mode, FlightMode::Land, "climbing {climb}");
        }
    }
}
