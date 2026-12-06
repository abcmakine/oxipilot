// SPDX-License-Identifier: BSD-3-Clause
//! Compliance profiles at the `step()` contract: a forced fence action
//! against the pilot, the profile without Remote ID, the bench profile's
//! texts and its limit.

extern crate std;

use super::tests::{cmd, rc_step, rc8, run_still, t};
use super::*;
use core_types::{ParamId, ParamValue};

#[test]
fn manual_cannot_override_a_forced_fence_action() {
    let mut a = Autopilot::new(Config::sitl());
    a.params
        .set(
            &core_types::ParamId::from_name("RC_MODE6"),
            core_types::ParamValue::I32(1),
            false,
        )
        .unwrap();
    let _ = run_still(&mut a, 0, 500, 0.0);
    let _ = rc_step(&mut a, 500, rc8(1000, 1000, 1000));
    let _ = rc_step(&mut a, 501, rc8(1000, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // Outside the fence in the air, the action in force.
    a.landed = false;
    a.fence_forced = true;
    let denied = |q: &EventQueue| {
        q.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::ComplianceDenied,
            }
        })
    };
    // The mode switch to Manual.
    let o = rc_step(&mut a, 502, rc8(1600, 2000, 2000));
    assert!(denied(&o.events));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // A ground station SetMode(Manual).
    let mut q = EventQueue::default();
    a.handle_command(
        t(503_000),
        &cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::Manual),
        ),
        &mut q,
    );
    assert!(denied(&q));
    assert_eq!(a.mode(), FlightMode::Stabilize);
    // In the SafetyOverride landing the fence forced: no operator mode.
    a.mode = FlightMode::SafetyOverride;
    for m in [
        FlightMode::Manual,
        FlightMode::Stabilize,
        FlightMode::AltHold,
        FlightMode::PositionHold,
    ] {
        let mut q = EventQueue::default();
        a.handle_command(
            t(504_000),
            &cmd(CommandSource::GroundStation, Command::SetMode(m)),
            &mut q,
        );
        assert!(denied(&q), "{m:?}");
        assert_eq!(a.mode(), FlightMode::SafetyOverride, "{m:?}");
    }
}

#[test]
fn flight_without_remote_id_is_the_regulated_profile_less_that_one_requirement() {
    let open = core_types::ComplianceConfig::without_remote_id();
    let strict = core_types::ComplianceConfig::regulated();
    assert!(strict.remote_id_required && !open.remote_id_required);
    assert!(!open.bench_profile, "no motor cap, no time limit");
    assert_eq!(
        core_types::ComplianceConfig {
            remote_id_required: true,
            ..open
        },
        strict
    );
    // The requirement is on unless somebody turned it off.
    assert_eq!(
        Params::DEFS[Params::DEFAULT
            .index_of(&ParamId::from_name("RID_REQUIRED"))
            .unwrap()]
        .param
        .default,
        ParamValue::Bool(true)
    );
    assert!(
        Params::DEFS[Params::DEFAULT
            .index_of(&ParamId::from_name("RID_REQUIRED"))
            .unwrap()]
        .param
        .disarmed_only
    );
}

#[test]
fn the_bench_profile_texts_name_the_cap_in_force() {
    // The cap is defined once (`BENCH_MOTOR_MAX`); the parameter's own
    // description is a literal and must follow it.
    assert_eq!(BENCH_MOTOR_MAX_PCT, 50);
    let doc = Params::DEFS[Params::DEFAULT
        .index_of(&ParamId::from_name("BENCH_PROFILE"))
        .unwrap()]
    .param
    .doc;
    assert!(doc.contains("50 %"), "{doc}");
    assert_eq!(BENCH_ARM_LIMIT.as_micros(), 60_000_000);
    assert!(doc.contains("60 s"), "{doc}");
}

#[test]
fn the_bench_limit_scales_so_motor_differences_stay_visible() {
    assert_eq!(bench_scale(0.0), 0.0);
    assert_eq!(bench_scale(IDLE_CMD), IDLE_CMD);
    assert!((bench_scale(1.0) - BENCH_MOTOR_MAX).abs() < 1e-6);
    // Two motors the controller wants apart stay apart (cutting at the cap
    // made both the cap).
    let (a, b) = (bench_scale(0.7), bench_scale(0.8));
    assert!(a < b && b <= BENCH_MOTOR_MAX, "{a} {b}");
    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(bench_scale(bad), 0.0, "{bad}");
    }
}
