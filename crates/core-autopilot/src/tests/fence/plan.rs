// SPDX-License-Identifier: BSD-3-Clause
//! A fence plan at arming and on the ground: an exclusion zone refuses
//! arming with its reason, and a breach first seen on the ground is acted
//! on at take-off (a warn-only fence is not).

use super::*;

/// A fence item `n` m north of the test fix (`step_with`'s position).
fn fence_item(shape: core_types::FenceShape, n_m: f32) -> core_types::FenceItem {
    #[allow(clippy::cast_possible_truncation, reason = "test offsets")]
    let dlat = (n_m / 111_320.0 * 1e7) as i32;
    core_types::FenceItem {
        shape,
        lat_1e7: 399_334_000 + dlat,
        lon_1e7: 328_597_000,
    }
}

#[test]
fn arming_inside_an_exclusion_zone_of_the_fence_plan_is_refused_with_its_reason() {
    extern crate std;
    let mut a = ap(false);
    a.lend_fence_storage(std::boxed::Box::leak(std::boxed::Box::new(
        [core_compliance::FencePoint::EMPTY; 8],
    )));
    let _ = run(&mut a, 0, 3000, true);
    let exclusion = [fence_item(
        core_types::FenceShape::CircleExclusion { radius_m: 15.0 },
        0.0,
    )];
    let _ = a.step(
        t(3_000_000),
        &Inputs {
            fence: Some(&exclusion),
            ..Inputs::empty()
        },
    );
    let o = run(&mut a, 3001, 200, true);
    assert_eq!(
        o.compliance.geofence,
        core_types::GeofenceVerdict::Outside {
            zone: core_compliance::ZONE_PLAN_FIRST
        }
    );
    let o = step(&mut a, 3201, true, &[gcs(Command::Arm)]);
    assert!(events(&o).any(|e| e
        == Event::ArmRejected {
            reason: RejectReason::OutsideFence
        }));
    assert_eq!(o.mode, FlightMode::Disarmed);
    // A plan whose circle is 100 m away, as an exclusion: it arms.
    let away = [fence_item(
        core_types::FenceShape::CircleExclusion { radius_m: 15.0 },
        100.0,
    )];
    let _ = a.step(
        t(3_202_000),
        &Inputs {
            fence: Some(&away),
            ..Inputs::empty()
        },
    );
    let _ = run(&mut a, 3203, 200, true);
    let o = step(&mut a, 3403, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
}

/// Armed on the ground with a position, then a fence plan whose exclusion
/// circle covers the vehicle uploaded: the breach is seen while landed.
/// Returns the autopilot and the next step's index.
fn breached_on_the_ground(action: core_types::FenceAction) -> (Autopilot, u64) {
    extern crate std;
    let mut config = Config::sitl();
    config.compliance.geofence.action = action;
    let mut a = Autopilot::new(config);
    a.params
        .set(&ParamId::from_name("RC_NEED"), ParamValue::I32(0), false)
        .unwrap();
    a.lend_fence_storage(std::boxed::Box::leak(std::boxed::Box::new(
        [core_compliance::FencePoint::EMPTY; 8],
    )));
    let _ = run(&mut a, 0, 3000, true);
    let o = step(&mut a, 3000, true, &[gcs(Command::Arm)]);
    assert_eq!(o.mode, FlightMode::Stabilize);
    let exclusion = [fence_item(
        core_types::FenceShape::CircleExclusion { radius_m: 15.0 },
        0.0,
    )];
    let o = step_full(&mut a, 3001, true, true, 1000, Some(&exclusion), &[]);
    let mut breaches = events(&o)
        .filter(|e| matches!(e, Event::GeofenceBreach { .. }))
        .count();
    for k in 3002..3050 {
        let o = step(&mut a, k, true, &[]);
        breaches += events(&o)
            .filter(|e| matches!(e, Event::GeofenceBreach { .. }))
            .count();
        assert!(o.compliance.geofence.is_outside());
    }
    assert_eq!(breaches, 1, "the breach is an edge");
    // On the ground: the event only.
    assert!(a.landed);
    assert_eq!(a.mode, FlightMode::Stabilize);
    assert!(!a.fence_forced);
    (a, 3050)
}

#[test]
fn a_breach_first_seen_on_the_ground_is_acted_on_at_take_off() {
    let (mut a, k0) = breached_on_the_ground(core_types::FenceAction::Return);
    // Full throttle in Stabilize is a take-off: in the air, still outside,
    // the configured action is forced although no new breach edge comes.
    let mut mode = FlightMode::Stabilize;
    for k in k0..k0 + 50 {
        let o = step_full(&mut a, k, true, true, 2000, None, &[]);
        assert!(!events(&o).any(|e| matches!(e, Event::GeofenceBreach { .. })));
        mode = o.mode;
    }
    assert!(!a.landed, "it took off");
    assert!(a.fence_forced);
    // Return if it can, the forced landing if not.
    assert!(
        matches!(
            mode,
            FlightMode::ReturnToLaunch | FlightMode::SafetyOverride
        ),
        "{mode:?}"
    );
    // The pilot cannot leave the action while outside.
    let o = step_full(
        &mut a,
        k0 + 50,
        true,
        true,
        2000,
        None,
        &[gcs(Command::SetMode(FlightMode::Stabilize))],
    );
    assert!(events(&o).any(|e| e
        == Event::CommandRejected {
            reason: RejectReason::ComplianceDenied
        }));
}

#[test]
fn a_warn_only_fence_does_not_act_at_take_off_either() {
    let (mut a, k0) = breached_on_the_ground(core_types::FenceAction::Warn);
    for k in k0..k0 + 50 {
        let _ = step_full(&mut a, k, true, true, 2000, None, &[]);
    }
    assert!(!a.landed, "it took off");
    assert!(!a.fence_forced);
    assert_eq!(a.mode, FlightMode::Stabilize);
}
