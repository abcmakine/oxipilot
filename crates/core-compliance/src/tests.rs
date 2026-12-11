// SPDX-License-Identifier: BSD-3-Clause
//! Compliance module behaviour.

use super::*;
use core_types::FenceAction;

fn fence(n: f32, e: f32, h: f32) -> FenceInput {
    FenceInput {
        home_set: true,
        horizontal_valid: true,
        vertical_valid: true,
        offset_ne_m: [n, e],
        height_m: h,
        plan: PlanDistance::NoZones,
    }
}

fn small() -> ComplianceConfig {
    ComplianceConfig {
        geofence: GeofenceConfig {
            enabled: true,
            max_radius_m: 50.0,
            max_alt_m: 30.0,
            margin_m: 5.0,
            action: FenceAction::Return,
        },
        remote_id_required: false,
        traffic_required: false,
        bench_profile: false,
    }
}

fn at(ms: u64) -> Timestamp {
    Timestamp::from_millis(ms)
}

#[test]
fn cylinder_classifies_inside_approaching_and_outside() {
    let g = small().geofence;
    assert_eq!(
        classify(&g, &fence(10.0, 0.0, 5.0)),
        GeofenceVerdict::Inside
    );
    assert_eq!(
        classify(&g, &fence(30.0, 41.0, 5.0)),
        GeofenceVerdict::Outside {
            zone: GeofenceConfig::ZONE_RADIUS
        }
    );
    assert!(matches!(
        classify(&g, &fence(0.0, 47.0, 5.0)),
        GeofenceVerdict::Approaching { zone: 0, margin_m } if (margin_m - 3.0).abs() < 1e-4
    ));
    assert_eq!(
        classify(&g, &fence(0.0, 0.0, 31.0)),
        GeofenceVerdict::Outside {
            zone: GeofenceConfig::ZONE_CEILING
        }
    );
}

#[test]
fn closest_boundary_is_reported_when_approaching() {
    let g = small().geofence;
    // 2 m under the ceiling, 4 m inside the radius: the ceiling is closer.
    assert!(matches!(
        classify(&g, &fence(46.0, 0.0, 28.0)),
        GeofenceVerdict::Approaching { zone: 1, .. }
    ));
}

#[test]
fn missing_home_or_position_is_unknown_not_inside() {
    let g = small().geofence;
    let mut f = fence(0.0, 0.0, 1.0);
    f.home_set = false;
    assert_eq!(classify(&g, &f), GeofenceVerdict::Unknown);
    let mut f = fence(0.0, 0.0, 1.0);
    f.horizontal_valid = false;
    assert_eq!(classify(&g, &f), GeofenceVerdict::Unknown);
    let f = fence(f32::NAN, 0.0, 1.0);
    assert_eq!(classify(&g, &f), GeofenceVerdict::Unknown);
}

#[test]
fn a_known_breach_wins_over_an_unknown_zone() {
    let g = small().geofence;
    let mut f = fence(0.0, 0.0, 40.0);
    f.horizontal_valid = false;
    assert!(classify(&g, &f).is_outside());
}

#[test]
fn disabled_fence_never_restricts() {
    let mut c = small();
    c.geofence.enabled = false;
    let m = Compliance::new(c);
    let f = fence(500.0, 0.0, 400.0);
    assert_eq!(classify(&c.geofence, &f), GeofenceVerdict::Inside);
    assert_eq!(m.limit_climb(&f, 3.0), 3.0);
    assert_eq!(m.limit_velocity_ne(&f, [5.0, 0.0], ACC, JERK), [5.0, 0.0]);
    assert_eq!(m.ceiling_m(), None);
}

#[test]
fn breach_and_restore_are_reported_once() {
    let mut m = Compliance::new(small());
    assert_eq!(
        m.evaluate(at(0), &fence(10.0, 0.0, 5.0), None).breached,
        None
    );
    let r = m.evaluate(at(1), &fence(51.0, 0.0, 5.0), None);
    assert_eq!(r.breached, Some(0));
    assert!(!r.verdict.allows_arm());
    assert_eq!(
        m.evaluate(at(2), &fence(52.0, 0.0, 5.0), None).breached,
        None
    );
    let r = m.evaluate(at(3), &fence(48.0, 0.0, 5.0), None);
    assert!(r.restored);
    assert!(!m.evaluate(at(4), &fence(40.0, 0.0, 5.0), None).restored);
}

#[test]
fn outward_speed_is_cut_near_the_radius_and_tangential_kept() {
    let m = Compliance::new(small());
    // 10 m from home: far inside, untouched.
    assert_eq!(
        m.limit_velocity_ne(&fence(10.0, 0.0, 5.0), [5.0, 2.0], ACC, JERK),
        [5.0, 2.0]
    );
    // 46 m out (stop line at 47.5 m): outward allowed 1.5 m/s, the speed
    // that stops in 1.5 m at 3 m/s^2 reached at 8 m/s^3.
    let v = m.limit_velocity_ne(&fence(46.0, 0.0, 5.0), [5.0, 2.0], ACC, JERK);
    assert!(
        (v[0] - 1.5).abs() < 1e-4 && (v[1] - 2.0).abs() < 1e-6,
        "{v:?}"
    );
    // Inward motion is never limited.
    assert_eq!(
        m.limit_velocity_ne(&fence(46.0, 0.0, 5.0), [-5.0, 0.0], ACC, JERK),
        [-5.0, 0.0]
    );
    // Beyond the stop line a hold (zero) becomes a push back in.
    let v = m.limit_velocity_ne(&fence(49.5, 0.0, 5.0), [0.0, 0.0], ACC, JERK);
    assert!(v[0] < -1.9, "{v:?}");
}

/// PX4's `MPC_ACC_HOR` and `MPC_JERK_MAX` defaults.
const ACC: f32 = 3.0;
const JERK: f32 = 8.0;

#[test]
fn the_allowed_speed_is_one_the_vehicle_can_stop_from_in_the_distance_left() {
    // 10 m/s needs 10^2 / (2 * 3) + 10 * 2 * 3 / 8 = 24.2 m.
    let v = max_speed_from_distance(JERK, ACC, 24.17, 0.0);
    assert!((v - 10.0).abs() < 0.01, "{v}");
    // Further away: faster; closer: slower; at the line: nothing.
    assert!(max_speed_from_distance(JERK, ACC, 40.0, 0.0) > 12.0);
    assert!(max_speed_from_distance(JERK, ACC, 5.0, 0.0) < 3.7);
    assert_eq!(max_speed_from_distance(JERK, ACC, 0.0, 0.0), 0.0);
    // Never below the speed wanted at the end.
    assert_eq!(max_speed_from_distance(JERK, ACC, 0.1, 2.0), 2.0);
}

#[test]
fn a_nonsense_braking_limit_allows_no_outward_speed_and_does_not_panic() {
    for (j, a) in [(0.0, ACC), (JERK, 0.0), (f32::NAN, ACC), (JERK, -1.0)] {
        assert_eq!(max_speed_from_distance(j, a, 10.0, 0.0), 0.0);
    }
    assert_eq!(max_speed_from_distance(JERK, ACC, f32::NAN, 0.0), 0.0);
    let m = Compliance::new(small());
    let v = m.limit_velocity_ne(&fence(30.0, 0.0, 5.0), [5.0, 0.0], f32::NAN, JERK);
    assert_eq!(v, [0.0, 0.0]);
}

#[test]
fn climb_is_capped_under_the_ceiling() {
    let m = Compliance::new(small());
    assert_eq!(m.limit_climb(&fence(0.0, 0.0, 5.0), 2.5), 2.5);
    assert!((m.limit_climb(&fence(0.0, 0.0, 26.5), 2.5) - 1.0).abs() < 1e-4);
    assert!(m.limit_climb(&fence(0.0, 0.0, 29.0), 0.0) < 0.0);
    assert_eq!(m.limit_climb(&fence(0.0, 0.0, 29.0), -1.0), -1.5);
    assert_eq!(m.ceiling_m(), Some(25.0));
}

#[test]
fn limits_do_nothing_without_a_usable_estimate() {
    let m = Compliance::new(small());
    let mut f = fence(49.0, 0.0, 29.0);
    f.vertical_valid = false;
    f.horizontal_valid = false;
    assert_eq!(m.limit_climb(&f, 2.0), 2.0);
    assert_eq!(m.limit_velocity_ne(&f, [3.0, 0.0], ACC, JERK), [3.0, 0.0]);
}

#[test]
fn the_ceiling_works_without_home_or_a_horizontal_position() {
    // ADR-0035 amendment: armed without a position, the height above the
    // arming point still has a ceiling.
    let mut f = fence(0.0, 0.0, 31.0);
    f.home_set = false;
    f.horizontal_valid = false;
    let g = small().geofence;
    assert_eq!(
        classify(&g, &f),
        GeofenceVerdict::Outside {
            zone: GeofenceConfig::ZONE_CEILING
        }
    );
    // Under it the radius is still unknown: not a permission.
    f.height_m = 10.0;
    assert_eq!(classify(&g, &f), GeofenceVerdict::Unknown);
    let m = Compliance::new(small());
    f.height_m = 26.5;
    assert!((m.limit_climb(&f, 2.5) - 1.0).abs() < 1e-4);
}

#[test]
fn a_breach_is_kept_while_the_position_is_unknown() {
    // PX4 and ArduPilot keep their last result: a dropout outside neither
    // restores nor breaches again.
    let mut m = Compliance::new(small());
    assert_eq!(
        m.evaluate(at(0), &fence(51.0, 0.0, 5.0), None).breached,
        Some(0)
    );
    let mut lost = fence(f32::NAN, 0.0, 5.0);
    lost.horizontal_valid = false;
    for k in 1..5 {
        let r = m.evaluate(at(k), &lost, None);
        assert!(r.verdict.geofence.is_outside(), "held at {k}");
        assert!(!r.restored && r.breached.is_none());
    }
    // Back, still outside: no second breach.
    let r = m.evaluate(at(5), &fence(52.0, 0.0, 5.0), None);
    assert!(r.breached.is_none() && !r.restored);
    // Flickering again, then back inside: restored once.
    assert!(m.evaluate(at(6), &lost, None).verdict.geofence.is_outside());
    let r = m.evaluate(at(7), &fence(45.0, 0.0, 5.0), None);
    assert!(r.restored);
    assert!(r.breached.is_none());
}

#[test]
fn a_breach_ends_when_its_own_zone_is_inside_again() {
    // A ceiling breach with no home: restored under the ceiling even
    // though the radius is never known.
    let mut m = Compliance::new(small());
    let mut f = fence(0.0, 0.0, 31.0);
    f.home_set = false;
    f.horizontal_valid = false;
    assert_eq!(m.evaluate(at(0), &f, None).breached, Some(1));
    f.vertical_valid = false;
    assert!(m.evaluate(at(1), &f, None).verdict.geofence.is_outside());
    f.vertical_valid = true;
    f.height_m = 20.0;
    let r = m.evaluate(at(2), &f, None);
    assert!(r.restored);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Unknown);
}

#[test]
fn going_20_m_further_out_than_the_breach_escalates_and_again_20_m_on() {
    // ArduPilot's backup fence: 20 m beyond where the breach was found.
    let mut m = Compliance::new(small());
    assert_eq!(
        m.evaluate(at(0), &fence(51.0, 0.0, 5.0), None).breached,
        Some(0)
    );
    for (k, d) in [60.0, 70.0, 70.9].into_iter().enumerate() {
        let r = m.evaluate(at(1 + k as u64), &fence(d, 0.0, 5.0), None);
        assert!(r.escalated.is_none(), "{d} m is within the backup");
    }
    let r = m.evaluate(at(10), &fence(71.2, 0.0, 5.0), None);
    assert_eq!(r.escalated, Some(0));
    assert!(r.breached.is_none() && r.verdict.geofence.is_outside());
    // The next backup is 20 m beyond that crossing.
    let r = m.evaluate(at(11), &fence(85.0, 0.0, 5.0), None);
    assert!(r.escalated.is_none());
    let r = m.evaluate(at(12), &fence(91.5, 0.0, 5.0), None);
    assert_eq!(r.escalated, Some(0));
}

#[test]
fn the_backup_fence_works_for_the_ceiling_and_a_dropout_does_not_cross_it() {
    let mut m = Compliance::new(small());
    assert_eq!(
        m.evaluate(at(0), &fence(0.0, 0.0, 31.0), None).breached,
        Some(1)
    );
    let mut lost = fence(0.0, 0.0, 80.0);
    lost.vertical_valid = false;
    assert!(m.evaluate(at(1), &lost, None).escalated.is_none());
    assert_eq!(
        m.evaluate(at(2), &fence(0.0, 0.0, 51.5), None).escalated,
        Some(1)
    );
}

#[test]
fn a_restore_clears_the_backup_and_a_new_breach_sets_its_own() {
    let mut m = Compliance::new(small());
    let _ = m.evaluate(at(0), &fence(51.0, 0.0, 5.0), None);
    assert!(m.evaluate(at(1), &fence(40.0, 0.0, 5.0), None).restored);
    assert_eq!(
        m.evaluate(at(2), &fence(60.0, 0.0, 5.0), None).breached,
        Some(0)
    );
    // The new backup is 20 m beyond 60 m, not beyond 51 m.
    assert!(
        m.evaluate(at(3), &fence(75.0, 0.0, 5.0), None)
            .escalated
            .is_none()
    );
    assert_eq!(
        m.evaluate(at(4), &fence(80.5, 0.0, 5.0), None).escalated,
        Some(0)
    );
}

#[test]
fn the_disarm_forgets_a_held_breach() {
    let mut m = Compliance::new(small());
    let _ = m.evaluate(at(0), &fence(51.0, 0.0, 5.0), None);
    m.clear_breach();
    let mut lost = fence(0.0, 0.0, 0.0);
    lost.horizontal_valid = false;
    let r = m.evaluate(at(1), &lost, None);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Unknown);
    assert!(r.verdict.allows_arm());
}

#[test]
fn the_nudge_cut_removes_only_the_outward_part() {
    let m = Compliance::new(small());
    let f = fence(40.0, 0.0, 5.0);
    // Outward and sideways: sideways kept.
    assert_eq!(m.limit_outward_ne(&f, [2.0, 3.0]), [0.0, 3.0]);
    // Inward is kept, far inside too.
    assert_eq!(m.limit_outward_ne(&f, [-2.0, 1.0]), [-2.0, 1.0]);
    assert_eq!(
        m.limit_outward_ne(&fence(5.0, 0.0, 0.0), [2.0, 0.0]),
        [0.0, 0.0]
    );
    // Across the way home only.
    assert_eq!(m.sideways_only_ne(&f, [-2.0, 1.0]), [0.0, 1.0]);
    // No direction known: unchanged.
    let mut lost = f;
    lost.horizontal_valid = false;
    assert_eq!(m.limit_outward_ne(&lost, [2.0, 3.0]), [2.0, 3.0]);
}

#[test]
fn required_remote_id_must_report_before_arming() {
    let mut c = small();
    c.remote_id_required = true;
    let mut m = Compliance::new(c);
    let f = fence(0.0, 0.0, 0.0);
    let r = m.evaluate(at(0), &f, None);
    assert_eq!(r.verdict.remote_id, RemoteIdStatus::Pending);
    assert!(!r.verdict.allows_arm());
    let r = m.evaluate(at(10), &f, Some(RemoteIdReport { healthy: true }));
    assert_eq!(r.verdict.remote_id, RemoteIdStatus::Broadcasting);
    assert!(r.verdict.allows_arm());
}

#[test]
fn silent_or_failing_transmitter_fails_once() {
    let mut c = small();
    c.remote_id_required = true;
    let mut m = Compliance::new(c);
    let f = fence(0.0, 0.0, 0.0);
    let _ = m.evaluate(at(0), &f, Some(RemoteIdReport { healthy: true }));
    assert!(!m.evaluate(at(2999), &f, None).remote_id_failed);
    let r = m.evaluate(at(3000), &f, None);
    assert!(r.remote_id_failed);
    assert_eq!(r.verdict.remote_id, RemoteIdStatus::Failed);
    assert!(!m.evaluate(at(3001), &f, None).remote_id_failed);
    // Recovers on a healthy report, fails again on an explicit error.
    let _ = m.evaluate(at(4000), &f, Some(RemoteIdReport { healthy: true }));
    assert!(
        m.evaluate(at(4001), &f, Some(RemoteIdReport { healthy: false }))
            .remote_id_failed
    );
}

#[test]
fn pending_transmitter_does_not_time_out_into_failed() {
    let mut c = small();
    c.remote_id_required = true;
    let mut m = Compliance::new(c);
    let r = m.evaluate(at(60_000), &fence(0.0, 0.0, 0.0), None);
    assert_eq!(r.verdict.remote_id, RemoteIdStatus::Pending);
    assert!(!r.remote_id_failed);
}

#[test]
fn verdict_reports_the_ceiling_and_traffic_requirement() {
    let mut c = small();
    c.traffic_required = true;
    let mut m = Compliance::new(c);
    let v = m.evaluate(at(0), &fence(0.0, 0.0, 0.0), None).verdict;
    assert_eq!(v.max_alt_m, Some(30.0));
    assert_eq!(v.traffic_service, TrafficServiceStatus::Disconnected);
    assert_eq!(v.t, at(0));
}

fn plan_at(zone: u8, judged_m: f32, now_m: f32) -> FenceInput {
    FenceInput {
        plan: PlanDistance::Known {
            zone,
            judged_m,
            now_m,
        },
        ..fence(0.0, 0.0, 10.0)
    }
}

#[test]
fn a_plan_zone_breach_is_held_restored_and_backed_up_like_the_radius() {
    let mut c = Compliance::new(small());
    let z = ZONE_PLAN_FIRST + 4;
    let r = c.evaluate(at(0), &plan_at(z, 3.0, 3.0), None);
    assert_eq!(
        r.verdict.geofence,
        GeofenceVerdict::Approaching {
            margin_m: 3.0,
            zone: z
        }
    );
    // Predicted out, still inside: the breach is declared now.
    let r = c.evaluate(at(1), &plan_at(z, -2.0, 1.0), None);
    assert_eq!(r.breached, Some(z));
    // The measure is lost: the breach stands.
    let lost = FenceInput {
        plan: PlanDistance::Unknown,
        ..fence(0.0, 0.0, 10.0)
    };
    let r = c.evaluate(at(2), &lost, None);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Outside { zone: z });
    assert!(!r.restored);
    // The backup fence counts from where it is: 20 m beyond the breach
    // point (inside, so from the boundary).
    let r = c.evaluate(at(3), &plan_at(z, -19.0, -19.0), None);
    assert_eq!(r.escalated, None);
    let r = c.evaluate(at(4), &plan_at(z, -21.0, -21.0), None);
    assert_eq!(r.escalated, Some(z));
    // Back in, but not a buffer (5 m) in: the breach stands.
    let r = c.evaluate(at(5), &plan_at(z, 2.0, 2.0), None);
    assert!(!r.restored);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Outside { zone: z });
    let r = c.evaluate(at(6), &plan_at(z, 6.0, 6.0), None);
    assert!(r.restored);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Inside);
}

#[test]
fn a_ceiling_breach_ending_does_not_end_a_plan_breach_that_cannot_be_checked() {
    let mut c = Compliance::new(small());
    let z = ZONE_PLAN_FIRST + 2;
    let r = c.evaluate(at(0), &plan_at(z, -2.0, -2.0), None);
    assert_eq!(r.breached, Some(z));
    // Above the ceiling too: the ceiling is reported.
    let up = FenceInput {
        height_m: 35.0,
        ..plan_at(z, -3.0, -3.0)
    };
    let r = c.evaluate(at(1), &up, None);
    assert!(r.verdict.geofence.is_outside());
    // The plan distance is lost and the vehicle comes back under the
    // ceiling: the plan breach still stands.
    let lost = FenceInput {
        plan: PlanDistance::Unknown,
        ..fence(0.0, 0.0, 10.0)
    };
    let r = c.evaluate(at(2), &lost, None);
    assert!(!r.restored);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Outside { zone: z });
    // Measured inside (a buffer in) again: restored.
    let r = c.evaluate(at(3), &plan_at(z, 6.0, 6.0), None);
    assert!(r.restored);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Inside);
}

#[test]
fn unmeasured_plan_zones_are_unknown_and_no_zones_change_nothing() {
    let mut c = Compliance::new(small());
    let r = c.evaluate(at(0), &fence(0.0, 0.0, 10.0), None);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Inside);
    let unknown = FenceInput {
        plan: PlanDistance::Unknown,
        ..fence(0.0, 0.0, 10.0)
    };
    let r = c.evaluate(at(1), &unknown, None);
    assert_eq!(r.verdict.geofence, GeofenceVerdict::Unknown);
    assert!(r.verdict.allows_arm(), "unknown is not a refusal to arm");
    let r = c.evaluate(at(2), &plan_at(ZONE_PLAN_FIRST, -1.0, -1.0), None);
    assert!(
        !r.verdict.allows_arm(),
        "outside a plan zone refuses arming"
    );
}

#[test]
fn the_stop_distance_is_the_inverse_of_the_approach_speed() {
    for d in [0.5_f32, 3.0, 20.0, 80.0] {
        let v = max_speed_from_distance(8.0, 3.0, d, 0.0);
        assert!((stop_distance_m(8.0, 3.0, v) - d).abs() < 1e-3 * d.max(1.0));
    }
    assert_eq!(stop_distance_m(0.0, 3.0, 5.0), 0.0);
    assert_eq!(stop_distance_m(8.0, 3.0, f32::NAN), 0.0);
}

#[test]
fn a_remote_id_loss_after_a_re_anchored_clock_is_not_hidden() {
    let mut c = Compliance::new(ComplianceConfig {
        remote_id_required: true,
        ..small()
    });
    let ok = Some(RemoteIdReport { healthy: true });
    // The last good report came in a step stamped 100 s ahead.
    let _ = c.evaluate(at(100_000), &fence(0.0, 0.0, 5.0), ok);
    // The caller's clock is re-anchored at 1 s; the transmitter is quiet.
    c.reanchor(at(1000));
    let mut failed_at = None;
    for ms in (1000..10_000).step_by(100) {
        if c.evaluate(at(ms), &fence(0.0, 0.0, 5.0), None)
            .remote_id_failed
        {
            failed_at = Some(ms);
            break;
        }
    }
    assert!(failed_at.is_some_and(|ms| ms < 5000), "{failed_at:?}");
}
