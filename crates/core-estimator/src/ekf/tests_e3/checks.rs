// SPDX-License-Identifier: BSD-3-Clause
//! The GNSS quality checks: ten seconds of strict passes, a failure starts
//! them again, the relaxed checks in flight, the drift checks.

use super::*;

#[test]
fn a_receiver_is_used_only_after_ten_seconds_of_passing_the_strict_checks() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let mut first_pass = None;
    for k in 1..=150u64 {
        let t = k * 100_000;
        if c.run(&cfg, &good(t), GROUND) && first_pass.is_none() {
            first_pass = Some(t);
        }
    }
    // The first sample counts as a failure; 10 s later it passes.
    let t = first_pass.expect("passes");
    assert!((10_100_000..=10_300_000).contains(&t), "{t}");
}

#[test]
fn a_strict_failure_starts_the_ten_seconds_again() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let mut t = 0;
    let mut run = |c: &mut GnssChecks, g: &dyn Fn(u64) -> GnssInput, s: f32| {
        let mut last = false;
        for _ in 0..ms(s) / 100 {
            t += 100_000;
            last = c.run(&cfg, &g(t), GROUND);
        }
        last
    };
    assert!(!run(&mut c, &good, 8.0));
    let few = |t| GnssInput {
        nsats: 4,
        ..good(t)
    };
    assert!(!run(&mut c, &few, 0.5));
    assert_eq!(c.strict_failures(&cfg) & CHECK_NSATS, CHECK_NSATS);
    assert!(!run(&mut c, &good, 9.5), "the timer restarted");
    assert!(run(&mut c, &good, 1.0));
}

#[test]
fn in_flight_a_strict_failure_falls_back_to_the_relaxed_checks() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let mut t = 0;
    for _ in 0..120 {
        t += 100_000;
        let _ = c.run(&cfg, &good(t), GROUND);
    }
    assert!(c.passed);
    // In flight the accuracy degrades to 8 m: strict fails, relaxed passes.
    let poor = |t| GnssInput {
        hacc_m: 8.0,
        ..good(t)
    };
    t += 100_000;
    assert!(c.run(&cfg, &poor(t), FLYING), "relaxed passes");
    assert!(!c.strict);
    assert_eq!(c.strict_failures(&cfg) & CHECK_EPH, CHECK_EPH);
    // Beyond the relaxed limit (50 m) it fails, and passes again only
    // after a tenth of the required time (1 s).
    let bad = |t| GnssInput {
        hacc_m: 60.0,
        ..good(t)
    };
    t += 100_000;
    assert!(!c.run(&cfg, &bad(t), FLYING));
    t += 100_000;
    assert!(
        !c.run(&cfg, &poor(t), FLYING),
        "1 s of relaxed passing first"
    );
    for _ in 0..11 {
        t += 100_000;
        let _ = c.run(&cfg, &poor(t), FLYING);
    }
    assert!(c.passed);
    // Landed and disarmed, the strict set decides again.
    t += 100_000;
    assert!(!c.run(&cfg, &poor(t), GROUND));
}

#[test]
fn a_drifting_position_at_rest_fails_and_flying_clears_the_drift_checks() {
    let cfg = CheckConfig::PX4;
    let mut c = GnssChecks::new();
    let o = LocalOrigin::new(LAT0, LON0, ALT0_MM);
    // 0.5 m/s north while at rest on the ground.
    for k in 1..=200u64 {
        let t = k * 100_000;
        #[allow(clippy::cast_precision_loss, reason = "small")]
        let n = 0.5 * t as f32 * 1e-6;
        #[allow(clippy::cast_possible_truncation, reason = "small")]
        let g = GnssInput {
            lat_1e7: LAT0 + libm::roundf(n / o.m_per_lat) as i32,
            ..good(t)
        };
        let _ = c.run(&cfg, &g, GROUND);
    }
    assert!(!c.passed);
    assert_eq!(c.strict_failures(&cfg) & CHECK_HDRIFT, CHECK_HDRIFT);
    assert!(c.hdrift_mps > 0.1, "{}", c.hdrift_mps);
    let _ = c.run(&cfg, &good(20_100_000), FLYING);
    assert_eq!(c.strict_failures(&cfg) & CHECK_HDRIFT, 0);
    // A disabled check does not count.
    let cfg2 = CheckConfig {
        check_mask: CheckConfig::PX4.check_mask & !CHECK_NSATS,
        ..CheckConfig::PX4
    };
    let mut c = GnssChecks::new();
    let mut passed = false;
    for k in 1..=120u64 {
        let g = GnssInput {
            nsats: 3,
            ..good(k * 100_000)
        };
        passed = c.run(&cfg2, &g, GROUND);
    }
    assert!(passed);
}
