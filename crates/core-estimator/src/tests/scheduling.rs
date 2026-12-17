// SPDX-License-Identifier: BSD-3-Clause
//! One fusion per step: sources that arrive together wait their turn, are
//! served within a few steps, and do not starve the covariance prediction.

use super::*;

/// Waiting real measurements as a weight: a fix counts 2 (position, then
/// velocity), a barometer or magnetometer sample 1. One fusion lowers the
/// weight by exactly 1.
fn waiting_weight(est: &Estimator) -> i32 {
    let p = &est.pending;
    2 * i32::from(p.gnss_pos.is_some())
        + i32::from(p.gnss_vel.is_some())
        + i32::from(p.baro_m.is_some())
        + i32::from(p.mag.is_some())
}

#[test]
fn sources_that_arrive_together_fuse_one_per_step() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 400);
    assert!(est.is_initialized());
    let mut most_waiting = 0;
    for _ in 0..1000 {
        let k = sc.k;
        let before = if k.is_multiple_of(100) {
            2
        } else {
            2 * i32::from(est.pending.gnss_pos.is_some())
                + i32::from(est.pending.gnss_vel.is_some())
        } + i32::from(k.is_multiple_of(20) || est.pending.baro_m.is_some())
            + i32::from(k.is_multiple_of(10) || est.pending.mag.is_some());
        let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        let fused = before - waiting_weight(&est);
        assert!((0..=1).contains(&fused), "step {k}: {fused} fusions");
        most_waiting = most_waiting.max(waiting_weight(&est));
    }
    // Fix, barometer and magnetometer arrive together every 100 steps.
    assert!(most_waiting >= 3, "the sources never had to wait");
}

#[test]
fn a_waiting_source_is_served_within_a_few_steps() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 401);
    // Step 400 brought a fix, a barometer and a magnetometer sample. Up
    // to step 409 nothing new arrives: all of it must be fused by then
    // (four fusions, the pseudo-measurements' turn and a prediction).
    assert!(waiting_weight(&est) >= 3);
    sc.run(&mut est, 9);
    assert_eq!(waiting_weight(&est), 0);
}

#[test]
fn fusions_do_not_starve_the_covariance_prediction() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let cfg = cfg();
    let mut est = Estimator::new(cfg);
    sc.run(&mut est, 400);
    for _ in 0..2000 {
        let _ = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        assert!(est.cov_n < cfg.cov_every_n_imu * 2);
    }
}
