// SPDX-License-Identifier: BSD-3-Clause
//! Convergence and health: biases converge, motion is tracked, invalid
//! data and a corrupt covariance are handled, GNSS refusal and its dead
//! reckoning, determinism and the global position conversion.

use super::*;

// -------------------------------------------------------- convergence, health

#[test]
fn bias_converges_and_covariance_stays_healthy_over_a_long_still_run() {
    let bg = Vec3::new(0.006, -0.004, 0.003);
    let ba = Vec3::new(0.05, -0.04, 0.08);
    let mut sc = Scenario::new(Quat::from_euler(0.02, 0.03, -0.7), bg, ba, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 60_000);
    assert!(est.is_initialized());
    let e = est.nav.bg - bg;
    assert!(e.max_abs() < 1e-3, "gyro bias error {e:?}");
    // While still, only the vertical accelerometer bias is observable (the horizontal component
    // cannot be told apart from tilt).
    assert!((est.nav.ba.z - ba.z).abs() < 0.03, "{:?}", est.nav.ba);
    assert!(heading_error(&est, &sc.truth) < 0.02);
    assert!(
        est.nav.p.max_abs() < 1.0 && est.nav.v.max_abs() < 0.2,
        "{:?} {:?} {}",
        est.nav.p,
        est.nav.v,
        est.baro_bias_m()
    );
    let p = est.covariance();
    assert_eq!(p.asymmetry(), 0.0, "covariance is not symmetric");
    assert!(
        p.cholesky().is_some(),
        "covariance is not positive definite"
    );
    let f = est.state(sc.t()).flags;
    assert!(f.supports_position_control() && f.heading_valid);
}

#[test]
fn tracks_constant_acceleration_motion() {
    let mut sc = Scenario::new(
        Quat::IDENTITY,
        Vec3::new(0.003, 0.0, -0.002),
        Vec3::ZERO,
        true,
    );
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // 1 m/s² acceleration to the north for 10 s and slow yaw rotation.
    for _ in 0..10_000 {
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, 0.2), Vec3::new(1.0, 0.0, 0.0));
    }
    assert!(
        (est.nav.v - sc.truth.v).max_abs() < 0.3,
        "{:?} vs {:?}",
        est.nav.v,
        sc.truth.v
    );
    assert!((est.nav.p - sc.truth.p).max_abs() < 1.5);
    assert!(heading_error(&est, &sc.truth) < 0.03);
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn nan_sample_does_not_enter_the_filter() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 1000);
    let once = est.nav;
    let t = Timestamp::from_micros(1_000_500);
    let imu = [ImuSample {
        t,
        id: SensorId(0),
        gyro_rps: Vec3::new(f32::NAN, 0.0, 0.0),
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let mag = [MagSample {
        t,
        id: SensorId(0),
        field_gauss: Vec3::new(f32::NAN, 0.0, 0.0),
    }];
    let baro = [BaroSample {
        t,
        id: SensorId(0),
        pressure_pa: f32::NAN,
        temp_c: 25.0,
    }];
    let mut fix = sc.gnss(t, Vec3::ZERO, Vec3::ZERO);
    fix.vel_ned_mps.x = f32::INFINITY;
    let gnss = [fix];
    let input = Inputs {
        imu: &imu,
        mag: &mag,
        baro: &baro,
        gnss: &gnss,
        ..Inputs::empty()
    };
    let rep = est.update(t, &input);
    assert!(!rep.diverged);
    assert_eq!(est.nav, once, "an invalid sample changed the state");
    assert!(est.state(t).is_finite());
}

#[test]
fn corrupt_covariance_reports_divergence_and_resets() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 1000);
    assert!(est.is_initialized());
    let _ = est.cov.set(IV, IP, f32::NAN);
    let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
    assert!(rep.diverged);
    assert!(!est.is_initialized(), "a diverging filter must be reset");
    let s = est.state(sc.t());
    assert!(s.is_finite());
    assert!(!s.flags.supports_attitude_control());
    // It starts again because it stays still.
    sc.run(&mut est, 500);
    assert!(est.is_initialized());
}

#[test]
fn position_resets_when_gnss_is_rejected_continuously() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // The GNSS solution suddenly jumps 1 km (e.g. spoofed signal or receiver fault).
    sc.gnss_offset = Vec3::new(1000.0, 0.0, 0.0);
    let mut divergences = 0;
    for _ in 0..6900 {
        divergences += u32::from(sc.step(&mut est, Vec3::ZERO, Vec3::ZERO).diverged);
    }
    assert_eq!(divergences, 0, "must not reset before 7 s have passed");
    assert!(est.nav.p.x.abs() < 5.0, "the gate must reject the jump");
    // ADR-0037: the velocity still fuses, so the position stays valid on
    // it (PX4) while the jump is refused.
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
    let mut delta = None;
    for _ in 0..300 {
        let before = est.nav.p;
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        divergences += u32::from(rep.diverged);
        if let Some(d) = rep.pos_reset_ned_m {
            // The reported delta is the jump itself (F3: the caller shifts
            // its setpoints by it), within the step's own prediction.
            let moved = est.nav.p - before;
            assert!((moved - d).max_abs() < 0.05, "{d:?} vs {moved:?}");
            delta = Some(d);
        }
    }
    assert_eq!(divergences, 1);
    assert!(
        delta.is_some_and(|d| (d.x - 1000.0).abs() < 5.0),
        "{delta:?}"
    );
    assert!((est.nav.p.x - 1000.0).abs() < 3.0);
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn a_2d_fix_reset_keeps_the_height_and_its_uncertainty() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    // The receiver drops to 2D and jumps 1 km north; its altitude field
    // (meaningless in 2D) is 50 m off.
    sc.gnss_2d = true;
    sc.gnss_offset = Vec3::new(1000.0, 0.0, -50.0);
    let mut reset = false;
    for _ in 0..7300 {
        let pz_before = est.covariance().get(IP + 2, IP + 2);
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        if rep.pos_reset_ned_m.is_some() {
            reset = true;
            let pz = est.covariance().get(IP + 2, IP + 2);
            let (Some(a), Some(b)) = (pz_before, pz) else {
                panic!("no covariance");
            };
            assert!((b - a).abs() <= 0.1 * a, "{a} -> {b}");
        }
    }
    assert!(reset, "the horizontal position was reset");
    assert!((est.nav.p.x - 1000.0).abs() < 3.0);
    assert!(est.nav.p.z.abs() < 1.0, "height kept: {}", est.nav.p.z);
    assert!(est.nav.v.z.abs() < 0.5);
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn a_refused_position_is_flown_on_the_fused_velocity_with_a_growing_uncertainty() {
    // ADR-0037 (PX4 EKF2): a GNSS jump the gate refuses while its velocity
    // still fuses keeps the position valid; its uncertainty grows honestly.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    let before = est.horizontal_pos_var();
    sc.gnss_offset = Vec3::new(15.0, 0.0, 0.0);
    for _ in 0..6000 {
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        assert!(!rep.diverged, "no reset within the reset time");
        let f = est.state(sc.t()).flags;
        assert!(f.horizontal_position_valid && f.horizontal_velocity_valid);
    }
    assert!(est.nav.p.x.abs() < 3.0, "the jump is not followed");
    assert!(
        est.horizontal_pos_var() > before,
        "{} vs {before}",
        est.horizontal_pos_var()
    );
}

#[test]
fn without_any_gnss_the_position_is_valid_for_the_dead_reckoning_time_only() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.gnss_off = true;
    // The last fix was at most 0.1 s before; 4.8 s later still valid.
    sc.run(&mut est, 4800);
    let f = est.state(sc.t()).flags;
    assert!(f.horizontal_position_valid && f.horizontal_velocity_valid);
    sc.run(&mut est, 400);
    let f = est.state(sc.t()).flags;
    assert!(!f.horizontal_position_valid && !f.horizontal_velocity_valid);
    // A fix that fuses again makes it valid at once.
    sc.gnss_off = false;
    sc.run(&mut est, 300);
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
}

#[test]
fn a_receiver_whose_position_and_velocity_are_both_refused_ends_the_dead_reckoning_in_a_second() {
    // Not silence: the estimate contradicts a receiver that keeps
    // reporting (a wrong heading), so it is not flown on for 5 s.
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.gnss_offset = Vec3::new(40.0, 0.0, 0.0);
    sc.gnss_vel_offset = Vec3::new(5.0, 0.0, 0.0);
    sc.run(&mut est, 800);
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
    sc.run(&mut est, 1000);
    let f = est.state(sc.t()).flags;
    assert!(!f.horizontal_position_valid && !f.horizontal_velocity_valid);
}

#[test]
fn the_position_uncertainty_check_has_hysteresis() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(est.state(sc.t()).flags.horizontal_position_valid);
    let set_sd = |est: &mut Estimator, sd: f32| {
        let _ = est.cov.set(IP, IP, 0.5 * sd * sd);
        let _ = est.cov.set(IP + 1, IP + 1, 0.5 * sd * sd);
    };
    // Steps without a fix (k is not a multiple of 100 here).
    let step = |sc: &mut Scenario, est: &mut Estimator| {
        while sc.k.is_multiple_of(100) {
            let _ = sc.step(est, Vec3::ZERO, Vec3::ZERO);
        }
        let _ = sc.step(est, Vec3::ZERO, Vec3::ZERO);
        est.state(sc.t()).flags.horizontal_position_valid
    };
    set_sd(&mut est, 6.0);
    assert!(
        step(&mut sc, &mut est),
        "6 m is kept once valid (7.5 m limit)"
    );
    set_sd(&mut est, 8.0);
    assert!(!step(&mut sc, &mut est), "8 m is beyond the keep limit");
    set_sd(&mut est, 4.0);
    assert!(!step(&mut sc, &mut est), "4 m does not make it valid again");
    set_sd(&mut est, 2.0);
    assert!(step(&mut sc, &mut est), "under 3 m it is valid again");
}

#[test]
fn same_input_same_estimate() {
    let run_once = || {
        let mut sc = Scenario::new(
            Quat::from_euler(0.1, 0.0, 0.5),
            Vec3::splat(0.003),
            Vec3::ZERO,
            true,
        );
        let mut est = Estimator::new(cfg());
        sc.run(&mut est, 3000);
        est.state(sc.t())
    };
    assert_eq!(run_once(), run_once());
}

#[test]
fn global_position_conversion_is_consistent() {
    let o = Origin::new(LAT0, LON0, ALT0);
    let sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let p = Vec3::new(123.4, -56.7, -8.9);
    let f = sc.gnss(Timestamp::ZERO, p, Vec3::ZERO);
    let back = o.to_ned(f.lat_1e7, f.lon_1e7, f.alt_mm);
    assert!((back - p).max_abs() < 0.02, "{back:?}");
    // Longitude wrap at ±180°.
    let o = Origin::new(0, 1_799_999_000, 0);
    let e = o.to_ned(0, -1_799_999_000, 0).y;
    assert!(e > 0.0 && e < 30.0, "{e}");
}
