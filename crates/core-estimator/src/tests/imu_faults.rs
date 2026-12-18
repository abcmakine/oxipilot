// SPDX-License-Identifier: BSD-3-Clause
//! IMU faults: a saturated gyro, a silent IMU, gaps at rest and in a turn,
//! stamps in the future or that do not advance.

use super::*;

#[test]
fn gyro_saturation_invalidates_attitude_then_it_converges_again() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    // Clipped for 20 ms (e.g. a hard impact): the driver says so.
    for _ in 0..20 {
        let t = sc.t();
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::new(34.9, 0.0, 0.0),
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: true,
            accel_clipped: false,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
        sc.k += 1;
    }
    let f = est.state(sc.t()).flags;
    assert!(
        !f.attitude_valid,
        "attitude must not stay valid after saturation"
    );
    assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
    // It converges again with normal measurements.
    sc.run(&mut est, 10_000);
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    assert!(heading_error(&est, &sc.truth) < 0.05);
}

/// One still, level IMU sample stamped `stamp_us`, given to the filter in
/// the step at `step_us`.
fn still_sample(est: &mut Estimator, step_us: u64, stamp_us: u64) {
    let imu = [ImuSample {
        t: Timestamp::from_micros(stamp_us),
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -G),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    }];
    let _ = est.update(Timestamp::from_micros(step_us), &Inputs::with_imu(&imu));
}

#[test]
fn a_silent_imu_is_silent_after_50_ms_and_its_attitude_stale_after_a_second() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    assert!(est.imu_silent(sc.t()), "never seen is silent");
    sc.run(&mut est, 5000);
    let last = sc.k - 1;
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    assert!(!est.imu_silent(sc.t()));
    // The steps go on, the samples do not: silent past the gap the filter
    // integrates sample by sample (50 ms); the attitude is the last one,
    // valid until it is a second old (PX4's stale attitude), not after.
    let before = est.nav;
    for k in 1..=1100u64 {
        let t = Timestamp::from_micros((last + k) * DT_US);
        let _ = est.update(t, &Inputs::empty());
        let f = est.state(t).flags;
        assert_eq!(f.attitude_valid, k <= 1000, "{k} ms after the last sample");
        assert_eq!(est.imu_silent(t), k > 50);
        assert_eq!(est.imu_age_us(t), i64::try_from(k * DT_US).unwrap_or(0));
    }
    assert_eq!(est.nav.q, before.q, "silence turns nothing");
    assert!(est.covariance().cholesky().is_some());
}

#[test]
fn a_short_gap_at_rest_keeps_the_attitude_and_a_long_one_does_not() {
    let gap = |ms: u64| {
        let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
        let mut est = Estimator::new(cfg());
        sc.run(&mut est, 5000);
        assert!(est.state(sc.t()).flags.supports_attitude_control());
        sc.k += ms;
        let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
        assert!(!rep.diverged);
        assert!(!est.imu_silent(sc.t()), "the sensor answers again");
        assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
        (est, sc)
    };
    // A gap the filter integrates across (40 ms), and gaps at rest up to
    // about 350 ms: what they may hide (5 deg/s for their length) leaves
    // the tilt within its limit. The flight goes on.
    for ms in [40, 60, 100, 150, 300] {
        let (est, sc) = gap(ms);
        assert!(
            est.state(sc.t()).flags.supports_attitude_control(),
            "{ms} ms"
        );
    }
    // Close to half a second may hide more than the limit: not valid, and
    // the filter's own check brings it back, on measurements.
    let (mut est, mut sc) = gap(450);
    assert!(!est.state(sc.t()).flags.attitude_valid);
    sc.run(&mut est, 10_000);
    assert!(est.state(sc.t()).flags.supports_attitude_control());
}

/// A vehicle flying a level circle at 5 m/s, turning at `w0` rad/s, loses
/// its IMU samples for `gap_ms` while its rate goes linearly to `w1`, then
/// flies on at `w1`. Returns whether the attitude is valid on the first
/// sample after the gap, and how many ms it then takes to be valid again.
fn gap_in_a_turn(w0: f32, w1: f32, gap_ms: u64) -> (bool, Option<u64>) {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 5000);
    sc.truth.v = Vec3::new(5.0, 0.0, 0.0);
    let circ = |sc: &Scenario, w: f32| Vec3::new(-w * sc.truth.v.y, w * sc.truth.v.x, 0.0);
    for _ in 0..10_000 {
        let a = circ(&sc, w0);
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, w0), a);
    }
    assert!(est.state(sc.t()).flags.supports_attitude_control());
    for i in 0..gap_ms {
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let w = w0 + (w1 - w0) * (i as f32 + 0.5) / gap_ms as f32;
        let a = circ(&sc, w);
        sc.skip(Vec3::new(0.0, 0.0, w), a, 1);
    }
    let a = circ(&sc, w1);
    let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, w1), a);
    assert!(est.nav.is_finite() && est.covariance().cholesky().is_some());
    let valid = est.state(sc.t()).flags.attitude_valid;
    if valid {
        return (true, Some(0));
    }
    for k in 1..30_000u64 {
        let a = circ(&sc, w1);
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, w1), a);
        if est.state(sc.t()).flags.supports_attitude_control() {
            return (false, Some(k));
        }
    }
    (false, None)
}

#[test]
fn in_a_turn_a_gap_costs_what_the_change_of_rate_in_it_may_hide() {
    // A steady turn: the gap is turned through at the measured rate, and
    // only the margin counts, as at rest.
    assert_eq!(gap_in_a_turn(1.0, 1.0, 60), (true, Some(0)));
    assert_eq!(gap_in_a_turn(1.0, 1.0, 300), (true, Some(0)));
    // The rate changed by 1 rad/s across 100 ms: half of it, plus the
    // margin, over the gap is more than the tilt's limit.
    assert!(!gap_in_a_turn(0.0, 1.0, 100).0);
}

#[test]
fn after_a_long_gap_in_a_turn_the_attitude_is_back_within_a_quarter_second() {
    // In motion (5 m/s on a circle), the measurements bring the attitude
    // back; the longest of these took about 100 ms when written (DL267).
    for (w0, w1, ms) in [
        (1.0, 1.0, 500),
        (1.0, 1.0, 900),
        (0.0, 1.0, 300),
        (0.0, 1.0, 900),
        (1.0, 0.0, 600),
    ] {
        let (valid, back) = gap_in_a_turn(w0, w1, ms);
        assert!(!valid, "{w0} -> {w1} rad/s over {ms} ms");
        let back = back.expect("it comes back");
        assert!(back <= 250, "{w0} -> {w1} rad/s over {ms} ms: {back} ms");
    }
}

#[test]
fn a_sample_stamped_in_the_future_is_refused_and_does_not_mute_the_imu() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    let now = sc.k * DT_US;
    let before = est.nav;
    // Stamped ten seconds ahead of the step that brings it.
    still_sample(&mut est, now, now + 10_000_000);
    assert_eq!(est.nav, before, "the future sample did not enter");
    assert_eq!(est.imu_future_stamps(), 1, "and it is counted");
    // The samples after it are taken as before: the attitude stays valid
    // and the filter keeps integrating (a turn shows).
    sc.k += 1;
    for _ in 0..200 {
        let _ = sc.step(&mut est, Vec3::new(0.0, 0.0, 0.5), Vec3::ZERO);
    }
    let t = sc.t();
    assert!(!est.imu_silent(t));
    assert!(est.state(t).flags.supports_attitude_control());
    assert!(heading_error(&est, &sc.truth) < 0.02);
}

#[test]
fn a_stamp_that_does_not_advance_is_not_a_sign_of_life() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    let last = (sc.k - 1) * DT_US;
    // A driver that repeats its last sample for ever: silent after 50 ms,
    // and its attitude stale after a second, as with no sample at all.
    for k in 1..=1001u64 {
        still_sample(&mut est, last + k * DT_US, last);
        let t = Timestamp::from_micros(last + k * DT_US);
        assert_eq!(est.imu_silent(t), k > 50);
    }
    let t = Timestamp::from_micros(last + 1001 * DT_US);
    assert!(!est.state(t).flags.attitude_valid);
}

#[test]
fn a_restart_of_the_filter_does_not_forget_when_the_imu_answered() {
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, false);
    let mut est = Estimator::new(cfg());
    sc.run(&mut est, 2000);
    let _ = est.cov.set(0, 0, f32::NAN);
    let rep = sc.step(&mut est, Vec3::ZERO, Vec3::ZERO);
    assert!(rep.diverged);
    assert!(!est.imu_silent(sc.t()), "the sensor did not go silent");
    assert!(!est.state(sc.t()).flags.attitude_valid);
}
