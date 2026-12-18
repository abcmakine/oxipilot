// SPDX-License-Identifier: BSD-3-Clause
//! A clipped gyro or accelerometer sample: saturation, not a rotation;
//! trusted less, never still.

use super::*;

/// Still and level, IMU only (no GNSS, no compass: a nano on the floor),
/// the ground hint on; the gyro reads `gyro` in the first `k` of `n`
/// samples, with the driver's clip flag `clipped` on them.
fn on_the_floor(est: &mut Estimator, t0: &mut u64, n: u64, k: u64, gyro: Vec3, clipped: bool) {
    for i in 0..n {
        let t = Timestamp::from_micros(*t0 * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: if i < k { gyro } else { Vec3::ZERO },
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: i < k && clipped,
            accel_clipped: false,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
        *t0 += 1;
    }
}

#[test]
fn a_gyro_clipped_at_its_full_scale_is_saturation_not_a_rotation() {
    // The largest reading of a gyro at +-2000 deg/s (BMI088, ICM-42688-P):
    // 32767 LSB at 16.384 LSB per deg/s, under the old 35 rad/s threshold:
    // only the driver can tell it clipped.
    let clipped = f32::from(i16::MAX) / 16.384 * core::f32::consts::PI / 180.0;
    assert!(clipped < 35.0);
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    let mut t0 = 0;
    on_the_floor(&mut est, &mut t0, 5000, 0, Vec3::ZERO, false);
    assert!(
        est.state(Timestamp::from_micros(t0 * DT_US))
            .flags
            .attitude_valid
    );
    // 10 ms at full scale in pitch (a leg striking the floor): the true
    // rotation is unknown, not 20 degrees.
    on_the_floor(
        &mut est,
        &mut t0,
        10,
        10,
        Vec3::new(0.0, clipped, 0.0),
        true,
    );
    let t = Timestamp::from_micros(t0 * DT_US);
    assert!(
        !est.state(t).flags.attitude_valid,
        "a clipped gyro must not leave the attitude valid"
    );
    // Still on the floor, the tilt is found again within seconds.
    on_the_floor(&mut est, &mut t0, 3000, 0, Vec3::ZERO, false);
    let t = Timestamp::from_micros(t0 * DT_US);
    let pitch = est.nav.q.to_euler().y;
    assert!(est.state(t).flags.attitude_valid);
    assert!(pitch.abs() < 0.02, "pitch {pitch} rad after 3 s still");
}

/// `n` samples still on the floor, the accelerometer reading `accel` with
/// the driver's clip flag `clipped`.
fn floor_accel(est: &mut Estimator, t0: &mut u64, n: u64, accel: Vec3, clipped: bool) {
    for _ in 0..n {
        let t = Timestamp::from_micros(*t0 * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: accel,
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: clipped,
        }];
        let _ = est.update(t, &Inputs::with_imu(&imu));
        *t0 += 1;
    }
}

#[test]
fn a_clipped_accelerometer_sample_is_trusted_less_and_is_not_still() {
    // A hard touchdown: 10 ms at the full scale of a 16 g part. The same
    // samples unflagged (a wider part that did not clip) are believed.
    let run = |clipped: bool| {
        let mut est = Estimator::new(cfg());
        est.set_ground_hint(true);
        let mut t0 = 0;
        floor_accel(&mut est, &mut t0, 5000, Vec3::new(0.0, 0.0, -G), false);
        est.flush_cov();
        let before = est.covariance().get(IV + 2, IV + 2).unwrap_or(0.0);
        floor_accel(&mut est, &mut t0, 10, Vec3::new(0.0, 0.0, -156.9), clipped);
        est.flush_cov();
        let after = est.covariance().get(IV + 2, IV + 2).unwrap_or(0.0);
        (after - before, est.still_since.is_some())
    };
    let (plain, plain_still) = run(false);
    let (clip, clip_still) = run(true);
    // 10 samples of (4.9 m/s^2 * 1 ms)^2: 2.4e-4 (m/s)^2 more.
    let owed = 10.0 * (ACCEL_CLIP_SD_MPS2 * 1e-3) * (ACCEL_CLIP_SD_MPS2 * 1e-3);
    assert!(
        clip - plain > 0.9 * owed,
        "clipped {clip} vs plain {plain}, owed {owed}"
    );
    assert!(!clip_still, "a clipped sample is not still");
    assert!(!plain_still, "16 g is not still either way");
}

#[test]
fn the_same_rate_unclipped_is_a_rotation_whatever_the_range() {
    // A wider-range gyro (or one that did not clip) reading 2000 deg/s:
    // integrated as it is, the core assumes no full scale. 5 ms at
    // 34.9 rad/s is 0.17 rad of pitch (one sample either way: 0.035).
    let mut est = Estimator::new(cfg());
    est.set_ground_hint(true);
    let mut t0 = 0;
    on_the_floor(&mut est, &mut t0, 5000, 0, Vec3::ZERO, false);
    let before = est.nav.q.to_euler().y;
    on_the_floor(&mut est, &mut t0, 5, 5, Vec3::new(0.0, 34.9, 0.0), false);
    let turned = est.nav.q.to_euler().y - before;
    assert!((turned - 0.1745).abs() < 0.04, "turned {turned} rad");
    assert!(
        est.state(Timestamp::from_micros(t0 * DT_US))
            .flags
            .attitude_valid
    );
}
