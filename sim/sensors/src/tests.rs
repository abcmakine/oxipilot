// SPDX-License-Identifier: Apache-2.0
//! Sensor model tests.

use super::*;

fn stationary() -> (BodyState, Environment) {
    (BodyState::at_altitude(0.0), Environment::default())
}

/// Runs for `seconds` with 1 kHz calls.
fn run_for(suite: &mut SensorSuite, s: &BodyState, env: &Environment, seconds: u64) -> [usize; 4] {
    let mut n = [0; 4];
    for k in 0..seconds * 1000 {
        let r = suite.sample(k * 1000, s, env);
        n[0] += usize::from(r.imu.is_some());
        n[1] += usize::from(r.baro.is_some());
        n[2] += usize::from(r.gnss.is_some());
        n[3] += usize::from(r.mag.is_some());
    }
    n
}

#[test]
fn sampling_rates() {
    let (s, env) = stationary();
    let mut suite = SensorSuite::new(1, GeoOrigin::default());
    assert_eq!(run_for(&mut suite, &s, &env, 2), [2000, 100, 20, 200]);
}

#[test]
fn total_loss_and_disabled() {
    let (s, env) = stationary();
    let mut suite = SensorSuite::new(1, GeoOrigin::default());
    suite.gnss.cfg.common.dropout_prob = 1.0;
    suite.baro.cfg.common.enabled = false;
    let n = run_for(&mut suite, &s, &env, 1);
    assert_eq!(n[1], 0);
    assert_eq!(n[2], 0);
    assert_eq!(n[0], 1000, "other sensors must be unaffected");
}

#[test]
fn partial_loss_rate() {
    let (s, env) = stationary();
    let mut suite = SensorSuite::new(7, GeoOrigin::default());
    suite.imu.cfg.common.dropout_prob = 0.2;
    let n = run_for(&mut suite, &s, &env, 10)[0];
    assert!(
        (7_700..=8_300).contains(&n),
        "with 20% loss ~8000 samples are expected, got {n}"
    );
}

#[test]
fn gyro_noise_and_bias_statistics() {
    let (s, env) = stationary();
    let mut m = ImuModel::new(
        ImuConfig {
            gyro_bias_walk: 0.0,
            ..ImuConfig::default()
        },
        3,
    );
    let bias = m.true_gyro_bias();
    let (mut sum, mut sum2, mut n) = (0.0f64, 0.0f64, 0.0f64);
    for k in 0..20_000u64 {
        if let Some(r) = m.sample(k * 1000, &s, &env) {
            let x = f64::from(r.gyro_rps.x);
            sum += x;
            sum2 += x * x;
            n += 1.0;
        }
    }
    let mean = sum / n;
    let std = (sum2 / n - mean * mean).sqrt();
    assert!(
        (mean - f64::from(bias.x)).abs() < 1e-4,
        "mean {mean}, bias {}",
        bias.x
    );
    assert!((std - 0.003).abs() < 0.0003, "std {std}");
}

#[test]
fn stationary_accelerometer_measures_gravity() {
    let (s, env) = stationary();
    let mut m = ImuModel::new(ImuConfig::default(), 5);
    let r = m.sample(0, &s, &env).unwrap();
    assert!((r.accel_mps2.z + 9.81).abs() < 0.3, "{:?}", r.accel_mps2);
}

#[test]
fn barometer_pressure_drops_with_altitude() {
    let cfg = BaroConfig {
        noise_pa: 0.0,
        ..BaroConfig::default()
    };
    let o = GeoOrigin::default();
    let p0 = BaroModel::new(cfg, 1)
        .sample(0, &BodyState::at_altitude(0.0), &o)
        .unwrap()
        .pressure_pa;
    let p100 = BaroModel::new(cfg, 1)
        .sample(0, &BodyState::at_altitude(100.0), &o)
        .unwrap()
        .pressure_pa;
    let diff = p0 - p100;
    // At ~938 m the air density is ~1.12 kg/m³: Δp ≈ ρgh ≈ 1100 Pa.
    assert!(
        (1_000.0..1_250.0).contains(&diff),
        "difference at 100 m {diff} Pa"
    );
}

#[test]
fn gnss_1_km_north_increases_the_latitude_correctly() {
    let cfg = GnssConfig {
        h_noise_m: 0.0,
        v_noise_m: 0.0,
        vel_noise_mps: 0.0,
        ..GnssConfig::default()
    };
    let o = GeoOrigin::default();
    let mut s = BodyState::at_altitude(50.0);
    s.pos_ned_m.x = 1000.0;
    let r = GnssModel::new(cfg, 1).sample(0, &s, &o).unwrap();
    // 1000 / 6378137 rad = 8.983e-3 degrees.
    assert!(
        (r.lat_1e7 - o.lat_1e7 - 89_832).abs() < 20,
        "Δlat {}",
        r.lat_1e7 - o.lat_1e7
    );
    assert_eq!(r.lon_1e7, o.lon_1e7);
    assert_eq!(r.alt_mm, o.alt_mm + 50_000);
}

#[test]
fn same_seed_same_sequence_different_seed_different_sequence() {
    let (s, env) = stationary();
    let sequence = |seed| {
        let mut m = SensorSuite::new(seed, GeoOrigin::default());
        let mut v = [0.0f32; 50];
        for (k, x) in v.iter_mut().enumerate() {
            *x = m.sample(k as u64 * 1000, &s, &env).imu.unwrap().gyro_rps.x;
        }
        v
    };
    assert_eq!(sequence(11), sequence(11));
    assert_ne!(sequence(11), sequence(12));
}

#[test]
fn switching_off_one_sensor_does_not_change_the_noise_of_the_others() {
    let (s, env) = stationary();
    let mut a = SensorSuite::new(99, GeoOrigin::default());
    let mut b = SensorSuite::new(99, GeoOrigin::default());
    b.mag.cfg.common.enabled = false;
    b.gnss.cfg.common.dropout_prob = 0.5;
    for k in 0..3000u64 {
        let ra = a.sample(k * 1000, &s, &env);
        let rb = b.sample(k * 1000, &s, &env);
        assert_eq!(ra.imu, rb.imu, "step {k}");
        assert_eq!(ra.baro, rb.baro, "step {k}");
    }
}

#[test]
fn scheduler_does_not_burst_missed_samples() {
    let mut sch = Schedule::new(100.0);
    assert!(sch.due(0));
    // 55 ms skipped: a single sample, not five back to back.
    assert!(sch.due(55_000));
    assert!(!sch.due(55_500));
    assert!(sch.due(60_000));
}
