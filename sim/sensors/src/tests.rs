// SPDX-License-Identifier: Apache-2.0
//! Sensör modeli testleri.

use super::*;

fn durgun() -> (BodyState, Environment) {
    (BodyState::at_altitude(0.0), Environment::default())
}

/// 1 kHz çağrı ile `saniye` boyunca koşar.
fn kos(suite: &mut SensorSuite, s: &BodyState, env: &Environment, saniye: u64) -> [usize; 4] {
    let mut n = [0; 4];
    for k in 0..saniye * 1000 {
        let r = suite.sample(k * 1000, s, env);
        n[0] += usize::from(r.imu.is_some());
        n[1] += usize::from(r.baro.is_some());
        n[2] += usize::from(r.gnss.is_some());
        n[3] += usize::from(r.mag.is_some());
    }
    n
}

#[test]
fn ornekleme_hizlari() {
    let (s, env) = durgun();
    let mut suite = SensorSuite::new(1, GeoOrigin::default());
    assert_eq!(kos(&mut suite, &s, &env, 2), [2000, 100, 20, 200]);
}

#[test]
fn tam_kayip_ve_devre_disi() {
    let (s, env) = durgun();
    let mut suite = SensorSuite::new(1, GeoOrigin::default());
    suite.gnss.cfg.common.dropout_prob = 1.0;
    suite.baro.cfg.common.enabled = false;
    let n = kos(&mut suite, &s, &env, 1);
    assert_eq!(n[1], 0);
    assert_eq!(n[2], 0);
    assert_eq!(n[0], 1000, "diğer sensörler etkilenmemeli");
}

#[test]
fn kismi_kayip_orani() {
    let (s, env) = durgun();
    let mut suite = SensorSuite::new(7, GeoOrigin::default());
    suite.imu.cfg.common.dropout_prob = 0.2;
    let n = kos(&mut suite, &s, &env, 10)[0];
    assert!(
        (7_700..=8_300).contains(&n),
        "%20 kayıpta ~8000 örnek beklenir, {n}"
    );
}

#[test]
fn jiroskop_gurultusu_ve_bias_istatistigi() {
    let (s, env) = durgun();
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
        "ortalama {mean}, bias {}",
        bias.x
    );
    assert!((std - 0.003).abs() < 0.0003, "std {std}");
}

#[test]
fn durgun_ivmeolcer_yercekimini_olcer() {
    let (s, env) = durgun();
    let mut m = ImuModel::new(ImuConfig::default(), 5);
    let r = m.sample(0, &s, &env).unwrap();
    assert!((r.accel_mps2.z + 9.81).abs() < 0.3, "{:?}", r.accel_mps2);
}

#[test]
fn barometre_yukseldikce_basinc_duser() {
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
    let fark = p0 - p100;
    // ~938 m'de hava yoğunluğu ~1.12 kg/m³: Δp ≈ ρgh ≈ 1100 Pa.
    assert!(
        (1_000.0..1_250.0).contains(&fark),
        "100 m'de fark {fark} Pa"
    );
}

#[test]
fn gnss_1_km_kuzey_enlemi_dogru_artirir() {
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
    // 1000 / 6378137 rad = 8.983e-3 derece.
    assert!(
        (r.lat_1e7 - o.lat_1e7 - 89_832).abs() < 20,
        "Δlat {}",
        r.lat_1e7 - o.lat_1e7
    );
    assert_eq!(r.lon_1e7, o.lon_1e7);
    assert_eq!(r.alt_mm, o.alt_mm + 50_000);
}

#[test]
fn ayni_tohum_ayni_dizi_farkli_tohum_farkli_dizi() {
    let (s, env) = durgun();
    let dizi = |seed| {
        let mut m = SensorSuite::new(seed, GeoOrigin::default());
        let mut v = [0.0f32; 50];
        for (k, x) in v.iter_mut().enumerate() {
            *x = m.sample(k as u64 * 1000, &s, &env).imu.unwrap().gyro_rps.x;
        }
        v
    };
    assert_eq!(dizi(11), dizi(11));
    assert_ne!(dizi(11), dizi(12));
}

#[test]
fn bir_sensoru_kapatmak_digerlerinin_gurultusunu_degistirmez() {
    let (s, env) = durgun();
    let mut a = SensorSuite::new(99, GeoOrigin::default());
    let mut b = SensorSuite::new(99, GeoOrigin::default());
    b.mag.cfg.common.enabled = false;
    b.gnss.cfg.common.dropout_prob = 0.5;
    for k in 0..3000u64 {
        let ra = a.sample(k * 1000, &s, &env);
        let rb = b.sample(k * 1000, &s, &env);
        assert_eq!(ra.imu, rb.imu, "adım {k}");
        assert_eq!(ra.baro, rb.baro, "adım {k}");
    }
}

#[test]
fn zamanlayici_kacirilan_ornekleri_patlatmaz() {
    let mut sch = Schedule::new(100.0);
    assert!(sch.due(0));
    // 55 ms atlandı: tek örnek, art arda beş değil.
    assert!(sch.due(55_000));
    assert!(!sch.due(55_500));
    assert!(sch.due(60_000));
}
