// SPDX-License-Identifier: GPL-3.0-or-later
//! Uçtan uca SITL testleri: fizik + sensörler + çekirdek.
//!
//! Çekirdek henüz arm olmadığı için anlamlı uçtan uca senaryo serbest
//! düşüştür: motorlar dönmez, araç düşer, yere iner. Bu test fizik, sensör
//! modeli, tip dönüşümü ve `step()` zincirinin birlikte doğru çalıştığını
//! analitik bir sonuca karşı doğrular.

use super::*;

fn dusus(alt: f32, sure: f32, seed: u64) -> SimConfig {
    SimConfig {
        duration_s: sure,
        initial_alt_m: alt,
        seed,
        ..SimConfig::default()
    }
}

#[test]
fn serbest_dusus_analitik_zamanda_yere_iner() {
    let s = Sim::new(dusus(10.0, 3.0, 1)).run();
    let (t, v) = s.touchdown.expect("yere inmedi");
    // Sürüklemesiz: √(2h/g) = 1.428 s, √(2gh) = 14.0 m/s. Doğrusal sürükleme
    // (0.1 N/(m/s), 2 kg) inişi hafifçe geciktirir ve yavaşlatır.
    assert!((1.42..1.50).contains(&t), "iniş zamanı {t}");
    assert!((13.0..14.05).contains(&v), "çarpma hızı {v}");
    assert!((s.max_alt_m - 10.0).abs() < 1e-3);
}

#[test]
fn imu_dususte_agirliksizlik_yerde_yercekimi_olcer() {
    let mut sim = Sim::new(dusus(10.0, 3.0, 2));
    let (mut dusus_max, mut yer) = (0.0f32, Vec::new());
    sim.run_with(|r| {
        let Some(imu) = r.imu else { return };
        let t = r.t_us as f32 * 1e-6;
        let a = imu.accel_mps2;
        let n = (a.x * a.x + a.y * a.y + a.z * a.z).sqrt();
        if (0.2..1.2).contains(&t) {
            dusus_max = dusus_max.max(n);
        }
        if t > 2.0 {
            yer.push(a.z);
        }
    });
    // Düşüşte: sürükleme (≤0.7 m/s²) + bias (~0.1) + gürültü.
    assert!(dusus_max < 1.0, "serbest düşüşte ivme normu {dusus_max}");
    let ort = yer.iter().sum::<f32>() / yer.len() as f32;
    assert!((ort + 9.81).abs() < 0.2, "yerde z ivmesi {ort}");
}

#[test]
fn disarm_iken_motorlar_donmez_ve_olay_uretilmez() {
    let mut sim = Sim::new(dusus(5.0, 2.0, 3));
    let s = sim.run();
    assert_eq!(s.max_motor_cmd, 0.0);
    assert!(sim.vehicle().motor_speeds().iter().all(|v| *v == 0.0));
    // Makul sensör örnekleri reddedilmemeli; komut da verilmedi.
    assert_eq!(s.events, [0, 0, 0], "beklenmeyen olay: {:?}", s.events);
    assert_eq!(s.dropped_events, 0);
}

#[test]
fn cekirdege_dogru_sayida_ornek_ulasir() {
    let s = Sim::new(dusus(0.0, 2.0, 4)).run();
    assert_eq!(s.samples, [2000, 100, 20, 200]);
    assert_eq!(s.steps, 2000);
}

#[test]
fn ayni_tohum_ayni_kosu_farkli_tohum_farkli_gurultu() {
    let iz = |seed| {
        let mut sim = Sim::new(dusus(10.0, 0.5, seed));
        let mut v = Vec::new();
        sim.run_with(|r| v.push((r.imu, r.outputs, r.truth)));
        v
    };
    let (a, b) = (iz(21), iz(21));
    assert_eq!(a.len(), b.len());
    for (i, (x, y)) in a.iter().zip(&b).enumerate() {
        assert_eq!(x, y, "adım {i}");
    }
    let c = iz(22);
    assert_ne!(
        a[10].0, c[10].0,
        "farklı tohum farklı IMU gürültüsü vermeli"
    );
    // Gerçek durum tohumdan bağımsızdır (motorlar dönmüyor).
    assert_eq!(a.last().map(|r| r.2), c.last().map(|r| r.2));
}

#[test]
fn imu_arizasi_cekirdege_ornek_ulastirmaz() {
    let mut sim = Sim::new(dusus(0.0, 1.0, 5));
    sim.sensors_mut().imu.cfg.common.enabled = false;
    let s = sim.run();
    assert_eq!(s.samples[0], 0);
    assert_eq!(s.samples[1], 50, "diğer sensörler etkilenmemeli");
}
