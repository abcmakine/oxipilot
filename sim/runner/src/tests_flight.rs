// SPDX-License-Identifier: GPL-3.0-or-later
//! Kapalı çevrim uçuş testleri: kestirim + INDI + tahsis, gerçek duruma
//! (ground truth) karşı.
//!
//! RC sırası AETR, µs: `[roll, pitch, gaz, yaw]`. 1408 µs gaz ≈ hover
//! (2 kg, 4×12 N): `0.408 × 48 N ≈ 19.6 N`.

use super::*;
use core_types::{Event, FlightMode};
use sim_physics::V3;

const ORTA: u16 = 1500;
const GAZ_ALT: u16 = 1000;
const GAZ_HOVER: u16 = 1408;
const GAZ_TIRMAN: u16 = 1480;

fn sim(seed: u64) -> Sim {
    Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        ..SimConfig::default()
    })
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test süreleri küçük ve pozitif"
)]
fn kos(s: &mut Sim, saniye: f32, mut her_adim: impl FnMut(&StepRecord)) {
    let n = (saniye * 1000.0) as usize;
    for _ in 0..n {
        let r = s.step();
        her_adim(&r);
    }
}

/// Gövde z ekseninin dikeyle yaptığı açı, derece.
fn egim_deg(b: &BodyState) -> f32 {
    let z = b.att.rotate(V3::new(0.0, 0.0, 1.0)).z.clamp(-1.0, 1.0);
    libm::acosf(z).to_degrees()
}

/// Gövde x ekseninin yatay düzlemdeki yönü, derece.
fn yaw_deg(b: &BodyState) -> f32 {
    let x = b.att.rotate(V3::new(1.0, 0.0, 0.0));
    libm::atan2f(x.y, x.x).to_degrees()
}

/// Küçük pitch için roll, derece (gövde y ekseninin dünya z bileşeni).
fn roll_deg(b: &BodyState) -> f32 {
    libm::asinf(b.att.rotate(V3::new(0.0, 1.0, 0.0)).z.clamp(-1.0, 1.0)).to_degrees()
}

/// Yerde kestirim yakınsar, arm edilir ve `irtifa_m`'ye tırmanılır.
fn kalk(s: &mut Sim, irtifa_m: f32) {
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    kos(s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "arm olmadı");
    s.set_rc(Some([ORTA, ORTA, GAZ_TIRMAN, ORTA]));
    let mut adim = 0;
    while s.truth().altitude_m() < irtifa_m {
        let _ = s.step();
        adim += 1;
        assert!(adim < 20_000, "20 s'de {irtifa_m} m'ye çıkamadı");
    }
    s.set_rc(Some([ORTA, ORTA, GAZ_HOVER, ORTA]));
}

#[test]
fn stabilize_ile_kalkar_ve_yatay_kalir() {
    let mut s = sim(11);
    kalk(&mut s, 3.0);
    let yaw0 = yaw_deg(s.truth());
    let mut en_egim: f32 = 0.0;
    kos(&mut s, 10.0, |r| en_egim = en_egim.max(egim_deg(&r.truth)));
    assert!(en_egim < 2.0, "en büyük eğim {en_egim:.2}°");
    assert!(
        s.truth().altitude_m() > 1.0,
        "düştü: {}",
        s.truth().altitude_m()
    );
    // Yaw hedefi sabit: 10 s'de yön kayması küçük.
    let mut yaw_kayma = (yaw_deg(s.truth()) - yaw0).abs();
    if yaw_kayma > 180.0 {
        yaw_kayma = 360.0 - yaw_kayma;
    }
    assert!(yaw_kayma < 3.0, "yaw kayması {yaw_kayma:.2}°");
    assert!(!s.autopilot().mode().is_autonomous());
}

#[test]
fn roll_cubugu_istenen_egimi_verir() {
    let mut s = sim(12);
    kalk(&mut s, 3.0);
    // Çubuk yarıda → 15° sağa yatma.
    s.set_rc(Some([1750, ORTA, GAZ_HOVER, ORTA]));
    kos(&mut s, 1.5, |_| {});
    let roll = roll_deg(s.truth());
    assert!((roll - 15.0).abs() < 1.5, "roll {roll:.2}°");
    // Çubuk bırakılınca yataya döner.
    s.set_rc(Some([ORTA, ORTA, GAZ_HOVER, ORTA]));
    kos(&mut s, 1.5, |_| {});
    assert!(egim_deg(s.truth()) < 1.5, "eğim {}", egim_deg(s.truth()));
}

#[test]
fn rc_kaybinda_yumusak_iner_ve_disarm_olur() {
    let mut s = sim(13);
    kalk(&mut s, 5.0);
    kos(&mut s, 1.0, |_| {});
    s.set_rc(None);
    let mut carpma = None;
    let mut rc_kayip = false;
    kos(&mut s, 35.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            carpma.get_or_insert(v);
        }
        rc_kayip |= r.outputs.events.iter().any(|(_, e)| e == Event::RcLost);
    });
    assert!(rc_kayip, "RcLost olayı yok");
    let v = carpma.expect("yere inmedi");
    assert!(v < 1.5, "çarpma hızı {v:.2} m/s");
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::Disarmed,
        "inişte disarm olmadı"
    );
    assert!(s.vehicle().motor_speeds().iter().all(|m| *m < 0.05));
}

#[test]
fn cekirdek_ve_simulasyon_arac_modeli_ayni() {
    let c = core_vehicle::QuadXParams::quad_x_2kg();
    let m = sim_vehicles::QuadParams::quad_x_2kg();
    assert_eq!(c.mass_kg, m.mass_kg);
    assert_eq!(
        c.inertia_kgm2.to_array(),
        [m.inertia_kgm2.x, m.inertia_kgm2.y, m.inertia_kgm2.z]
    );
    assert_eq!(c.arm_m, m.arm_m);
    assert_eq!(c.max_thrust_n, m.max_thrust_n);
    assert_eq!(c.yaw_moment_per_thrust_m, m.yaw_moment_per_thrust_m);
    assert_eq!(c.motor_tau_s, m.motor_tau_s);
    assert_eq!(
        core_vehicle::QUAD_X_POSITION_SIGN,
        sim_vehicles::QUAD_X_POSITION_SIGN
    );
    assert_eq!(core_vehicle::QUAD_X_YAW_SIGN, sim_vehicles::QUAD_X_YAW_SIGN);
}
