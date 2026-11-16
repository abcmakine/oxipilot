// SPDX-License-Identifier: GPL-3.0-or-later
//! Kapalı çevrim uçuş testleri: kestirim + INDI + tahsis, gerçek duruma
//! (ground truth) karşı.
//!
//! RC sırası AETR, µs: `[roll, pitch, gaz, yaw]`. 1408 µs gaz ≈ hover
//! (2 kg, 4×12 N): `0.408 × 48 N ≈ 19.6 N`.

use super::*;
use core_types::{Event, FlightMode, RejectReason};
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
fn tilt_parameter_changed_in_flight_changes_the_stick_response() {
    let mut s = sim(13);
    kalk(&mut s, 3.0);
    s.set_param(
        core_types::ParamId::from_name("STAB_TILT_MAX"),
        core_types::ParamValue::F32(10.0),
    );
    // Half stick: 5 degrees with the new 10 degree maximum (was 15).
    s.set_rc(Some([1750, ORTA, GAZ_HOVER, ORTA]));
    kos(&mut s, 1.5, |_| {});
    let roll = roll_deg(s.truth());
    assert!((roll - 5.0).abs() < 1.0, "roll {roll:.2}°");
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
    let c = core_vehicle::MultirotorParams::quad_x_2kg();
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
    assert_eq!(c.drag_ns_per_m, m.drag_ns_per_m);
    // Every frame: same motor positions and spins on both sides, or the
    // simulator flies "right" while the real vehicle reacts the wrong way.
    for f in core_vehicle::Frame::ALL {
        assert_eq!(
            f.geometry(),
            sim_vehicles::frames::geometry(f as u8),
            "{f:?}"
        );
    }
}

/// Stabilize'da kalkıp AltHold'a geçer; gaz çubuğu ortada.
fn althold_hover(s: &mut Sim, irtifa_m: f32) {
    kalk(s, irtifa_m);
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
    s.send_command(Command::SetMode(FlightMode::AltHold));
    kos(s, 0.1, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::AltHold,
        "AltHold seçilemedi"
    );
}

#[test]
fn althold_irtifayi_tutar() {
    let mut s = sim(14);
    althold_hover(&mut s, 3.0);
    // Stabilize'dan gelen tırmanma hızı sönsün.
    kos(&mut s, 4.0, |_| {});
    let hedef = s.truth().altitude_m();
    let mut en_sapma: f32 = 0.0;
    kos(&mut s, 10.0, |r| {
        en_sapma = en_sapma.max((r.truth.altitude_m() - hedef).abs());
    });
    assert!(en_sapma < 0.3, "irtifa sapması {en_sapma:.3} m");
    assert!(egim_deg(s.truth()) < 2.0);
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

#[test]
fn althold_cubukla_tirmanir_iner_ve_disarm_olur() {
    let mut s = sim(15);
    althold_hover(&mut s, 3.0);
    kos(&mut s, 3.0, |_| {});
    // Tam çubuk yukarı: 2.5 m/s tırmanma.
    s.set_rc(Some([ORTA, ORTA, 2000, ORTA]));
    kos(&mut s, 3.0, |_| {});
    let tirmanma = -s.truth().vel_ned_mps.z;
    assert!((tirmanma - 2.5).abs() < 0.4, "tırmanma {tirmanma:.2} m/s");
    // Çubuk bırakılınca bulunduğu irtifada durur.
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
    kos(&mut s, 4.0, |_| {});
    assert!(
        s.truth().vel_ned_mps.z.abs() < 0.2,
        "{:?}",
        s.truth().vel_ned_mps
    );
    // Tam çubuk aşağı: 1.5 m/s iniş, yere değiş, 5 s sonra disarm.
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    let mut carpma = None;
    kos(&mut s, 25.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            carpma.get_or_insert(v);
        }
    });
    let v = carpma.expect("yere inmedi");
    assert!(v < 1.9, "çarpma hızı {v:.2} m/s");
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::Disarmed,
        "yerde disarm olmadı"
    );
}

#[test]
fn yerde_gaz_rolanti_ustundeyken_moment_birikmez() {
    let mut s = sim(16);
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    kos(&mut s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Gaz kalkışın altında ama rölantinin üstünde; çubuklar sağa yatık.
    s.set_rc(Some([1800, ORTA, 1250, ORTA]));
    let mut en_moment: f32 = 0.0;
    kos(&mut s, 5.0, |r| {
        en_moment = en_moment.max(r.outputs.demanded_wrench.torque_nm.max_abs());
    });
    assert_eq!(en_moment, 0.0, "yerde moment komutlandı");
    assert!(s.truth().on_ground);
    assert!(egim_deg(s.truth()) < 0.5);
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize, "erken disarm");
    // Gaz en altta: 5 s sonra otomatik disarm.
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(&mut s, 4.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    kos(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

// ------------------------------------------------- dayanıklılık (F4)
//
// Simülasyondaki araç ve ortam bilerek bozulur; çekirdek nominal 2 kg
// X-quad'ı bilmeye devam eder (`Config::sitl`).

/// Nominal araca göre bozulmuş araç: +%20 kütle, +%30 atalet, -%15 itki,
/// +%50 motor gecikmesi.
fn bozuk_arac() -> sim_vehicles::QuadParams {
    let n = sim_vehicles::QuadParams::quad_x_2kg();
    sim_vehicles::QuadParams {
        mass_kg: n.mass_kg * 1.2,
        inertia_kgm2: n.inertia_kgm2 * 1.3,
        max_thrust_n: n.max_thrust_n * 0.85,
        motor_tau_s: n.motor_tau_s * 1.5,
        ..n
    }
}

fn sim_ile(seed: u64, quad: sim_vehicles::QuadParams, wind: V3, gust: GustConfig) -> Sim {
    let d = SimConfig::default();
    Sim::new(SimConfig {
        duration_s: 0.0,
        seed,
        quad,
        env: sim_physics::Environment {
            wind_ned_mps: wind,
            ..d.env
        },
        gust,
        ..d
    })
}

/// Yerden doğrudan AltHold ile kalkış (gaz farkını integratör kapatır).
fn althold_kalk(s: &mut Sim, irtifa_m: f32) {
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(s, 5.0, |_| {});
    s.send_command(Command::Arm);
    kos(s, 0.3, |_| {});
    s.send_command(Command::SetMode(FlightMode::AltHold));
    kos(s, 0.1, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::AltHold,
        "AltHold seçilemedi"
    );
    s.set_rc(Some([ORTA, ORTA, 1900, ORTA]));
    let mut adim = 0;
    while s.truth().altitude_m() < irtifa_m {
        let _ = s.step();
        adim += 1;
        assert!(adim < 20_000, "20 s'de {irtifa_m} m'ye çıkamadı");
    }
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
}

/// AltHold'da `sure_s` boyunca (ilk 4 s oturma hariç) en büyük irtifa
/// sapması ve eğim.
fn tutma_olc(s: &mut Sim, sure_s: f32) -> (f32, f32) {
    kos(s, 4.0, |_| {});
    let hedef = s.truth().altitude_m();
    let (mut sapma, mut egim): (f32, f32) = (0.0, 0.0);
    kos(s, sure_s, |r| {
        sapma = sapma.max((r.truth.altitude_m() - hedef).abs());
        egim = egim.max(egim_deg(&r.truth));
    });
    (sapma, egim)
}

#[test]
fn model_hatasinda_althold_tutar() {
    let mut s = sim_ile(21, bozuk_arac(), V3::ZERO, GustConfig::default());
    althold_kalk(&mut s, 3.0);
    let (sapma, egim) = tutma_olc(&mut s, 10.0);
    assert!(sapma < 0.4, "irtifa sapması {sapma:.3} m");
    assert!(egim < 3.0, "eğim {egim:.2}°");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

#[test]
fn model_hatasinda_roll_cubugu_calisir() {
    let mut s = sim_ile(22, bozuk_arac(), V3::ZERO, GustConfig::default());
    althold_kalk(&mut s, 3.0);
    kos(&mut s, 3.0, |_| {});
    s.set_rc(Some([1750, ORTA, ORTA, ORTA]));
    kos(&mut s, 2.0, |_| {});
    let roll = roll_deg(s.truth());
    assert!((roll - 15.0).abs() < 2.0, "roll {roll:.2}°");
}

/// Gerçekçi sürüklemeli nominal araç (0.5 N/(m/s); varsayılan 0.1 rüzgârı
/// neredeyse etkisiz bırakır).
fn surukleyen_arac() -> sim_vehicles::QuadParams {
    sim_vehicles::QuadParams {
        drag_ns_per_m: 0.5,
        ..sim_vehicles::QuadParams::quad_x_2kg()
    }
}

/// 8 m/s ortalama rüzgâr + σ = 3 m/s esinti.
const SERT_ESINTI: GustConfig = GustConfig {
    sigma_mps: 3.0,
    tau_s: 2.0,
};

#[test]
fn sert_esintide_irtifa_ve_yonelim_sinirli_kalir() {
    let mut s = sim_ile(23, surukleyen_arac(), V3::new(8.0, 2.0, 0.0), SERT_ESINTI);
    althold_kalk(&mut s, 5.0);
    let (sapma, egim) = tutma_olc(&mut s, 20.0);
    assert!(sapma < 0.6, "irtifa sapması {sapma:.3} m");
    assert!(egim < 5.0, "eğim {egim:.2}°");
}

#[test]
fn bir_motor_zayifken_indi_dengeyi_korur() {
    // Ön sağ motor %15 eksik itki (hasarlı pervane). Çekirdek bilmez; INDI
    // ölçülen açısal ivmeden farkı görüp telafi etmeli.
    let mut q = sim_vehicles::QuadParams::quad_x_2kg();
    q.thrust_scale[0] = 0.85;
    let mut s = sim_ile(25, q, V3::ZERO, GustConfig::default());
    althold_kalk(&mut s, 3.0);
    let (sapma, egim) = tutma_olc(&mut s, 10.0);
    assert!(egim < 2.0, "eğim {egim:.2}°");
    assert!(sapma < 0.4, "irtifa sapması {sapma:.3} m");
}

#[test]
fn bozuk_arac_esintide_rc_kaybinda_iner() {
    let gust = SERT_ESINTI;
    let mut s = sim_ile(
        24,
        sim_vehicles::QuadParams {
            drag_ns_per_m: 0.5,
            ..bozuk_arac()
        },
        V3::new(8.0, 0.0, 0.0),
        gust,
    );
    althold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    s.set_rc(None);
    // Hold → Return (ev + 10 m'ye tırman, eve dön) → iniş.
    let mut carpma = None;
    kos(&mut s, 90.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            carpma.get_or_insert(v);
        }
    });
    let v = carpma.expect("yere inmedi");
    assert!(v < 2.0, "çarpma hızı {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn esinti_deterministiktir() {
    let gust = GustConfig {
        sigma_mps: 2.0,
        tau_s: 1.0,
    };
    let mut a = sim_ile(5, sim_vehicles::QuadParams::quad_x_2kg(), V3::ZERO, gust);
    let mut b = sim_ile(5, sim_vehicles::QuadParams::quad_x_2kg(), V3::ZERO, gust);
    a.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    b.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    for _ in 0..2000 {
        let (ra, rb) = (a.step(), b.step());
        assert_eq!(ra.truth, rb.truth);
    }
}

// ------------------------------------------------- PositionHold (F5)

/// Gerçek yatay konum `[kuzey, doğu]`, m.
fn yatay(b: &BodyState) -> [f32; 2] {
    [b.pos_ned_m.x, b.pos_ned_m.y]
}

fn uzaklik(a: [f32; 2], b: [f32; 2]) -> f32 {
    libm::sqrtf((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]))
}

/// AltHold'da kalkıp PositionHold'a geçer.
fn poshold_kalk(s: &mut Sim, irtifa_m: f32) {
    althold_kalk(s, irtifa_m);
    kos(s, 1.0, |_| {});
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    kos(s, 0.1, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::PositionHold,
        "PositionHold seçilemedi"
    );
}

/// `sure_s` boyunca (ilk `oturma_s` hariç) referans noktasından en büyük
/// yatay sapma.
fn yatay_sapma(s: &mut Sim, oturma_s: f32, sure_s: f32) -> f32 {
    kos(s, oturma_s, |_| {});
    let ref_ = yatay(s.truth());
    let mut en: f32 = 0.0;
    kos(s, sure_s, |r| en = en.max(uzaklik(yatay(&r.truth), ref_)));
    en
}

#[test]
fn poshold_sert_ruzgarda_konumu_tutar_althold_suruklenir() {
    let ruzgar = V3::new(8.0, 2.0, 0.0);
    let mut s = sim_ile(31, surukleyen_arac(), ruzgar, SERT_ESINTI);
    poshold_kalk(&mut s, 5.0);
    let sapma = yatay_sapma(&mut s, 5.0, 20.0);
    assert!(sapma < 1.5, "PositionHold yatay sapma {sapma:.2} m");
    // 8 m/s rüzgâr × 0.5 N/(m/s) ≈ 4 N: tutmak için kalıcı ~11.5° eğim
    // gerekir, esintide daha fazlası. Ölçüt PositionHold'un eğim sınırı.
    assert!(egim_deg(s.truth()) < 25.0, "eğim {}", egim_deg(s.truth()));

    // Aynı koşullarda AltHold: rüzgârla sürüklenir (karşılaştırma).
    let mut a = sim_ile(31, surukleyen_arac(), ruzgar, SERT_ESINTI);
    althold_kalk(&mut a, 5.0);
    let surukleme = yatay_sapma(&mut a, 5.0, 20.0);
    assert!(
        surukleme > 5.0 * sapma,
        "AltHold {surukleme:.2} m, PositionHold {sapma:.2} m"
    );
}

#[test]
fn poshold_cubukla_ilerler_ve_birakinca_durur() {
    let mut s = sim_ile(
        32,
        sim_vehicles::QuadParams::quad_x_2kg(),
        V3::ZERO,
        GustConfig::default(),
    );
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    let yaw = yaw_deg(s.truth()).to_radians();
    // Tam ileri çubuk: aracın baktığı yönde 5 m/s.
    s.set_rc(Some([ORTA, 2000, ORTA, ORTA]));
    kos(&mut s, 5.0, |_| {});
    let v = s.truth().vel_ned_mps;
    let ileri = v.x * libm::cosf(yaw) + v.y * libm::sinf(yaw);
    assert!(
        (ileri - 5.0).abs() < 0.8,
        "ileri hız {ileri:.2} m/s ({v:?})"
    );
    // Bırakınca durur ve yeni noktayı tutar.
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
    kos(&mut s, 5.0, |_| {});
    let v = s.truth().vel_ned_mps;
    assert!(libm::sqrtf(v.x * v.x + v.y * v.y) < 0.3, "{v:?}");
    let sapma = yatay_sapma(&mut s, 0.0, 5.0);
    assert!(sapma < 0.5, "durduktan sonra sapma {sapma:.2} m");
    assert!(
        s.truth().altitude_m() > 4.0,
        "irtifa {}",
        s.truth().altitude_m()
    );
}

#[test]
fn poshold_rc_kaybinda_ruzgarda_eve_doner_ve_iner() {
    let mut s = sim_ile(33, surukleyen_arac(), V3::new(8.0, 0.0, 0.0), SERT_ESINTI);
    let ev = yatay(s.truth());
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 5.0, |_| {});
    s.set_rc(None);
    let mut carpma = None;
    let mut inis_noktasi = [0.0; 2];
    kos(&mut s, 60.0, |r| {
        if let Some(v) = r.impact_speed_mps
            && carpma.is_none()
        {
            carpma = Some(v);
            inis_noktasi = yatay(&r.truth);
        }
    });
    let v = carpma.expect("yere inmedi");
    assert!(v < 2.0, "çarpma hızı {v:.2} m/s");
    let d = uzaklik(inis_noktasi, ev);
    assert!(d < 2.0, "iniş noktası evden {d:.2} m uzakta");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn ucusta_gnss_kaybinda_althold_a_duser_ve_poshold_reddedilir() {
    let mut s = sim(34);
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    // Yatay konum kestirimi bayrağı düşünce AltHold'a geçilir.
    let mut gecis = None;
    kos(&mut s, 30.0, |r| {
        if gecis.is_none() && r.outputs.mode == FlightMode::AltHold {
            gecis = Some(r.t_us);
        }
    });
    let gecis = gecis.expect("GNSS kaybında AltHold'a geçilmedi");
    // GNSS zaman aşımı + kovaryans büyümesi: birkaç saniye içinde.
    assert!(gecis > 0);
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    assert!(
        s.truth().altitude_m() > 3.0,
        "irtifa {}",
        s.truth().altitude_m()
    );
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    let mut red = false;
    kos(&mut s, 0.1, |r| {
        red |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: core_types::RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(red, "MissingSensorForMode reddi yok");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

// ------------------------------------------------- GNSS'siz uçuş (F6)

/// Kestirilen ile gerçek eğim (yer çekimi yönü) arasındaki açı, derece.
fn egim_hatasi_deg(s: &Sim) -> f32 {
    use core_math::QuatExt;
    let t = core_types::Timestamp::ZERO;
    let est = s.autopilot().estimator().state(t).att;
    let tr = s.truth().att;
    let tr = core_types::Quat::new(tr.w, tr.x, tr.y, tr.z);
    let z = core_types::Vec3::new(0.0, 0.0, 1.0);
    let a = est.rotate(z);
    let b = tr.rotate(z);
    let c = (a.x * b.x + a.y * b.y + a.z * b.z).clamp(-1.0, 1.0);
    libm::acosf(c).to_degrees()
}

fn gnss_siz(seed: u64) -> Sim {
    let mut s = sim(seed);
    s.sensors_mut().gnss.cfg.common.enabled = false;
    s
}

#[test]
fn gnss_olmadan_yerde_yonelim_gecerli_ve_dogru() {
    let mut s = gnss_siz(41);
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(&mut s, 5.0, |_| {});
    let f = s
        .autopilot()
        .estimator()
        .state(core_types::Timestamp::ZERO)
        .flags;
    assert!(f.supports_attitude_control(), "{f:?}");
    assert!(
        !f.horizontal_position_valid && !f.horizontal_velocity_valid,
        "{f:?}"
    );
    let mut en: f32 = 0.0;
    kos(&mut s, 30.0, |_| {});
    for _ in 0..30 {
        kos(&mut s, 1.0, |_| {});
        en = en.max(egim_hatasi_deg(&s));
    }
    assert!(en < 1.0, "yerde eğim hatası {en:.3}°");
}

#[test]
fn gnss_olmadan_arm_olur_althold_ile_ucar_poshold_reddedilir() {
    let mut s = gnss_siz(42);
    althold_kalk(&mut s, 3.0);
    let mut en_hata: f32 = 0.0;
    let mut konum_bayragi = false;
    kos(&mut s, 4.0, |_| {});
    let hedef = s.truth().altitude_m();
    let mut sapma: f32 = 0.0;
    for _ in 0..20 {
        kos(&mut s, 1.0, |r| {
            sapma = sapma.max((r.truth.altitude_m() - hedef).abs());
            konum_bayragi |= r.outputs.state.flags.horizontal_position_valid;
        });
        en_hata = en_hata.max(egim_hatasi_deg(&s));
    }
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::AltHold,
        "uçuşta moddan düştü"
    );
    assert!(en_hata < 2.0, "uçuşta eğim hatası {en_hata:.3}°");
    assert!(sapma < 0.5, "irtifa sapması {sapma:.3} m");
    assert!(!konum_bayragi, "sahte ölçüm yatay konum bayrağını kaldırdı");
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    let mut red = false;
    kos(&mut s, 0.1, |r| {
        red |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: core_types::RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(red);
    // İniş: tam çubuk aşağı, yere değiş ve disarm.
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    let mut carpma = None;
    kos(&mut s, 15.0, |r| {
        if let Some(v) = r.impact_speed_mps {
            carpma.get_or_insert(v);
        }
    });
    assert!(carpma.expect("yere inmedi") < 2.0);
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

// ------------------------------------------------- PX4 davranış eşliği

#[test]
fn rc_kaybinda_once_hold_rc_donerse_mod_iade_edilir() {
    let mut s = sim(51);
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    let nokta = yatay(s.truth());
    let irtifa = s.truth().altitude_m();
    s.set_rc(None);
    // Hold: 4 s boyunca yerinde ve irtifada kalır.
    let (mut en_yatay, mut en_dikey): (f32, f32) = (0.0, 0.0);
    kos(&mut s, 4.0, |r| {
        en_yatay = en_yatay.max(uzaklik(yatay(&r.truth), nokta));
        en_dikey = en_dikey.max((r.truth.altitude_m() - irtifa).abs());
    });
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    assert!(
        en_yatay < 0.5 && en_dikey < 0.4,
        "Hold: yatay {en_yatay:.2} m, dikey {en_dikey:.2} m"
    );
    // Hold içinde RC döner: önceki mod (PositionHold) iade edilir.
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
    kos(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
}

#[test]
fn rc_kaybinda_hold_sonrasi_eve_doner_rc_donse_de_eylem_surer() {
    let mut s = sim(52);
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    let irtifa = s.truth().altitude_m();
    s.set_rc(None);
    kos(&mut s, 7.0, |_| {});
    // Hold (5 s) bitti, eylem (Return) başladı: dönüş irtifasına tırmanıyor.
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    assert!(
        s.truth().altitude_m() > irtifa + 0.5,
        "tırmanmaya başlamadı"
    );
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
    kos(&mut s, 0.5, |_| {});
    assert_eq!(
        s.autopilot().mode(),
        FlightMode::ReturnToLaunch,
        "eylem iptal edildi"
    );
    // Operatör modu açıkça seçerse kontrolü alır (PX4: modu RC/GCS'ten değiştir).
    s.send_command(Command::SetMode(FlightMode::PositionHold));
    kos(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::PositionHold);
}

#[test]
fn althold_yukseklik_kaybinda_stabilize_e_duser() {
    // GNSS yok (F6): AltHold barometreyle; sonra barometre de kesilir.
    let mut s = gnss_siz(53);
    althold_kalk(&mut s, 3.0);
    kos(&mut s, 3.0, |_| {});
    s.sensors_mut().baro.cfg.common.enabled = false;
    let mut gecis = false;
    kos(&mut s, 3.0, |r| {
        gecis |= r.outputs.mode == FlightMode::Stabilize
    });
    assert!(gecis, "yükseklik kaybında Stabilize'a geçilmedi");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

#[test]
fn uzun_gnss_kaybinda_yonelim_gecerli_kalir() {
    let mut s = sim(54);
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    let mut gecersiz = false;
    let mut en_hata: f32 = 0.0;
    for _ in 0..120 {
        kos(&mut s, 1.0, |r| {
            gecersiz |= !r.outputs.state.flags.supports_attitude_control();
        });
        en_hata = en_hata.max(egim_hatasi_deg(&s));
    }
    assert!(!gecersiz, "2 dakikalık GNSS kaybında yönelim geçersiz oldu");
    // Sürükleme füzyonu öncesi 120 s'de ~8°'ydi (F7 notları); şimdi ~0.3°.
    assert!(en_hata < 1.0, "eğim hatası {en_hata:.2}°");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
    assert!(s.truth().altitude_m() > 3.0);
}

#[test]
fn uzun_gnss_kaybinda_surukleme_hatasi_ve_ruzgarda_sinirli() {
    // Gerçek sürükleme çekirdeğin bildiğinin 5 katı ve 5 m/s rüzgâr:
    // sürükleme füzyonu havaya göre hızı ve yanlış katsayıyı görür.
    let mut s = sim_ile(
        55,
        surukleyen_arac(),
        V3::new(5.0, 0.0, 0.0),
        GustConfig::default(),
    );
    poshold_kalk(&mut s, 5.0);
    kos(&mut s, 3.0, |_| {});
    s.sensors_mut().gnss.cfg.common.enabled = false;
    let mut gecersiz = false;
    let mut en_hata: f32 = 0.0;
    for _ in 0..120 {
        kos(&mut s, 1.0, |r| {
            gecersiz |= !r.outputs.state.flags.supports_attitude_control();
        });
        en_hata = en_hata.max(egim_hatasi_deg(&s));
    }
    assert!(!gecersiz);
    assert!(en_hata < 3.0, "eğim hatası {en_hata:.2}°");
    assert_eq!(s.autopilot().mode(), FlightMode::AltHold);
}

// ------------------------------------------------- Return (RTL)

/// PositionHold'da kalkar, ileri çubukla evden uzaklaşır ve durur.
/// Dönüş: gerçek ev konumu (kalkış noktası).
fn uzaklas(s: &mut Sim, irtifa_m: f32, sure_s: f32) -> [f32; 2] {
    let ev = yatay(s.truth());
    poshold_kalk(s, irtifa_m);
    kos(s, 2.0, |_| {});
    s.set_rc(Some([ORTA, 2000, ORTA, ORTA]));
    kos(s, sure_s, |_| {});
    s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
    kos(s, 4.0, |_| {});
    assert!(
        uzaklik(yatay(s.truth()), ev) > 10.0,
        "evden yeterince uzaklaşmadı"
    );
    ev
}

/// Dönüş boyunca en yüksek irtifa, ilk yere değme konumu ve hızı.
fn donusu_izle(s: &mut Sim, sure_s: f32) -> (f32, Option<([f32; 2], f32)>) {
    let mut en_yuksek: f32 = 0.0;
    let mut temas = None;
    kos(s, sure_s, |r| {
        en_yuksek = en_yuksek.max(r.truth.altitude_m());
        if let Some(v) = r.impact_speed_mps {
            temas.get_or_insert((yatay(&r.truth), v));
        }
    });
    (en_yuksek, temas)
}

#[test]
fn rtl_komutuyla_tirmanir_eve_doner_iner_ve_disarm_olur() {
    let mut s = sim(41);
    let ev = uzaklas(&mut s, 5.0, 3.0);
    s.send_command(Command::ReturnToLaunch);
    kos(&mut s, 0.1, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    let (en_yuksek, temas) = donusu_izle(&mut s, 60.0);
    // 5 m'den başladı: ev + 10 m dönüş irtifasına tırmandı.
    assert!(en_yuksek > 9.3, "dönüş irtifası {en_yuksek:.2} m");
    let (yer, v) = temas.expect("yere inmedi");
    assert!(
        uzaklik(yer, ev) < 1.5,
        "evden {:.2} m uzağa indi",
        uzaklik(yer, ev)
    );
    assert!(v < 1.5, "yere değiş {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn rtl_yuksekteyken_alcalmadan_doner() {
    let mut s = sim(42);
    let ev = uzaklas(&mut s, 14.0, 3.0);
    let baslangic = s.truth().altitude_m();
    s.send_command(Command::ReturnToLaunch);
    // Eve yatay dönüş sırasında irtifa korunmalı.
    let mut en_dusuk = f32::INFINITY;
    let mut adim = 0;
    while uzaklik(yatay(s.truth()), ev) > 2.0 {
        let _ = s.step();
        en_dusuk = en_dusuk.min(s.truth().altitude_m());
        adim += 1;
        assert!(adim < 40_000, "eve dönmedi");
    }
    assert!(
        en_dusuk > baslangic - 0.8,
        "dönüşte alçaldı: {baslangic:.2} → {en_dusuk:.2} m"
    );
}

#[test]
fn rc_kaybinda_hold_sonra_eve_doner() {
    let mut s = sim(43);
    let ev = uzaklas(&mut s, 5.0, 3.0);
    let ayrilis = yatay(s.truth());
    s.set_rc(None);
    // Hold: 5 s boyunca yerinde.
    kos(&mut s, 4.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::SafetyOverride);
    assert!(uzaklik(yatay(s.truth()), ayrilis) < 0.6);
    kos(&mut s, 1.0, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::ReturnToLaunch);
    let (_, temas) = donusu_izle(&mut s, 60.0);
    let (yer, v) = temas.expect("yere inmedi");
    assert!(
        uzaklik(yer, ev) < 1.5,
        "evden {:.2} m uzağa indi",
        uzaklik(yer, ev)
    );
    assert!(v < 1.5, "yere değiş {v:.2} m/s");
    assert_eq!(s.autopilot().mode(), FlightMode::Disarmed);
}

#[test]
fn konum_yokken_rtl_reddedilir() {
    let mut s = gnss_siz(44);
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    kos(&mut s, 0.3, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    s.send_command(Command::ReturnToLaunch);
    let mut red = false;
    kos(&mut s, 0.1, |r| {
        red |= r.outputs.events.iter().any(|(_, e)| {
            e == Event::CommandRejected {
                reason: RejectReason::MissingSensorForMode,
            }
        });
    });
    assert!(red, "RTL konum yokken reddedilmedi");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
}

/// A simulated vehicle of another mass, size and motor thrust; the core
/// keeps its reference model. Inertia follows mass and arm squared.
fn other_vehicle(mass_kg: f32, arm_m: f32, max_thrust_n: f32) -> QuadParams {
    let r = QuadParams::quad_x_2kg();
    let k = (mass_kg / r.mass_kg) * (arm_m / r.arm_m) * (arm_m / r.arm_m);
    QuadParams {
        mass_kg,
        arm_m,
        max_thrust_n,
        inertia_kgm2: V3::new(0.02 * k, 0.02 * k, 0.04 * k),
        yaw_moment_per_thrust_m: r.yaw_moment_per_thrust_m * arm_m / r.arm_m,
        ..r
    }
}

/// The core keeps its 2 kg reference model; nobody told it the mass, the
/// size or the motor thrust of the vehicle. It learns the thrust gain in
/// flight (as PX4 and ArduPilot learn a hover throttle), so a height mode
/// works on all of these. Before the gain was learned and before a
/// touchdown had to survive a thrust ramp, AltHold cut the motors in the
/// air at thrust-to-weight 3.6 and ran away to 90 m at 6.5.
#[test]
fn vehicles_the_model_does_not_describe_fly_and_land_in_althold() {
    for (name, mass, arm, thrust) in [
        ("reference", 2.0f32, 0.25f32, 12.0f32),
        ("weak, thrust-to-weight 1.6", 2.0, 0.25, 8.0),
        ("strong, thrust-to-weight 4.9", 2.0, 0.25, 24.0),
        ("5 inch, 0.6 kg, thrust-to-weight 6.1", 0.6, 0.11, 9.0),
        ("3 inch, 0.25 kg, thrust-to-weight 6.5", 0.25, 0.065, 4.0),
        ("heavy, 4 kg, thrust-to-weight 2.0", 4.0, 0.35, 20.0),
    ] {
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 14,
            quad: other_vehicle(mass, arm, thrust),
            ..SimConfig::default()
        });
        s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
        kos(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        kos(&mut s, 0.5, |_| {});
        s.send_command(Command::SetMode(FlightMode::AltHold));
        // Take off from the ground in AltHold: the worst case, nothing
        // learned yet.
        s.set_rc(Some([ORTA, ORTA, 1650, ORTA]));
        let mut n = 0;
        while s.truth().altitude_m() < 3.0 {
            let _ = s.step();
            n += 1;
            assert!(n < 20_000, "{name}: did not reach 3 m in 20 s");
        }
        s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
        let mut top: f32 = 0.0;
        kos(&mut s, 4.0, |r| top = top.max(r.truth.altitude_m()));
        assert!(top < 3.5, "{name}: overshoot to {top:.2} m");
        let hold = s.truth().altitude_m();
        assert!(hold > 2.5, "{name}: sank to {hold:.2} m");
        let mut dev: f32 = 0.0;
        kos(&mut s, 5.0, |r| {
            dev = dev.max((r.truth.altitude_m() - hold).abs())
        });
        assert!(dev < 0.15, "{name}: height wanders {dev:.3} m");
        // What was learned is the vehicle's thrust-to-weight over the model's.
        let truth = (4.0 * thrust / mass) / (4.0 * 12.0 / 2.0);
        let gain = s.autopilot().thrust_gain();
        assert!(
            (gain / truth - 1.0).abs() < 0.1,
            "{name}: gain {gain:.2}, vehicle {truth:.2}"
        );
        // The attitude loop does not mind the size either.
        s.set_rc(Some([1700, ORTA, ORTA, ORTA]));
        kos(&mut s, 1.5, |_| {});
        let roll = roll_deg(s.truth()).abs();
        assert!((10.0..13.5).contains(&roll), "{name}: roll {roll:.1} deg");
        s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
        kos(&mut s, 2.0, |_| {});
        // Down with the stick: lands, and the touchdown does not teach the
        // gain anything (the ground, not the motors, carries the vehicle).
        s.set_rc(Some([ORTA, ORTA, 1100, ORTA]));
        let mut i = 0;
        while s.autopilot().mode() != FlightMode::Disarmed {
            let _ = s.step();
            i += 1;
            assert!(i < 20_000, "{name}: did not land and disarm in 20 s");
        }
        assert!(s.truth().altitude_m() < 0.05, "{name}: disarmed in the air");
        let after = s.autopilot().thrust_gain();
        assert!(
            (after / gain - 1.0).abs() < 0.1,
            "{name}: touchdown moved the gain {gain:.2} -> {after:.2}"
        );
    }
}

/// One firmware, every frame (ADR-0016): the core is told the frame, the
/// simulator flies that geometry. Each takes off in AltHold from the
/// ground, holds height, follows a roll step and lands.
#[test]
fn every_frame_takes_off_holds_height_and_lands() {
    for code in 0..6u8 {
        let mut s = Sim::new(SimConfig {
            duration_s: 0.0,
            seed: 21,
            quad: QuadParams {
                frame: code,
                ..QuadParams::quad_x_2kg()
            },
            ..SimConfig::default()
        });
        s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
        kos(&mut s, 5.0, |_| {});
        s.send_command(Command::Arm);
        kos(&mut s, 0.5, |_| {});
        s.send_command(Command::SetMode(FlightMode::AltHold));
        s.set_rc(Some([ORTA, ORTA, 1650, ORTA]));
        let mut n = 0;
        while s.truth().altitude_m() < 3.0 {
            let _ = s.step();
            n += 1;
            assert!(n < 20_000, "frame {code}: did not reach 3 m");
        }
        s.set_rc(Some([ORTA, ORTA, ORTA, ORTA]));
        kos(&mut s, 4.0, |_| {});
        let hold = s.truth().altitude_m();
        let mut dev: f32 = 0.0;
        let mut tilt: f32 = 0.0;
        kos(&mut s, 5.0, |r| {
            dev = dev.max((r.truth.altitude_m() - hold).abs());
            tilt = tilt.max(egim_deg(&r.truth));
        });
        assert!(dev < 0.15, "frame {code}: height wanders {dev:.3} m");
        assert!(tilt < 3.0, "frame {code}: tilt {tilt:.2} deg in hover");
        s.set_rc(Some([1700, ORTA, ORTA, ORTA]));
        kos(&mut s, 1.5, |_| {});
        let roll = roll_deg(s.truth()).abs();
        assert!((10.0..13.5).contains(&roll), "frame {code}: roll {roll:.1}");
        s.set_rc(Some([ORTA, ORTA, 1100, ORTA]));
        let mut i = 0;
        while s.autopilot().mode() != FlightMode::Disarmed {
            let _ = s.step();
            i += 1;
            assert!(i < 20_000, "frame {code}: did not land");
        }
        assert!(s.truth().altitude_m() < 0.05);
    }
}

/// A pilot in the loop for Stabilize: the throttle stick around `base_us`,
/// asking a climb rate towards `target_m` (at most 0.4 m/s down), as a
/// hand on the stick does.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "a stick value in 1000..=2000"
)]
fn pilot_throttle(b: &BodyState, base_us: f32, target_m: f32) -> u16 {
    let v_sp = (1.5 * (target_m - b.altitude_m())).clamp(-0.4, 0.25);
    let up = -b.vel_ned_mps.z;
    (base_us + 100.0 * (v_sp - up)).clamp(1000.0, 2000.0) as u16
}

/// A small, strong quad (thrust-to-weight 6.5) hovers at about 15 % stick;
/// the core's reference model reads that as far below hover. Before the
/// thrust gain was learned, a level hover in Stabilize was "wants down and
/// still" and latched `landed` in the air within 300 ms, and a gentle
/// take-off never left `landed` at all: no torque, no gain learning, and
/// the vehicle fell over at 1 m. Manual throttle now needs the stick at the
/// bottom to land, and a climb or a rise to take off.
#[test]
fn stabilize_hover_at_a_low_stick_keeps_torque_and_a_real_landing_is_seen() {
    let mut s = Sim::new(SimConfig {
        duration_s: 0.0,
        seed: 31,
        quad: other_vehicle(0.25, 0.065, 4.0),
        ..SimConfig::default()
    });
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    kos(&mut s, 5.0, |_| {});
    s.send_command(Command::Arm);
    kos(&mut s, 0.5, |_| {});
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Hover stick: weight over full thrust, 2.45 N / 16 N.
    let hover_us = 1000.0 + 1000.0 * (0.25 * 9.806_65) / 16.0;
    // A gentle take-off (0.25 m/s, below the old 0.3 m/s take-off
    // threshold) to a level hover at 1 m, nothing learned: the stick never
    // reaches what the reference model calls hover.
    let mut zero_torque = 0;
    let mut tilt: f32 = 0.0;
    let mut low: f32 = f32::MAX;
    for i in 0..8000 {
        let thr = pilot_throttle(s.truth(), hover_us, 1.0);
        s.set_rc(Some([ORTA, ORTA, thr, ORTA]));
        let r = s.step();
        let airborne = r.truth.altitude_m() > 0.05;
        zero_torque +=
            usize::from(airborne && r.outputs.demanded_wrench.torque_nm.max_abs() == 0.0);
        tilt = tilt.max(egim_deg(&r.truth));
        if i > 2000 {
            low = low.min(r.truth.altitude_m());
        }
    }
    assert_eq!(zero_torque, 0, "landed latched in the air");
    assert!(tilt < 5.0, "tilt {tilt:.1} deg in hover");
    assert!(low > 0.3, "sank to {low:.2} m");
    assert_eq!(s.autopilot().mode(), FlightMode::Stabilize);
    // Down gently to the ground, then the stick to the bottom: landed.
    let mut n = 0;
    while !s.truth().on_ground {
        let thr = pilot_throttle(s.truth(), hover_us, -1.0);
        s.set_rc(Some([ORTA, ORTA, thr, ORTA]));
        let _ = s.step();
        n += 1;
        assert!(n < 20_000, "did not come down");
    }
    s.set_rc(Some([ORTA, ORTA, GAZ_ALT, ORTA]));
    let mut landed = false;
    kos(&mut s, 3.0, |r| {
        landed = r.outputs.demanded_wrench.torque_nm.max_abs() == 0.0;
    });
    assert!(landed, "a real landing was not detected");
    assert!(s.truth().on_ground);
}

/// Stabilize to Manual in the air: the INDI torque filter keeps its trim
/// (a weak motor needs a steady torque), so the switch gives no step.
#[test]
fn stabilize_to_manual_in_the_air_gives_no_torque_step() {
    let mut q = QuadParams::quad_x_2kg();
    q.thrust_scale[0] = 0.85;
    let mut s = sim_ile(32, q, V3::ZERO, GustConfig::default());
    kalk(&mut s, 3.0);
    kos(&mut s, 3.0, |_| {});
    let mut before = core_types::Vec3::ZERO;
    kos(&mut s, 0.05, |r| {
        before = r.outputs.demanded_wrench.torque_nm
    });
    assert!(before.max_abs() > 0.05, "no trim torque: {before:?}");
    s.send_command(Command::SetMode(FlightMode::Manual));
    let mut step: f32 = 0.0;
    kos(&mut s, 0.05, |r| {
        assert_eq!(r.outputs.mode, FlightMode::Manual);
        step = step.max((r.outputs.demanded_wrench.torque_nm - before).max_abs());
    });
    assert!(
        step < 0.3 * before.max_abs(),
        "torque step {step:.3} N m from {before:?}"
    );
}
