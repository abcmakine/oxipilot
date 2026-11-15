// SPDX-License-Identifier: GPL-3.0-or-later
//! Kestirimcinin SITL'de gerçek duruma (ground truth) karşı doğrulanması.
//!
//! Senaryolar: yerde durağan, sabit motorla hover (kontrolcü yok: motorlar
//! `set_motor_override` ile hover komutunda tutulur), hover'dan serbest
//! düşüş. Her senaryoda yönelim, hız ve konum hatası; uzun durağan koşuda
//! bias yakınsaması ölçülür. Sınırlar sensör modellerinin gürültüsüne göre
//! seçilmiştir (GNSS 0.5 m / 0.1 m/s, baro 3 Pa ≈ 0.25 m).
//!
//! Eğim sınırı 1°'dir: ivmeye maruz kalmayan (durağan/hover) araçta yatay
//! ivmeölçer bias'ı eğimden ayırt edilemez (gözlemlenemez yön), sim'in açılış
//! bias'ı σ = 0.05 m/s² ise eksen başına ~0.3° eğim hatası demektir. Bu bir
//! filtre hatası değil, ölçüm düzeninin sınırıdır.
//!
//! Manyetik sapma (declination) çekirdekte henüz parametre değildir (Faz 1,
//! parametre tablosu). Sim'in varsayılan alanı ~4.4° sapmalıdır; doğruluk
//! testleri sapmasız alan kullanır, sapmanın etkisi ayrı bir testte
//! belgelenir.

use super::*;
use core_math::QuatExt;
use core_types::{Event, Quat};

const SAPMASIZ_ALAN: V3 = V3::new(0.26, 0.0, 0.37);

/// Bir adımın kestirim hataları.
#[derive(Clone, Copy, Debug, Default)]
struct Hata {
    /// Toplam yönelim hatası, rad.
    yonelim: f32,
    /// Eğim (roll/pitch) hatası, rad.
    egim: f32,
    /// Yaw hatası, rad.
    yaw: f32,
    /// Hız hatası (sonsuz norm), m/s.
    hiz: f32,
    /// Konum hatası (sonsuz norm), m; GNSS orijini kurulmadan önce `None`.
    konum: Option<f32>,
}

fn quat(q: sim_physics::Quat) -> Quat {
    Quat::new(q.w, q.x, q.y, q.z)
}

/// Kestirimi gerçek durumla karşılaştırır. Kestirimcinin yerel NED
/// orijini (ilk GNSS çözümünde sabitlenir) sim orijininden farklıdır; gerçek
/// konum kestirimci çerçevesine taşınarak karşılaştırılır.
#[allow(clippy::cast_precision_loss, reason = "orijin farkları küçük")]
fn hata(rec: &StepRecord, origin: &GeoOrigin) -> Hata {
    let s = &rec.outputs.state;
    let gq = quat(rec.truth.att);
    let ge = gq.to_euler();
    let ke = s.att.to_euler();
    let egim = Quat::from_euler(ge.x, ge.y, 0.0).angle_to(Quat::from_euler(ke.x, ke.y, 0.0));
    let konum = (s.origin_lat_1e7 != 0).then(|| {
        let m_per_lat = 6_378_137.0 * core::f32::consts::PI / 180.0 * 1e-7;
        let lat0 = origin.lat_1e7 as f32 * 1e-7 * core::f32::consts::PI / 180.0;
        let d = Vec3::new(
            (s.origin_lat_1e7 - origin.lat_1e7) as f32 * m_per_lat,
            (s.origin_lon_1e7 - origin.lon_1e7) as f32 * m_per_lat * lat0.cos(),
            -((s.origin_alt_mm - origin.alt_mm) as f32) * 1e-3,
        );
        let p = rec.truth.pos_ned_m;
        (Vec3::new(p.x, p.y, p.z) - d - s.pos_ned_m).max_abs()
    });
    let v = rec.truth.vel_ned_mps;
    Hata {
        yonelim: s.att.angle_to(gq),
        egim,
        yaw: core_math::ext::wrap_pi(ke.z - ge.z).abs(),
        hiz: (Vec3::new(v.x, v.y, v.z) - s.vel_ned_mps).max_abs(),
        konum,
    }
}

/// Belirli bir zaman aralığındaki en kötü hatalar.
#[derive(Clone, Copy, Debug, Default)]
struct EnKotu {
    h: Hata,
    gecersiz_bayrak: u32,
}

impl EnKotu {
    fn ekle(&mut self, e: Hata, rec: &StepRecord) {
        self.h.yonelim = self.h.yonelim.max(e.yonelim);
        self.h.egim = self.h.egim.max(e.egim);
        self.h.yaw = self.h.yaw.max(e.yaw);
        self.h.hiz = self.h.hiz.max(e.hiz);
        self.h.konum = Some(
            self.h
                .konum
                .unwrap_or(0.0)
                .max(e.konum.unwrap_or(f32::INFINITY)),
        );
        let f = rec.outputs.state.flags;
        self.gecersiz_bayrak += u32::from(!(f.supports_position_control() && f.heading_valid));
    }
}

fn iraksama_say(rec: &StepRecord) -> u32 {
    u32::from(
        rec.outputs
            .events
            .iter()
            .any(|(_, e)| e == Event::EstimatorDiverged),
    )
}

fn sim(alt: f32, seed: u64) -> Sim {
    let mut s = Sim::new(SimConfig {
        initial_alt_m: alt,
        seed,
        ..SimConfig::default()
    });
    s.sensors_mut().mag.cfg.earth_field_ned_gauss = SAPMASIZ_ALAN;
    s
}

/// Motorları hover hızında başlatır ve orada sabitler.
fn hover(s: &mut Sim) {
    let h = s.vehicle().hover_command(&Environment::default());
    s.vehicle_mut().set_motor_speeds(&[h; 4]);
    s.set_motor_override(Some([h, h, h, h, 0.0, 0.0, 0.0, 0.0]));
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "test süreleri"
)]
fn adim(s: f32) -> u64 {
    (s * 1000.0) as u64
}

#[test]
fn yerde_duragan_yonelim_hiz_konum_dogru_bias_yakinsar() {
    let mut s = sim(0.0, 11);
    let mut ek = EnKotu::default();
    let mut iraksama = 0;
    let mut son = None;
    for k in 0..adim(60.0) {
        let rec = s.step();
        iraksama += iraksama_say(&rec);
        // İlk 10 s yakınsama payı.
        if k >= adim(10.0) {
            ek.ekle(hata(&rec, &s.cfg.origin), &rec);
        }
        son = Some(rec);
    }
    let son = son.expect("koşu boş değil");
    assert_eq!(iraksama, 0);
    assert_eq!(
        ek.gecersiz_bayrak, 0,
        "yakınsamadan sonra bayraklar geçerli kalmalı"
    );
    let h = ek.h;
    assert!(h.egim < 1.0f32.to_radians(), "{h:?}");
    assert!(h.yaw < 2.0f32.to_radians(), "{h:?}");
    assert!(h.hiz < 0.15, "{h:?}");
    assert!(h.konum.is_some_and(|p| p < 1.0), "{h:?}");

    let bg = s.sensors_mut().imu.true_gyro_bias();
    let ba = s.sensors_mut().imu.true_accel_bias();
    let st = son.outputs.state;
    let eg = st.gyro_bias_rps - Vec3::new(bg.x, bg.y, bg.z);
    assert!(
        eg.max_abs() < 1.5e-3,
        "gyro bias hatası {eg:?} (gerçek {bg:?})"
    );
    // Durağanken yalnızca düşey ivme bias'ı gözlemlenebilir.
    assert!(
        (st.accel_bias_mps2.z - ba.z).abs() < 0.03,
        "{:?} vs {ba:?}",
        st.accel_bias_mps2
    );
}

#[test]
fn sabit_motorla_hover_yonelim_hiz_konum_dogru() {
    let mut s = sim(20.0, 5);
    hover(&mut s);
    let mut ek = EnKotu::default();
    let mut iraksama = 0;
    for k in 0..adim(30.0) {
        let rec = s.step();
        iraksama += iraksama_say(&rec);
        if k >= adim(10.0) {
            ek.ekle(hata(&rec, &s.cfg.origin), &rec);
        }
    }
    // Hover açık çevrimdir: araç havada kalmış olmalı ki senaryo anlamlı olsun.
    assert!(s.truth().altitude_m() > 15.0, "{}", s.truth().altitude_m());
    assert_eq!(iraksama, 0);
    assert_eq!(ek.gecersiz_bayrak, 0);
    let h = ek.h;
    assert!(h.egim < 1.0f32.to_radians(), "{h:?}");
    assert!(h.yaw < 2.0f32.to_radians(), "{h:?}");
    assert!(h.hiz < 0.2, "{h:?}");
    assert!(h.konum.is_some_and(|p| p < 1.2), "{h:?}");
}

#[test]
fn hoverdan_serbest_dususte_kestirim_izler() {
    let mut s = sim(60.0, 9);
    hover(&mut s);
    let kes = adim(10.0);
    let mut ek = EnKotu::default();
    let mut dusus_adimi = 0;
    let mut iraksama = 0;
    for k in 0..adim(20.0) {
        if k == kes {
            s.set_motor_override(Some([0.0; 8]));
        }
        let rec = s.step();
        iraksama += iraksama_say(&rec);
        if rec.truth.on_ground || rec.impact_speed_mps.is_some() {
            break;
        }
        // Motorlar yavaşlarken (yarım saniye) geçiş; sonra düşüş.
        if k >= kes + 500 {
            ek.ekle(hata(&rec, &s.cfg.origin), &rec);
            dusus_adimi += 1;
        }
    }
    assert!(dusus_adimi > 2000, "düşüş en az 2 s sürmeli: {dusus_adimi}");
    assert_eq!(iraksama, 0);
    let h = ek.h;
    assert!(h.yonelim < 1.5f32.to_radians(), "{h:?}");
    assert!(h.hiz < 0.5, "{h:?}");
    assert!(h.konum.is_some_and(|p| p < 2.0), "{h:?}");
}

#[test]
fn ayni_tohum_ayni_kestirim() {
    let kos = |seed| {
        let mut s = sim(20.0, seed);
        hover(&mut s);
        let mut v = Vec::new();
        for _ in 0..adim(5.0) {
            v.push(s.step().outputs.state);
        }
        v
    };
    let a = kos(4);
    assert!(a.last().is_some_and(|s| s.flags.initialized));
    assert_eq!(a, kos(4));
    assert_ne!(a, kos(5));
}

#[test]
fn sapma_parametresi_yoksa_yaw_sapma_kadar_kayar() {
    // Sim'in varsayılan alanı (0.26, 0.02, 0.37): ~4.4° doğu sapması.
    // Çekirdek sapmayı henüz bilmiyor; yaw hatası bu açıya oturmalı, ama
    // filtre ıraksamamalı ve eğim etkilenmemeli.
    let mut s = Sim::new(SimConfig {
        seed: 3,
        ..SimConfig::default()
    });
    let sapma = 0.02f32.atan2(0.26);
    let mut son = Hata::default();
    let mut iraksama = 0;
    for _ in 0..adim(20.0) {
        let rec = s.step();
        iraksama += iraksama_say(&rec);
        son = hata(&rec, &s.cfg.origin);
    }
    assert_eq!(iraksama, 0);
    assert!(
        (son.yaw - sapma).abs() < 1.5f32.to_radians(),
        "{son:?}, sapma {sapma}"
    );
    assert!(son.egim < 0.5f32.to_radians(), "{son:?}");
}
