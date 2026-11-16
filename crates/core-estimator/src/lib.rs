// SPDX-License-Identifier: GPL-3.0-or-later
//! InEKF tabanlı durum kestirimi ve ölçüm modelleri.
//!
//! # Model
//!
//! Durum `X = (R, v, p) ∈ SE₂(3)` (gövdeden NED'e yönelim, NED hız, yerel NED
//! konum) ve IMU bias'ları `b_g, b_a`. Sürekli zaman dinamiği:
//!
//! ```text
//! Ṙ = R (ω̃ - b_g - n_g)^      v̇ = R (ã - b_a - n_a) + g      ṗ = v
//! ```
//!
//! # Sağ-değişmez hata (neden sağ)
//!
//! Hata `η = X̂·X⁻¹ ≈ I + ξ^`, `ξ = (ξ_R, ξ_v, ξ_p)`; bias hatası `ζ = b̂ - b`.
//! Bileşenler: `η_R = R̂Rᵀ`, `η_v = v̂ - η_R v`, `η_p = p̂ - η_R p`. Türetim:
//!
//! ```text
//! d/dt η_R = R̂ (b - b̂ + n_g)^ Rᵀ        ⇒ ξ̇_R = -R̂ ζ_g (+ R̂ n_g)
//! d/dt η_v = R̂(ã-b̂_a) - η_R R(ã-b_a-n_a) + (I - η_R) g - η̇_R v
//!          (η_R R = R̂ kullanılarak)   ⇒ ξ̇_v = g^ ξ_R - v̂^R̂ ζ_g - R̂ ζ_a
//! d/dt η_p = η_v - η̇_R p              ⇒ ξ̇_p = ξ_v - p̂^R̂ ζ_g
//! ```
//!
//! Sağ-değişmez seçimin gerekçesi:
//! 1. Bias'sız çekirdek blokta `A` yalnızca `g`'ye bağlıdır; yörüngeye ve
//!    kestirime bağlı değildir. Kestirim ne kadar kötü olursa olsun Jacobian
//!    "yanlış noktada" alınmaz — klasik EKF'nin yaw tutarsızlığının kaynağı
//!    ortadan kalkar (Barrau & Bonnabel 2017, gözlemlenemeyen yaw yönü
//!    filtre tarafından otomatik korunur).
//! 2. Hata dünya çerçevesindedir: gözlemlenemeyen yön (manyetometresiz yaw)
//!    tam olarak dünya z ekseni etrafındaki dönme olarak `ξ_R,z`'de durur;
//!    eğim (`ξ_R,x/y`) ve yaw kovaryansları doğrudan okunur ve bayraklar
//!    bunlardan hesaplanır.
//! 3. Dünya çerçevesinde bilinen bir vektörün gövdede ölçümü (manyetometre,
//!    gelecekte yerçekimi yönü) sağ-değişmez gözlemdir; ölçüm Jacobian'ı
//!    sabittir.
//!
//! Bedeli: dünya çerçevesindeki GNSS konum/hız ölçümleri sol-değişmez
//! gözlemdir, Jacobian'ları `p̂^`, `v̂^` ile duruma bağlıdır. Bu yalnızca
//! "ideal InEKF" özelliğini bu iki güncellemede kaybettirir; hata yine
//! standart EKF'den küçüktür. Bias'lar da (bilinen "imperfect InEKF"
//! durumu) `A`'ya `v̂^R̂`, `p̂^R̂` terimleriyle durum bağımlılığı getirir.
//!
//! # Ölçümler (`r = H·ξ + gürültü` biçiminde)
//!
//! ```text
//! GNSS konum : r = p̂ - y         H = [-p̂^  0  I  0  0]
//! GNSS hız   : r = v̂ - y         H = [-v̂^  I  0  0  0]
//! Barometre  : r = p̂_z - z_baro  GNSS konum H'nin 3. satırı
//! Manyetometre (yalnızca yön):
//!              r = ψ(R̂·m̃) - δ    H = [e_zᵀ 0 0 0 0]
//! ```
//!
//! `p̂ - p ≈ ξ_p - p̂^ξ_R` ilişkisi `η_p` tanımından birinci mertebede çıkar.
//! Manyetometrenin eğime kuplajı (`m_D/m_N` oranıyla) bilinçli olarak
//! sıfırlanmıştır: manyetik bozulma roll/pitch'i bozmasın; eğim IMU + GNSS
//! ile gözlemlenir. `δ` sapma (declination) açısıdır.
//!
//! Güncellemeler sıralı skaler olarak yapılır (matris tersi yok), her biri
//! Joseph biçiminde (`P = (I-KH)P(I-KH)ᵀ + KσKᵀ`) ve kovaryans her adımda
//! simetrikleştirilir. Her skaler bir χ² kapısından geçer
//! (`r² ≤ γ²·S`); kapıyı geçemeyen ölçüm reddedilir. Düzeltme sola uygulanır:
//! `X⁺ = Exp(-δ)·X̂`.
//!
//! # Sağlık ve ıraksama
//!
//! Durum veya kovaryans sonlu değilse, kovaryans köşegeni negatifse veya
//! fiziksel sınırları aşarsa filtre **ıraksamış** sayılır: rapor
//! `diverged` döner (çekirdek `Event::EstimatorDiverged` üretir) ve filtre
//! sıfırdan başlatılmaya döner. GNSS konumu uzun süre (varsayılan 5 s)
//! sürekli reddedilirse konum/hız GNSS'e sıfırlanır; bu da ıraksama olarak
//! raporlanır (filtre kendi ölçümüyle çelişiyordu).
//!
//! # Başlatma
//!
//! Araç durağanken (gyro küçük, ivme ≈ g) belirli bir süre IMU ortalaması
//! alınır: eğim ivmeden, yaw manyetometreden, gyro bias'ı gyro
//! ortalamasından. Yerel NED başlangıcı başlatma noktasıdır; ilk GNSS
//! çözümünde enlem/boylam/yükseklik orijini, o anki kestirimi değiştirmeyecek
//! biçimde sabitlenir.
//!
//! Bu modül sıfırdan yazılmıştır; referans implementasyonlardan kod
//! alınmamıştır (`docs/lisanslama.md` §3). Kaynak: yalnızca yayımlanmış
//! matematik (Barrau & Bonnabel, "The Invariant Extended Kalman Filter as a
//! Stable Observer", 2017; Hartley vd., "Contact-Aided Invariant Extended
//! Kalman Filtering for Robot State Estimation", 2020) ve yukarıdaki türetim.
#![no_std]
#![forbid(clippy::mem_forget)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod nav;

use core_math::ext::wrap_pi;
use core_math::{Mat3, QuatExt, Vec3Ext};
use core_types::{
    BaroSample, GnssFix, ImuSample, Inputs, MagSample, Quat, State, StateFlags, Timestamp, Vec3,
};
use nav::{Cov, IBA, IBG, IP, IR, IV, N, Nav};

/// Kestirimci yapılandırması.
///
/// Gürültü yoğunlukları sürekli zaman birimindedir; örnekleme hızından
/// bağımsızdır. Varsayılanlar tipik bir MEMS IMU'nun (ICM-42688 sınıfı)
/// veri sayfası değerlerinin ~2 katıdır: model hatasına pay bırakır.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EstimatorConfig {
    /// Yer çekimi, m/s².
    pub gravity_mps2: f32,
    /// Jiroskop beyaz gürültü yoğunluğu, rad/s/√Hz.
    pub gyro_noise_density: f32,
    /// İvmeölçer beyaz gürültü yoğunluğu, m/s²/√Hz.
    pub accel_noise_density: f32,
    /// Jiroskop bias rastgele yürüyüşü, rad/s/√s.
    pub gyro_bias_walk: f32,
    /// İvmeölçer bias rastgele yürüyüşü, m/s²/√s.
    pub accel_bias_walk: f32,
    /// Barometre yükseklik gürültüsü (1σ), m.
    pub baro_noise_m: f32,
    /// Manyetometre yön gürültüsü (1σ), rad.
    pub mag_heading_noise_rad: f32,
    /// Manyetik sapma (declination), rad, doğuya pozitif. Faz 1'de
    /// parametre tablosundan gelecek.
    pub mag_declination_rad: f32,
    /// GNSS konum gürültüsünün alt sınırı, m (alıcının bildirdiği doğruluk
    /// bundan küçükse bu kullanılır).
    pub gnss_pos_noise_min_m: f32,
    /// GNSS hız gürültüsünün alt sınırı, m/s.
    pub gnss_vel_noise_min_mps: f32,
    /// Yenilik (innovation) kapısı, σ cinsinden.
    pub gate_sigma: f32,
    /// Başlatma için gereken durağan süre, µs.
    pub init_duration_us: i64,
    /// Bundan uzun IMU boşluğu entegre edilmez, µs.
    pub max_imu_gap_us: i64,
    /// Bir ölçüm bu süre gelmezse ilgili bayrak düşer, µs.
    pub sensor_timeout_us: i64,
    /// GNSS konumu bu süre boyunca sürekli reddedilirse konum sıfırlanır, µs.
    pub gnss_reset_after_us: i64,
    /// Yardımcı ölçüm yokken (GNSS konum/hız gelmiyor) uçuşta son konuma
    /// uygulanan sabit konum sahte ölçümünün gürültüsü (1σ), m. Büyük tutulur:
    /// amaç konumu bilmek değil, hızın sınırsız kaymasını önleyip eğimi
    /// gözlemlenebilir tutmaktır.
    pub no_aid_pos_noise_m: f32,
    /// Yardımcı ölçüm yokken, yerde ve durağanken sıfır hız sahte ölçümünün
    /// gürültüsü (1σ), m/s.
    pub zupt_vel_noise_mps: f32,
    /// Sahte ölçümlerin uygulanma periyodu, µs. Her adımda uygulanırsa
    /// etkin belirsizlik yapılandırılandan çok küçük olurdu.
    pub pseudo_period_us: i64,
    /// Durağan sayılmak için IMU'nun bu süre durağan kalması gerekir, µs.
    pub still_confirm_us: i64,
    /// Multikopter sürükleme katsayısı / kütle, 1/s (0: sürükleme füzyonu
    /// kapalı). Çekirdek araç eklentisinden doldurur.
    pub drag_coeff_per_s: f32,
    /// Sürükleme füzyonunda ortalanmış yatay özgül kuvvetin gürültüsü
    /// (model hatası dahil, 1σ), m/s².
    pub drag_noise_mps2: f32,
    /// Manyetometre bu süre kesintisiz reddedilirse yön ona sıfırlanır, µs.
    pub mag_reset_after_us: i64,
    /// Jiroskop ölçüm aralığı, rad/s (her eksen). Bunu aşan örnekte o anki
    /// dönüş bilinmez.
    pub gyro_range_rps: f32,
    /// Doymuş her jiroskop örneğinde yönelim varyansına eklenen, rad (1σ).
    pub gyro_saturation_att_sd_rad: f32,
    /// Covariance prediction every this many IMU samples (ADR-0012); the
    /// state itself is propagated on every sample. 1 = every sample. A
    /// fusion uses the covariance as last predicted (at most this many
    /// samples old), and a step with a fusion postpones the prediction to
    /// the next step, so the two costs never add up in one step.
    pub cov_every_n_imu: u8,
}

impl EstimatorConfig {
    /// Multikopter varsayılanı.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            gravity_mps2: 9.806_65,
            gyro_noise_density: 2e-4,
            accel_noise_density: 2e-3,
            gyro_bias_walk: 2e-4,
            accel_bias_walk: 2e-3,
            baro_noise_m: 0.5,
            mag_heading_noise_rad: 0.05,
            mag_declination_rad: 0.0,
            gnss_pos_noise_min_m: 0.3,
            gnss_vel_noise_min_mps: 0.05,
            gate_sigma: 5.0,
            init_duration_us: 200_000,
            max_imu_gap_us: 50_000,
            sensor_timeout_us: 1_000_000,
            gnss_reset_after_us: 5_000_000,
            no_aid_pos_noise_m: 10.0,
            zupt_vel_noise_mps: 0.2,
            pseudo_period_us: 100_000,
            still_confirm_us: 500_000,
            drag_coeff_per_s: 0.0,
            drag_noise_mps2: 0.02,
            mag_reset_after_us: 5_000_000,
            gyro_range_rps: 35.0,
            gyro_saturation_att_sd_rad: 0.3,
            cov_every_n_imu: 4,
        }
    }
}

impl Default for EstimatorConfig {
    fn default() -> Self {
        Self::multirotor_default()
    }
}

/// Bir `update` çağrısının raporu.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Report {
    /// Filtre bu adımda ıraksadı (ve sıfırlandı).
    pub diverged: bool,
    /// Yön bu adımda manyetometreye sıfırlandı.
    pub heading_reset: bool,
}

/// Başlatma birikimi: durağan pencere boyunca IMU ortalaması.
#[derive(Clone, Copy, PartialEq, Debug)]
struct InitAccum {
    start: Option<Timestamp>,
    acc_sum: Vec3,
    gyro_sum: Vec3,
    n: u32,
}

impl InitAccum {
    const EMPTY: Self = Self {
        start: None,
        acc_sum: Vec3::ZERO,
        gyro_sum: Vec3::ZERO,
        n: 0,
    };
}

use core_types::geo::LocalOrigin as Origin;

/// Barometrik yükseklik (ISA, deniz seviyesi standart), m. Basınç
/// geçersizse `None`.
fn baro_altitude_m(pressure_pa: f32) -> Option<f32> {
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return None;
    }
    let h = (1.0 - libm::powf(pressure_pa / 101_325.0, 1.0 / 5.255_88)) / 2.255_77e-5;
    h.is_finite().then_some(h)
}

fn sat_i32(v: i64) -> i32 {
    i32::try_from(v).unwrap_or(if v < 0 { i32::MIN } else { i32::MAX })
}

/// SE₂(3) üzerinde sağ-değişmez genişletilmiş Kalman filtresi.
///
/// Tüm durum bu yapının içindedir (`static` yok, tahsis yok); boyutu ~1.1 KB,
/// çoğu 15×15 kovaryans.
#[derive(Clone, Debug)]
pub struct Estimator {
    cfg: EstimatorConfig,
    nav: Nav,
    cov: Cov,
    running: bool,
    init: InitAccum,
    last_imu_t: Option<Timestamp>,
    gyro_raw: Vec3,
    /// Accelerometer calibration: `(raw - offset) * scale` per axis.
    accel_offset: Vec3,
    accel_scale: Vec3,
    last_mag: Option<Vec3>,
    baro_ref_m: Option<f32>,
    last_baro_m: Option<f32>,
    origin: Option<Origin>,
    t_mag: Option<Timestamp>,
    t_vert: Option<Timestamp>,
    t_gnss_pos: Option<Timestamp>,
    t_gnss_vel: Option<Timestamp>,
    gnss_reject_since: Option<Timestamp>,
    /// Çağıranın bildirdiği "araç yerde" ipucu (disarm veya iniş tespiti).
    ground_hint: bool,
    /// IMU'nun kesintisiz durağan olduğu ilk an.
    still_since: Option<Timestamp>,
    /// Yardımcı ölçüm yokken sabit konum referansı (yatay).
    no_aid_ref: Option<Vec3>,
    /// Son sahte ölçüm anı.
    t_pseudo: Option<Timestamp>,
    /// Sürükleme füzyonu için son periyottaki yatay özgül kuvvet toplamı.
    acc_xy_sum: [f32; 2],
    acc_n: u32,
    /// Manyetometrenin kesintisiz reddedildiği ilk an.
    mag_reject_since: Option<Timestamp>,
    /// State at the start of the covariance interval not yet predicted.
    cov_from: Nav,
    /// Length of that interval, s, and its IMU sample count.
    cov_dt: f32,
    cov_n: u8,
}

impl Estimator {
    /// Başlatılmamış filtre.
    #[must_use]
    pub const fn new(cfg: EstimatorConfig) -> Self {
        Self {
            cfg,
            nav: Nav::ZERO,
            cov: Cov::ZERO,
            running: false,
            init: InitAccum::EMPTY,
            last_imu_t: None,
            gyro_raw: Vec3::ZERO,
            accel_offset: Vec3::ZERO,
            accel_scale: Vec3::new(1.0, 1.0, 1.0),
            last_mag: None,
            baro_ref_m: None,
            last_baro_m: None,
            origin: None,
            t_mag: None,
            t_vert: None,
            t_gnss_pos: None,
            t_gnss_vel: None,
            gnss_reject_since: None,
            ground_hint: false,
            still_since: None,
            no_aid_ref: None,
            t_pseudo: None,
            acc_xy_sum: [0.0; 2],
            acc_n: 0,
            mag_reject_since: None,
            cov_from: Nav::ZERO,
            cov_dt: 0.0,
            cov_n: 0,
        }
    }

    /// "Araç yerde" ipucu. Çekirdek her adımda verir (disarm veya iniş
    /// tespit edilmişse `true`).
    ///
    /// Durağan IMU tek başına yeterli değildir: hover da IMU'ya durağan
    /// görünür, rüzgârda sabit hızla sürüklenen bir araca "hızın sıfır"
    /// denmemelidir. Sıfır hız sahte ölçümü yalnızca bu ipucu açıkken yapılır.
    pub fn set_ground_hint(&mut self, on_ground: bool) {
        self.ground_hint = on_ground;
    }

    /// Yapılandırma.
    #[must_use]
    pub const fn config(&self) -> &EstimatorConfig {
        &self.cfg
    }

    /// Başlatma tamamlandı mı.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.running
    }

    /// Sets the accelerometer calibration (`ACC_OFF_*`, `ACC_SCALE_*`):
    /// every sample is used as `(raw - offset) * scale`. Values that are
    /// not finite, or a scale that is not positive, leave it unchanged.
    pub fn set_accel_cal(&mut self, offset_mps2: Vec3, scale: Vec3) {
        if offset_mps2.is_finite()
            && scale.is_finite()
            && scale.x > 0.0
            && scale.y > 0.0
            && scale.z > 0.0
        {
            self.accel_offset = offset_mps2;
            self.accel_scale = scale;
        }
    }

    /// Takes a freshly measured gyro bias (the mean of a still window),
    /// as the start-up does. Limited like every bias correction; a value
    /// that is not finite changes nothing.
    pub fn set_gyro_bias(&mut self, bias_rps: Vec3) {
        if bias_rps.is_finite() {
            self.nav.bg = bias_rps.clamp_symmetric(0.2);
        }
    }

    /// Kovaryans (iç gösterim; testler ve tanılama için).
    #[must_use]
    pub const fn covariance(&self) -> &Cov {
        &self.cov
    }

    /// Bir kontrol adımının sensör örneklerini işler.
    ///
    /// Sıra: IMU öngörüsü (örnek sırasıyla), sonra manyetometre, barometre,
    /// GNSS düzeltmeleri, sonra sağlık kontrolü. Makul olmayan veya sonlu
    /// olmayan örnek filtreye girmez.
    pub fn update(&mut self, t: Timestamp, input: &Inputs<'_>) -> Report {
        let mut rep = Report::default();
        let mag = latest_mag(input.mag);
        let baro = latest_baro(input.baro);
        // A step that fuses does not also predict the covariance (ADR-0012):
        // the prediction waits one step, bounded at twice the interval.
        let fusing = self.running
            && (mag.is_some() || baro.is_some() || !input.gnss.is_empty() || self.pseudo_due(t));
        for s in input.imu {
            self.on_imu(s, fusing);
        }
        if !self.running {
            if mag.is_some() {
                self.last_mag = mag;
            }
            if baro.is_some() {
                self.last_baro_m = baro;
            }
            self.try_finish_init();
            return rep;
        }
        if let Some(m) = mag {
            rep.heading_reset |= self.fuse_mag(t, m);
        }
        if let Some(h) = baro {
            self.fuse_baro(t, h);
        }
        if let Some(g) = input
            .gnss
            .iter()
            .rev()
            .find(|g| g.fix_type.has_horizontal())
        {
            rep.diverged |= self.fuse_gnss(t, g);
        }
        self.fuse_pseudo(t);
        if !self.healthy() {
            rep.diverged = true;
            *self = Self::new(self.cfg);
        }
        rep
    }

    /// Dışa açılan yorumlanmış durum.
    #[must_use]
    pub fn state(&self, t: Timestamp) -> State {
        let mut s = State {
            t,
            ..State::default()
        };
        if !self.running {
            return s;
        }
        let n = &self.nav;
        s.pos_ned_m = n.p;
        s.vel_ned_mps = n.v;
        s.att = n.q;
        s.gyro_rps = self.gyro_raw - n.bg;
        s.gyro_bias_rps = n.bg;
        s.accel_bias_mps2 = n.ba;
        if let Some(o) = self.origin {
            s.origin_lat_1e7 = o.lat_1e7;
            s.origin_lon_1e7 = o.lon_1e7;
            s.origin_alt_mm = o.alt_mm;
        }
        s.flags = self.flags(t);
        s
    }

    fn recent(&self, last: Option<Timestamp>, t: Timestamp) -> bool {
        last.is_some_and(|l| {
            t >= l && t.duration_since(l).as_micros() <= self.cfg.sensor_timeout_us
        })
    }

    fn flags(&self, t: Timestamp) -> StateFlags {
        let d = self.cov.diagonal();
        let pos_var = |i: usize| self.cov.quadratic_form(&pos_row(&self.nav, i));
        let vel_var = |i: usize| self.cov.quadratic_form(&vel_row(&self.nav, i));
        StateFlags {
            initialized: true,
            // Eğim 1σ < ~3°, yaw 1σ < ~9°.
            attitude_valid: d[IR] + d[IR + 1] < 0.05 * 0.05,
            heading_valid: d[IR + 2] < 0.15 * 0.15,
            horizontal_velocity_valid: self.recent(self.t_gnss_vel, t)
                && vel_var(0) + vel_var(1) < 1.0,
            horizontal_position_valid: self.recent(self.t_gnss_pos, t)
                && pos_var(0) + pos_var(1) < 9.0,
            vertical_valid: self.recent(self.t_vert, t) && pos_var(2) < 4.0,
        }
    }

    // ------------------------------------------------------------- öngörü

    fn on_imu(&mut self, s: &ImuSample, fusing: bool) {
        if !s.is_plausible() {
            self.on_gyro_saturation(s);
            return;
        }
        let a = s.accel_mps2 - self.accel_offset;
        let calibrated = ImuSample {
            accel_mps2: Vec3::new(
                a.x * self.accel_scale.x,
                a.y * self.accel_scale.y,
                a.z * self.accel_scale.z,
            ),
            ..*s
        };
        let s = &calibrated;
        let dt_us = match self.last_imu_t {
            Some(prev) if s.t <= prev => return,
            Some(prev) => s.t.duration_since(prev).as_micros(),
            None => i64::MAX,
        };
        self.last_imu_t = Some(s.t);
        self.gyro_raw = s.gyro_rps;
        let still = (s.gyro_rps - self.nav.bg).norm() < 0.05
            && (s.accel_mps2.norm() - self.cfg.gravity_mps2).abs() < 0.3;
        if still {
            self.still_since.get_or_insert(s.t);
        } else {
            self.still_since = None;
        }
        if !self.running {
            self.accumulate_init(s);
            return;
        }
        if dt_us > self.cfg.max_imu_gap_us {
            return;
        }
        self.acc_xy_sum[0] += s.accel_mps2.x;
        self.acc_xy_sum[1] += s.accel_mps2.y;
        self.acc_n = self.acc_n.saturating_add(1);
        #[allow(clippy::cast_precision_loss, reason = "dt_us ≤ max_imu_gap_us")]
        let dt = dt_us as f32 * 1e-6;
        let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
        if self.cov_n == 0 {
            self.cov_from = self.nav;
        }
        self.nav = nav::propagate(&self.nav, s.gyro_rps, s.accel_mps2, g, dt);
        self.cov_dt += dt;
        self.cov_n = self.cov_n.saturating_add(1);
        let k = self.cfg.cov_every_n_imu;
        if self.cov_n >= k && (!fusing || self.cov_n >= k.saturating_mul(2)) {
            self.flush_cov();
        }
    }

    /// Covariance prediction over the samples since the last one (ADR-0012):
    /// Φ and Q over the whole interval, linearised at the state at its start.
    /// The right-invariant Φ depends on the state, not on the IMU readings,
    /// so one first-order step stands for the interval.
    fn flush_cov(&mut self) {
        if self.cov_n == 0 {
            return;
        }
        let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
        let dt = self.cov_dt;
        let from = self.cov_from;
        let phi = nav::transition_blocks(&from, g, dt);
        // Block-sparse Φ·P·Φᵀ + Q: the same result as the dense product,
        // a third of the work.
        self.cov = nav::propagate_cov(&self.cov, &phi);
        let c = &self.cfg;
        nav::add_process_noise(
            &mut self.cov,
            &from,
            c.gyro_noise_density * c.gyro_noise_density,
            c.accel_noise_density * c.accel_noise_density,
            c.gyro_bias_walk * c.gyro_bias_walk,
            c.accel_bias_walk * c.accel_bias_walk,
            dt,
        );
        self.cov.symmetrize();
        self.cov_n = 0;
        self.cov_dt = 0.0;
    }

    // ----------------------------------------------------------- başlatma

    fn accumulate_init(&mut self, s: &ImuSample) {
        let g = self.cfg.gravity_mps2;
        let still = s.gyro_rps.norm() < 0.3 && (s.accel_mps2.norm() - g).abs() < 1.5;
        if !still {
            self.init = InitAccum::EMPTY;
            return;
        }
        let a = &mut self.init;
        if a.start.is_none() {
            a.start = Some(s.t);
        }
        a.acc_sum += s.accel_mps2;
        a.gyro_sum += s.gyro_rps;
        a.n = a.n.saturating_add(1);
    }

    fn try_finish_init(&mut self) {
        let a = self.init;
        let (Some(start), Some(last)) = (a.start, self.last_imu_t) else {
            return;
        };
        if a.n < 10 || last.duration_since(start).as_micros() < self.cfg.init_duration_us {
            return;
        }
        #[allow(clippy::cast_precision_loss, reason = "örnek sayısı küçük")]
        let inv_n = 1.0 / a.n as f32;
        let f = a.acc_sum * inv_n;
        let gyro_mean = a.gyro_sum * inv_n;
        // Ortalama hâlâ durağan değilse (yavaş dönme) pencere yeniden başlar.
        if gyro_mean.norm() > 0.1 {
            self.init = InitAccum::EMPTY;
            return;
        }
        // Durağanken özgül kuvvet f = Rᵀ·(0, 0, -g).
        let roll = libm::atan2f(-f.y, -f.z);
        let pitch = libm::atan2f(f.x, libm::sqrtf(f.y * f.y + f.z * f.z));
        let (yaw, yaw_var) = match self.last_mag {
            Some(m) => {
                // Eğimden arındırılmış alan, ψ = δ - yön(R_eğim·m).
                let h = Quat::from_euler(roll, pitch, 0.0).rotate(m);
                let yaw = wrap_pi(self.cfg.mag_declination_rad - libm::atan2f(h.y, h.x));
                (yaw, 0.1 * 0.1)
            }
            None => (0.0, 3.0 * 3.0),
        };
        self.nav = Nav {
            q: Quat::from_euler(roll, pitch, yaw),
            v: Vec3::ZERO,
            p: Vec3::ZERO,
            bg: gyro_mean,
            ba: Vec3::ZERO,
        };
        let mut d = [0.0; N];
        d[IR] = 0.03 * 0.03;
        d[IR + 1] = 0.03 * 0.03;
        d[IR + 2] = yaw_var;
        for i in 0..3 {
            d[IV + i] = 0.3 * 0.3;
            d[IP + i] = 1.0;
            d[IBG + i] = 0.005 * 0.005;
            d[IBA + i] = 0.1 * 0.1;
        }
        self.cov = Cov::from_diagonal(&d);
        // Yükseklik başlangıcı: başlatma noktası 0 m.
        self.baro_ref_m = self.last_baro_m;
        self.running = true;
        self.init = InitAccum::EMPTY;
    }

    // ---------------------------------------------------------- düzeltme

    /// Sıralı skaler güncelleme. `r` bu satırın yeniliği (öngörü anındaki),
    /// `dx` bu partide biriken düzeltme. Kapıyı geçerse `true`.
    fn fuse_scalar(&mut self, h: &[f32; N], r: f32, var: f32, dx: &mut [f32; N]) -> bool {
        // Partideki önceki skalerlerin etkisi: r_i - h·dx (doğrusal model).
        let resid = r - dot(h, dx);
        let ph = self.cov.mul_vec(h);
        let s = dot(h, &ph) + var;
        if !s.is_finite() || s <= 0.0 || !resid.is_finite() {
            return false;
        }
        let gate = self.cfg.gate_sigma;
        if resid * resid > gate * gate * s {
            return false;
        }
        let mut k = [0.0; N];
        for (ki, &p) in k.iter_mut().zip(ph.iter()) {
            *ki = p / s;
        }
        for (d, &ki) in dx.iter_mut().zip(k.iter()) {
            *d += ki * resid;
        }
        // Joseph: A = P - k·(hP); P = A - (A·hᵀ)·kᵀ + σ²·k·kᵀ.
        let p = &mut self.cov.m;
        for (row, &ki) in p.iter_mut().zip(k.iter()) {
            for (x, &phj) in row.iter_mut().zip(ph.iter()) {
                *x -= ki * phj;
            }
        }
        let ah = self.cov.mul_vec(h);
        for ((row, &ai), &ki) in self.cov.m.iter_mut().zip(ah.iter()).zip(k.iter()) {
            for (x, &kj) in row.iter_mut().zip(k.iter()) {
                *x += (var * ki - ai) * kj;
            }
        }
        true
    }

    fn apply(&mut self, dx: &[f32; N]) {
        self.nav.correct(dx);
        self.nav.bg = self.nav.bg.clamp_symmetric(0.2);
        self.nav.ba = self.nav.ba.clamp_symmetric(2.0);
        self.cov.symmetrize();
    }

    /// Jiroskop ölçüm aralığını aşan (sonlu) örnek: o anki dönüş bilinmez.
    ///
    /// Örnek entegre edilmez (değeri yanlış), ama yönelim belirsizliği
    /// dürüstçe büyütülür: aksi hâlde filtre kaçırdığı dönüşü bilmeden
    /// "geçerli" kalır. Yönelim bayrağı düşer, çekirdek failsafe'e geçer;
    /// GNSS/sahte ölçümler yönelimi yeniden yakınsatır. (x-io Fusion aynı
    /// durumda algoritmayı yeniden başlatır; fikir README'sinden.)
    fn on_gyro_saturation(&mut self, s: &ImuSample) {
        let g = s.gyro_rps;
        let saturated = g.is_finite() && g.max_abs() >= self.cfg.gyro_range_rps;
        if !(self.running && saturated) {
            return;
        }
        self.flush_cov();
        // Kaçırılan dönüş eski hatadan bağımsız yeni bir hatadır: yönelimin
        // diğer durumlarla ilişkisi kesilir, varyansı büyütülür. (Yalnızca
        // köşegeni büyütmek f32'de koşullanmayı bozup Cholesky'yi düşürüyor.)
        let sd = self.cfg.gyro_saturation_att_sd_rad;
        for i in IR..IR + 3 {
            let v = self.cov.get(i, i).unwrap_or(0.0);
            for j in 0..N {
                if !(IR..IR + 3).contains(&j) {
                    let _ = self.cov.set(i, j, 0.0);
                    let _ = self.cov.set(j, i, 0.0);
                }
            }
            // Eğim σ ≤ ~29°, yaw σ ≤ 1 rad: yönelim açıkça geçersizdir ama
            // `healthy()` sınırının (eğim varyansı toplamı < 1) altında kalınır;
            // aksi hâlde filtre ıraksamış sayılıp sıfırdan başlardı.
            let cap = if i == IR + 2 { 1.0 } else { 0.25 };
            let _ = self.cov.set(i, i, (v + sd * sd).min(cap));
        }
        // Zaman damgası ilerler: doymuş aralık sonrasında entegre edilmez.
        self.last_imu_t = Some(s.t);
    }

    /// Manyetometre füzyonu. Yön sıfırlandıysa `true`.
    fn fuse_mag(&mut self, t: Timestamp, m_body: Vec3) -> bool {
        let w = self.nav.q.rotate(m_body);
        let horiz = libm::sqrtf(w.x * w.x + w.y * w.y);
        // Manyetik kutuplara yakın (yatay bileşen zayıf) yön tanımsızdır.
        if horiz < 0.1 * w.norm() || horiz <= 0.0 {
            return false;
        }
        let r = wrap_pi(libm::atan2f(w.y, w.x) - self.cfg.mag_declination_rad);
        let mut h = [0.0; N];
        h[IR + 2] = 1.0;
        let mut dx = [0.0; N];
        let sd = self.cfg.mag_heading_noise_rad;
        if self.fuse_scalar(&h, r, sd * sd, &mut dx) {
            self.apply(&dx);
            self.t_mag = Some(t);
            self.mag_reject_since = None;
            return false;
        }
        // Kesintisiz red: yön büyük kaymış olabilir ve kapı onu hiç
        // düzeltmez. Süre dolunca yön ölçülen manyetik yöne sıfırlanır
        // (GNSS konum sıfırlamasıyla aynı mantık; x-io Fusion'ın manyetik
        // kurtarma fikri). Roll/pitch korunur, yalnızca dünya z'si etrafında
        // döndürülür; hız ve konum dünya vektörleridir, değişmez.
        let since = *self.mag_reject_since.get_or_insert(t);
        if t < since || t.duration_since(since).as_micros() < self.cfg.mag_reset_after_us {
            return false;
        }
        self.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, -r))
            .compose(self.nav.q)
            .normalize();
        for j in 0..N {
            let _ = self.cov.set(IR + 2, j, 0.0);
            let _ = self.cov.set(j, IR + 2, 0.0);
        }
        let _ = self.cov.set(IR + 2, IR + 2, sd * sd);
        self.t_mag = Some(t);
        self.mag_reject_since = None;
        true
    }

    fn fuse_baro(&mut self, t: Timestamp, alt_m: f32) {
        let Some(base) = self.baro_ref_m else {
            // Başlatmada barometre yoktu: referans, kestirimi değiştirmeyecek
            // biçimde ilk örnekte kurulur.
            self.baro_ref_m = Some(alt_m + self.nav.p.z);
            return;
        };
        let z = -(alt_m - base);
        let r = self.nav.p.z - z;
        let mut dx = [0.0; N];
        let sd = self.cfg.baro_noise_m;
        if self.fuse_scalar(&pos_row(&self.nav, 2), r, sd * sd, &mut dx) {
            self.apply(&dx);
            self.t_vert = Some(t);
        }
    }

    /// Yardımcı ölçüm yokken sahte ölçümler (PX4'ün "sabit konum füzyonu" ve
    /// ArduPilot'un "sabit konum modu" ile aynı fikir; belgelerden).
    ///
    /// GNSS konum/hız gelmiyorsa hız ve konum gözlenmez; o zaman ivmeölçerin
    /// yer çekimi yönünü ayırt etmesi için gereken "araç sınırsız
    /// ivmelenmiyor" bilgisi de yoktur ve eğim belirsizliği küçülmez (GNSS'siz
    /// arm imkânsızdı). İki sahte ölçüm bu bilgiyi verir:
    ///
    /// - **Yerde ve durağan:** sıfır hız (3 eksen, σ = `zupt_vel_noise_mps`).
    /// - **Diğer durumlar:** son konuma yatay sabit konum
    ///   (σ = `no_aid_pos_noise_m`). Kapıdan reddedilirse referans mevcut
    ///   konuma taşınır; filtre gerçek hareketle kavga etmez.
    ///
    /// Sahte ölçümler yatay konum/hız bayraklarını **kaldırmaz**: bayraklar
    /// yalnızca gerçek GNSS ölçümüne bağlıdır; PositionHold uydurma bir
    /// konumla uçmaz.
    /// Whether [`Self::fuse_pseudo`] will fuse at `t` (same tests, no
    /// side effects).
    fn pseudo_due(&self, t: Timestamp) -> bool {
        let aided = self.recent(self.t_gnss_pos, t) || self.recent(self.t_gnss_vel, t);
        !aided
            && self.t_pseudo.is_none_or(|l| {
                t < l || t.duration_since(l).as_micros() >= self.cfg.pseudo_period_us
            })
    }

    fn fuse_pseudo(&mut self, t: Timestamp) {
        let aided = self.recent(self.t_gnss_pos, t) || self.recent(self.t_gnss_vel, t);
        if aided {
            self.no_aid_ref = None;
            return;
        }
        let due = self
            .t_pseudo
            .is_none_or(|l| t < l || t.duration_since(l).as_micros() >= self.cfg.pseudo_period_us);
        if !due {
            return;
        }
        self.t_pseudo = Some(t);
        let acc_n = core::mem::take(&mut self.acc_n);
        let acc_sum = core::mem::take(&mut self.acc_xy_sum);
        let still = self.ground_hint
            && self.still_since.is_some_and(|s| {
                t >= s && t.duration_since(s).as_micros() >= self.cfg.still_confirm_us
            });
        let prior = self.nav;
        let mut dx = [0.0; N];
        if still {
            let sd = self.cfg.zupt_vel_noise_mps;
            for i in 0..3 {
                let r = prior.v.to_array()[i];
                let _ = self.fuse_scalar(&vel_row(&prior, i), r, sd * sd, &mut dx);
            }
            self.apply(&dx);
            self.no_aid_ref = Some(self.nav.p);
            return;
        }
        // Havada: sürükleme füzyonu (araç tanımlıysa). Multikopterde itki
        // gövde z'si boyuncadır; yatay özgül kuvvet yalnızca sürüklemedir:
        // f_xy = -k·(Rᵀv)_xy + b_a,xy. Hız gözlenir, eğim de onunla.
        if self.cfg.drag_coeff_per_s > 0.0 && acc_n > 0 && !self.ground_hint {
            #[allow(clippy::cast_precision_loss, reason = "örnek sayısı küçük")]
            let inv = 1.0 / acc_n as f32;
            let z = [acc_sum[0] * inv, acc_sum[1] * inv];
            let k = self.cfg.drag_coeff_per_s;
            let pred = drag_prediction(&prior, k);
            let rows = drag_rows(&prior, k);
            let sd = self.cfg.drag_noise_mps2;
            for i in 0..2 {
                let _ = self.fuse_scalar(&rows[i], pred[i] - z[i], sd * sd, &mut dx);
            }
        }
        let reference = *self.no_aid_ref.get_or_insert(prior.p);
        let sd = self.cfg.no_aid_pos_noise_m;
        let rp = prior.p - reference;
        let mut ok = true;
        for i in 0..2 {
            ok &= self.fuse_scalar(&pos_row(&prior, i), rp.to_array()[i], sd * sd, &mut dx);
        }
        self.apply(&dx);
        if !ok {
            self.no_aid_ref = Some(self.nav.p);
        }
    }

    /// GNSS konum ve hız. Konumun uzun süre reddedilmesi sonucu sıfırlama
    /// yapıldıysa `true`.
    fn fuse_gnss(&mut self, t: Timestamp, g: &GnssFix) -> bool {
        if !g.vel_ned_mps.is_finite() {
            return false;
        }
        let origin = match self.origin {
            Some(o) => o,
            None if g.fix_type.has_vertical() => {
                let o = self.make_origin(g);
                self.origin = Some(o);
                o
            }
            None => return false,
        };
        let y = origin.to_ned(g.lat_1e7, g.lon_1e7, g.alt_mm);
        let pos_sd_h = finite_or(g.h_acc_m, 0.0).max(self.cfg.gnss_pos_noise_min_m);
        let pos_sd_v = finite_or(g.v_acc_m, 0.0).max(self.cfg.gnss_pos_noise_min_m);
        let vel_sd = finite_or(g.s_acc_mps, 0.0).max(self.cfg.gnss_vel_noise_min_mps);

        // Bütün satırlar öngörü anındaki durumda doğrusallaştırılır.
        let prior = self.nav;
        let mut dx = [0.0; N];
        // Konum bir bütün olarak değerlendirilir: bileşenlerden biri kapıdan
        // geçemezse ölçüm "reddedildi" sayılır (geçen bileşenler yine
        // uygulanır). Aksi hâlde yalnızca kuzeye kayan bir GNSS, doğu ve
        // düşey bileşenler geçtiği için hiç fark edilmezdi.
        let mut ok = [false; 3];
        let dims = if g.fix_type.has_vertical() { 3 } else { 2 };
        let rp = prior.p - y;
        for (i, oki) in ok.iter_mut().enumerate().take(dims) {
            let sd = if i == 2 { pos_sd_v } else { pos_sd_h };
            *oki = self.fuse_scalar(&pos_row(&prior, i), rp.to_array()[i], sd * sd, &mut dx);
        }
        let rv = prior.v - g.vel_ned_mps;
        let mut vel_ok = false;
        for i in 0..dims {
            vel_ok |= self.fuse_scalar(
                &vel_row(&prior, i),
                rv.to_array()[i],
                vel_sd * vel_sd,
                &mut dx,
            );
        }
        self.apply(&dx);
        if vel_ok {
            self.t_gnss_vel = Some(t);
        }
        if dims == 3 && ok[2] {
            self.t_vert = Some(t);
        }
        if ok[0] && ok[1] {
            self.t_gnss_pos = Some(t);
            self.gnss_reject_since = None;
            return false;
        }
        let since = *self.gnss_reject_since.get_or_insert(t);
        if t.duration_since(since).as_micros() < self.cfg.gnss_reset_after_us {
            return false;
        }
        // Filtre GNSS ile sürekli çelişiyor: konum ve hız GNSS'e sıfırlanır,
        // ilişkili kovaryans satır/sütunları silinip ölçüm belirsizliğiyle
        // yeniden kurulur.
        self.nav.p = y;
        self.nav.v = g.vel_ned_mps;
        for i in IV..IP + 3 {
            for j in 0..N {
                let _ = self.cov.set(i, j, 0.0);
                let _ = self.cov.set(j, i, 0.0);
            }
        }
        for i in 0..3 {
            let sd = if i == 2 { pos_sd_v } else { pos_sd_h };
            let _ = self.cov.set(IP + i, IP + i, sd * sd);
            let _ = self.cov.set(IV + i, IV + i, vel_sd * vel_sd);
        }
        self.gnss_reject_since = None;
        true
    }

    /// İlk GNSS çözümünde orijin: o anki kestirilen konum değişmeyecek
    /// biçimde (`y = p̂`) seçilir.
    #[allow(
        clippy::cast_possible_truncation,
        reason = "yuvarlanmış, sınırlı değerler"
    )]
    fn make_origin(&self, g: &GnssFix) -> Origin {
        let probe = Origin::new(g.lat_1e7, g.lon_1e7, g.alt_mm);
        let p = self.nav.p;
        let dlat = libm::roundf(p.x / probe.m_per_lat) as i64;
        let dlon = if probe.m_per_lon > 0.0 {
            libm::roundf(p.y / probe.m_per_lon) as i64
        } else {
            0
        };
        let dalt = libm::roundf(p.z * 1000.0) as i64;
        Origin::new(
            sat_i32(i64::from(g.lat_1e7) - dlat),
            sat_i32(i64::from(g.lon_1e7) - dlon),
            sat_i32(i64::from(g.alt_mm) + dalt),
        )
    }

    // ------------------------------------------------------------- sağlık

    fn healthy(&self) -> bool {
        if !self.nav.is_finite() || !self.cov.is_finite() {
            return false;
        }
        let d = self.cov.diagonal();
        if d.iter().any(|&x| x < 0.0) {
            return false;
        }
        // Fiziksel sınırlar: bunların ötesi sayısal ıraksamadır.
        d[IR] + d[IR + 1] < 1.0
            && d[IR + 2] < 20.0
            && d[IV..IP].iter().all(|&x| x < 1e4)
            && d[IP..IBG].iter().all(|&x| x < 1e8)
            && self.nav.v.max_abs() < 300.0
            && self.nav.p.max_abs() < 1e6
    }
}

fn latest_mag(s: &[MagSample]) -> Option<Vec3> {
    s.iter()
        .rev()
        .map(|m| m.field_gauss)
        .find(|f| f.is_finite() && f.norm_squared() > 0.0)
}

fn latest_baro(s: &[BaroSample]) -> Option<f32> {
    s.iter().rev().find_map(|b| baro_altitude_m(b.pressure_pa))
}

fn finite_or(x: f32, d: f32) -> f32 {
    if x.is_finite() { x } else { d }
}

fn dot(a: &[f32; N], b: &[f32; N]) -> f32 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

/// GNSS konum Jacobian'ının `i`. satırı: `[-p̂^  0  I  0  0]`.
/// Sürükleme modelinin öngördüğü yatay özgül kuvvet (gövde), m/s².
fn drag_prediction(nav: &Nav, k: f32) -> [f32; 2] {
    let vb = nav.q.rotate_inv(nav.v);
    [-k * vb.x + nav.ba.x, -k * vb.y + nav.ba.y]
}

/// Analytic Jacobian of [`drag_prediction`] (`x = exp(ξ)·x̂`).
///
/// With the right-invariant error, `R = Exp(φ)R̂` and `v ≈ Exp(φ)v̂ + ν`, so
/// the body velocity `Rᵀv ≈ R̂ᵀv̂ + R̂ᵀν` does not depend on the attitude
/// error at first order: `∂h_i/∂ν = -k·(R̂ e_i)ᵀ`, `∂h_i/∂δb_a,i = 1`, every
/// other entry zero. Replaces 15 perturbed evaluations; equal to the
/// numeric rows in a test.
fn drag_rows(nav: &Nav, k: f32) -> [[f32; N]; 2] {
    let mut rows = [[0.0; N]; 2];
    for (i, (row, e)) in rows
        .iter_mut()
        .zip([Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)])
        .enumerate()
    {
        let c = nav.q.rotate(e);
        row[IV] = -k * c.x;
        row[IV + 1] = -k * c.y;
        row[IV + 2] = -k * c.z;
        row[IBA + i] = 1.0;
    }
    rows
}

/// Ölçüm fonksiyonunun hata durumuna göre sayısal Jacobian'ı (ileri fark).
///
/// Satırlar analitik satırlarla aynı kuraldadır (`∂h/∂ξ`, `x = exp(ξ)·x̂`):
/// `Nav::correct(dx)` durumu `exp(-dx)` ile düzelttiği için pertürbasyon
/// `correct(-ε·e_j)` ile uygulanır. Elle türetmenin işaret hatası riskini
/// ortadan kaldırır; `vel_row` ile eşitliği testlidir.
#[cfg(test)]
fn numeric_rows<const M: usize>(nav: &Nav, h: impl Fn(&Nav) -> [f32; M]) -> [[f32; N]; M] {
    const EPS: f32 = 1e-3;
    let h0 = h(nav);
    let mut rows = [[0.0; N]; M];
    for j in 0..N {
        let mut d = [0.0; N];
        d[j] = -EPS;
        let mut x = *nav;
        x.correct(&d);
        let h1 = h(&x);
        for (row, (a, b)) in rows.iter_mut().zip(h1.iter().zip(h0.iter())) {
            row[j] = (a - b) / EPS;
        }
    }
    rows
}

fn pos_row(nav: &Nav, i: usize) -> [f32; N] {
    world_row(Mat3::skew(nav.p), IP, i)
}

/// GNSS hız Jacobian'ının `i`. satırı: `[-v̂^  I  0  0  0]`.
fn vel_row(nav: &Nav, i: usize) -> [f32; N] {
    world_row(Mat3::skew(nav.v), IV, i)
}

fn world_row(x: Mat3, block: usize, i: usize) -> [f32; N] {
    let mut h = [0.0; N];
    if let Some(row) = x.m.get(i) {
        for (hj, &v) in h.iter_mut().skip(IR).zip(row.iter()) {
            *hj = -v;
        }
        if let Some(e) = h.get_mut(block + i) {
            *e = 1.0;
        }
    }
    h
}

#[cfg(test)]
mod tests;
