// SPDX-License-Identifier: Apache-2.0
//! Sensör davranış modelleri.
//!
//! Her model gerçek durumdan (ground truth) bir ölçüm üretir ve üstüne gürültü,
//! sabit ve rastgele yürüyen bias, kendi örnekleme hızı ve veri kaybı (dropout)
//! ekler. Arıza enjeksiyonu için her modelin yapılandırması çalışma zamanında
//! değiştirilebilir (`enabled`, `dropout_prob`); senaryo koşucusu (A7) bunu
//! kullanır.
//!
//! # Determinizm
//!
//! Her sensörün **kendi** tohumlu üreteci vardır ve tohumu ana tohumdan sabit
//! bir sabitle türetilir. Sonuç: aynı tohum aynı ölçüm dizisini verir ve bir
//! sensörü açıp kapatmak diğerlerinin gürültü dizisini değiştirmez. Tek bir
//! paylaşımlı üreteç kullanılsaydı, manyetometreyi kapatmak IMU gürültüsünü de
//! değiştirir ve regresyon karşılaştırmalarını anlamsızlaştırırdı.
//!
//! # Henüz modellenmeyenler
//!
//! Ölçek hatası, kuantalama, sıcaklık bağımlı bias ve GNSS gecikmesi (tipik
//! 50-150 ms) sonraki paketlere bırakıldı; senaryo formatı (A7) geldiğinde
//! eklenecek.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use sim_physics::{BodyState, Environment, V3};

/// Tohumlu, deterministik üreteç (xorshift64*). Kriptografik değildir.
#[derive(Clone, Debug)]
pub struct SimRng {
    state: u64,
    spare: Option<f32>,
}

impl SimRng {
    /// Tohumdan kurar; sıfır tohum sabit bir değere çevrilir.
    #[must_use]
    pub const fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 {
                0x9E37_79B9_7F4A_7C15
            } else {
                seed
            },
            spare: None,
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// `[0, 1)` aralığında düzgün dağılımlı.
    #[allow(
        clippy::cast_precision_loss,
        reason = "üst 24 bit f32 mantisine tam sığar"
    )]
    pub fn uniform(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    /// Standart normal dağılım (Box-Muller).
    pub fn gaussian(&mut self) -> f32 {
        if let Some(s) = self.spare.take() {
            return s;
        }
        let u1 = 1.0 - self.uniform(); // (0, 1]: log(0) olmasın
        let u2 = self.uniform();
        let r = libm::sqrtf(-2.0 * libm::logf(u1));
        let (s, c) = libm::sincosf(2.0 * core::f32::consts::PI * u2);
        self.spare = Some(r * s);
        r * c
    }

    fn gaussian_v3(&mut self, sigma: f32) -> V3 {
        V3::new(
            self.gaussian() * sigma,
            self.gaussian() * sigma,
            self.gaussian() * sigma,
        )
    }
}

/// Sabit hızlı örnekleme zamanlayıcısı.
///
/// Çağrı aralığı örnekleme periyodundan uzunsa kaçırılan örnekler art arda
/// üretilmez; zamanlayıcı ileri atlar (gerçek bir sürücünün FIFO taşmasına
/// benzer).
#[derive(Clone, Debug)]
pub struct Schedule {
    period_us: u64,
    next_us: u64,
}

impl Schedule {
    /// Verilen frekansta; `hz <= 0` ise hiç örnek üretmez.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "periyot pozitif ve u64'e sığar"
    )]
    pub fn new(hz: f32) -> Self {
        let period_us = if hz > 0.0 {
            (1e6 / hz) as u64
        } else {
            u64::MAX
        };
        Self {
            period_us,
            next_us: 0,
        }
    }

    /// `t_us` anında örnek zamanı geldi mi.
    pub fn due(&mut self, t_us: u64) -> bool {
        if self.period_us == u64::MAX || t_us < self.next_us {
            return false;
        }
        while self.next_us <= t_us {
            self.next_us = self.next_us.saturating_add(self.period_us);
        }
        true
    }
}

/// Yerel NED başlangıcının coğrafi konumu.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct GeoOrigin {
    /// Enlem, 1e-7 derece.
    pub lat_1e7: i32,
    /// Boylam, 1e-7 derece.
    pub lon_1e7: i32,
    /// Deniz seviyesinden yükseklik, mm.
    pub alt_mm: i32,
}

impl Default for GeoOrigin {
    /// Ankara civarı (39.93° K, 32.86° D, 938 m).
    fn default() -> Self {
        Self {
            lat_1e7: 399_334_000,
            lon_1e7: 328_597_000,
            alt_mm: 938_000,
        }
    }
}

// ---------------------------------------------------------------- ölçümler

/// IMU ölçümü (gövde çerçevesi).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ImuReading {
    /// Zaman, µs.
    pub t_us: u64,
    /// Açısal hız, rad/s.
    pub gyro_rps: V3,
    /// Özgül kuvvet, m/s².
    pub accel_mps2: V3,
    /// Sıcaklık, °C.
    pub temp_c: f32,
}

/// Barometre ölçümü.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BaroReading {
    /// Zaman, µs.
    pub t_us: u64,
    /// Mutlak basınç, Pa.
    pub pressure_pa: f32,
    /// Sıcaklık, °C.
    pub temp_c: f32,
}

/// GNSS ölçümü.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GnssReading {
    /// Zaman, µs.
    pub t_us: u64,
    /// Enlem, 1e-7 derece.
    pub lat_1e7: i32,
    /// Boylam, 1e-7 derece.
    pub lon_1e7: i32,
    /// Deniz seviyesinden yükseklik, mm.
    pub alt_mm: i32,
    /// Hız, NED, m/s.
    pub vel_ned_mps: V3,
    /// Yatay doğruluk, m.
    pub h_acc_m: f32,
    /// Dikey doğruluk, m.
    pub v_acc_m: f32,
    /// Hız doğruluğu, m/s.
    pub s_acc_mps: f32,
    /// Uydu sayısı.
    pub satellites: u8,
}

/// Manyetometre ölçümü (gövde çerçevesi).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagReading {
    /// Zaman, µs.
    pub t_us: u64,
    /// Alan, Gauss.
    pub field_gauss: V3,
}

/// Bir anda üretilen ölçümler.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Readings {
    /// IMU.
    pub imu: Option<ImuReading>,
    /// Barometre.
    pub baro: Option<BaroReading>,
    /// GNSS.
    pub gnss: Option<GnssReading>,
    /// Manyetometre.
    pub mag: Option<MagReading>,
}

// ---------------------------------------------------------------- modeller

/// Bütün modellerde ortak arıza/zamanlama ayarları.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Common {
    /// Örnekleme frekansı, Hz.
    pub rate_hz: f32,
    /// Bir örneğin kaybolma olasılığı, `[0, 1]`.
    pub dropout_prob: f32,
    /// `false` ise sensör hiç ölçüm üretmez (tam arıza).
    pub enabled: bool,
}

impl Common {
    const fn at(rate_hz: f32) -> Self {
        Self {
            rate_hz,
            dropout_prob: 0.0,
            enabled: true,
        }
    }
}

/// Zamanı gelmiş ve kaybolmamış bir örnek üretilecek mi. Zamanlayıcı her
/// durumda ilerler: kaybolan örnek "sonra gelmez".
fn gate(c: &Common, sch: &mut Schedule, rng: &mut SimRng, t_us: u64) -> bool {
    if !sch.due(t_us) || !c.enabled {
        return false;
    }
    !(c.dropout_prob > 0.0 && rng.uniform() < c.dropout_prob)
}

/// IMU modeli yapılandırması.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ImuConfig {
    /// Ortak ayarlar.
    pub common: Common,
    /// Jiroskop örnek başı gürültüsü (1σ), rad/s.
    pub gyro_noise_rps: f32,
    /// İvmeölçer örnek başı gürültüsü (1σ), m/s².
    pub accel_noise_mps2: f32,
    /// Açılışta çekilen jiroskop bias'ının dağılımı (1σ), rad/s.
    pub gyro_bias_sigma_rps: f32,
    /// Jiroskop bias rastgele yürüyüşü, rad/s/√s.
    pub gyro_bias_walk: f32,
    /// Açılışta çekilen ivmeölçer bias'ının dağılımı (1σ), m/s².
    pub accel_bias_sigma_mps2: f32,
}

impl Default for ImuConfig {
    /// ICM-42688-P sınıfı bir MEMS IMU'ya yakın değerler, 1 kHz.
    fn default() -> Self {
        Self {
            common: Common::at(1000.0),
            gyro_noise_rps: 0.003,
            accel_noise_mps2: 0.03,
            gyro_bias_sigma_rps: 0.005,
            gyro_bias_walk: 1e-4,
            accel_bias_sigma_mps2: 0.05,
        }
    }
}

/// IMU modeli.
#[derive(Clone, Debug)]
pub struct ImuModel {
    /// Yapılandırma (çalışma zamanında değiştirilebilir).
    pub cfg: ImuConfig,
    gyro_bias: V3,
    accel_bias: V3,
    sch: Schedule,
    rng: SimRng,
    last_t_us: Option<u64>,
}

impl ImuModel {
    /// Tohumdan kurar; açılış bias'ları bu tohumdan çekilir.
    #[must_use]
    pub fn new(cfg: ImuConfig, seed: u64) -> Self {
        let mut rng = SimRng::new(seed);
        let gyro_bias = rng.gaussian_v3(cfg.gyro_bias_sigma_rps);
        let accel_bias = rng.gaussian_v3(cfg.accel_bias_sigma_mps2);
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            gyro_bias,
            accel_bias,
            rng,
            last_t_us: None,
        }
    }

    /// Gerçek jiroskop bias'ı (kestirimci doğrulaması için).
    #[must_use]
    pub const fn true_gyro_bias(&self) -> V3 {
        self.gyro_bias
    }

    /// Gerçek ivmeölçer bias'ı (kestirimci doğrulaması için).
    #[must_use]
    pub const fn true_accel_bias(&self) -> V3 {
        self.accel_bias
    }

    /// Örnek üretir.
    #[allow(clippy::cast_precision_loss, reason = "µs farkı küçük")]
    pub fn sample(&mut self, t_us: u64, s: &BodyState, env: &Environment) -> Option<ImuReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        if let Some(prev) = self.last_t_us {
            let dt = (t_us - prev) as f32 * 1e-6;
            self.gyro_bias += self
                .rng
                .gaussian_v3(self.cfg.gyro_bias_walk * libm::sqrtf(dt));
        }
        self.last_t_us = Some(t_us);
        Some(ImuReading {
            t_us,
            gyro_rps: s.omega_body_rps
                + self.gyro_bias
                + self.rng.gaussian_v3(self.cfg.gyro_noise_rps),
            accel_mps2: s.specific_force_body(env)
                + self.accel_bias
                + self.rng.gaussian_v3(self.cfg.accel_noise_mps2),
            temp_c: 25.0,
        })
    }
}

/// Barometre yapılandırması.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BaroConfig {
    /// Ortak ayarlar.
    pub common: Common,
    /// Gürültü (1σ), Pa. 3 Pa ≈ 25 cm.
    pub noise_pa: f32,
    /// Sabit ofset, Pa.
    pub bias_pa: f32,
}

impl Default for BaroConfig {
    fn default() -> Self {
        Self {
            common: Common::at(50.0),
            noise_pa: 3.0,
            bias_pa: 0.0,
        }
    }
}

/// Uluslararası Standart Atmosfer: deniz seviyesinden yükseklikte (m) basınç.
#[must_use]
pub fn isa_pressure_pa(alt_msl_m: f32) -> f32 {
    101_325.0 * libm::powf(1.0 - 2.255_77e-5 * alt_msl_m, 5.255_88)
}

/// Barometre modeli.
#[derive(Clone, Debug)]
pub struct BaroModel {
    /// Yapılandırma.
    pub cfg: BaroConfig,
    sch: Schedule,
    rng: SimRng,
}

impl BaroModel {
    /// Kurar.
    #[must_use]
    pub fn new(cfg: BaroConfig, seed: u64) -> Self {
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            rng: SimRng::new(seed),
        }
    }

    /// Örnek üretir.
    #[allow(clippy::cast_precision_loss, reason = "mm yükseklik f32'ye sığar")]
    pub fn sample(&mut self, t_us: u64, s: &BodyState, origin: &GeoOrigin) -> Option<BaroReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        let alt_msl = origin.alt_mm as f32 * 1e-3 + s.altitude_m();
        Some(BaroReading {
            t_us,
            pressure_pa: isa_pressure_pa(alt_msl)
                + self.cfg.bias_pa
                + self.rng.gaussian() * self.cfg.noise_pa,
            temp_c: 25.0,
        })
    }
}

/// GNSS yapılandırması.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GnssConfig {
    /// Ortak ayarlar.
    pub common: Common,
    /// Yatay konum gürültüsü (1σ), m.
    pub h_noise_m: f32,
    /// Dikey konum gürültüsü (1σ), m.
    pub v_noise_m: f32,
    /// Hız gürültüsü (1σ), m/s.
    pub vel_noise_mps: f32,
    /// Bildirilen uydu sayısı.
    pub satellites: u8,
}

impl Default for GnssConfig {
    /// Tek frekanslı u-blox M8/M9 sınıfı alıcı, 10 Hz.
    fn default() -> Self {
        Self {
            common: Common::at(10.0),
            h_noise_m: 0.5,
            v_noise_m: 0.8,
            vel_noise_mps: 0.1,
            satellites: 14,
        }
    }
}

/// Yer yarıçapı (WGS84 büyük yarı eksen), m.
const EARTH_RADIUS_M: f32 = 6_378_137.0;

/// GNSS modeli.
#[derive(Clone, Debug)]
pub struct GnssModel {
    /// Yapılandırma.
    pub cfg: GnssConfig,
    sch: Schedule,
    rng: SimRng,
}

impl GnssModel {
    /// Kurar.
    #[must_use]
    pub fn new(cfg: GnssConfig, seed: u64) -> Self {
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            rng: SimRng::new(seed),
        }
    }

    /// Örnek üretir.
    ///
    /// Yerel NED yer değiştirmesi enlem/boylama küçük açı yaklaşımıyla
    /// çevrilir; `f64` kullanılmaz, fark `1e-7` derece biriminde tamsayı olarak
    /// eklenir (birkaç km'lik simülasyon alanında hata cm altıdır).
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_precision_loss,
        reason = "birim dönüşümü, değerler i32 aralığında"
    )]
    pub fn sample(&mut self, t_us: u64, s: &BodyState, origin: &GeoOrigin) -> Option<GnssReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        let c = self.cfg;
        let north = s.pos_ned_m.x + self.rng.gaussian() * c.h_noise_m;
        let east = s.pos_ned_m.y + self.rng.gaussian() * c.h_noise_m;
        let up = s.altitude_m() + self.rng.gaussian() * c.v_noise_m;
        let rad_to_1e7deg = 180.0 / core::f32::consts::PI * 1e7;
        let lat0_rad = origin.lat_1e7 as f32 * 1e-7 * core::f32::consts::PI / 180.0;
        let dlat = north / EARTH_RADIUS_M * rad_to_1e7deg;
        let dlon = east / (EARTH_RADIUS_M * libm::cosf(lat0_rad)) * rad_to_1e7deg;
        Some(GnssReading {
            t_us,
            lat_1e7: origin.lat_1e7.saturating_add(libm::roundf(dlat) as i32),
            lon_1e7: origin.lon_1e7.saturating_add(libm::roundf(dlon) as i32),
            alt_mm: origin
                .alt_mm
                .saturating_add(libm::roundf(up * 1000.0) as i32),
            vel_ned_mps: s.vel_ned_mps + self.rng.gaussian_v3(c.vel_noise_mps),
            h_acc_m: c.h_noise_m,
            v_acc_m: c.v_noise_m,
            s_acc_mps: c.vel_noise_mps,
            satellites: c.satellites,
        })
    }
}

/// Manyetometre yapılandırması.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MagConfig {
    /// Ortak ayarlar.
    pub common: Common,
    /// Yer manyetik alanı, NED, Gauss.
    pub earth_field_ned_gauss: V3,
    /// Gürültü (1σ), Gauss.
    pub noise_gauss: f32,
}

impl Default for MagConfig {
    /// Ankara civarı yaklaşık alan (yatay ≈ 0.26 G, eğim ≈ 55°), 100 Hz.
    fn default() -> Self {
        Self {
            common: Common::at(100.0),
            earth_field_ned_gauss: V3::new(0.26, 0.02, 0.37),
            noise_gauss: 0.005,
        }
    }
}

/// Manyetometre modeli.
#[derive(Clone, Debug)]
pub struct MagModel {
    /// Yapılandırma.
    pub cfg: MagConfig,
    sch: Schedule,
    rng: SimRng,
}

impl MagModel {
    /// Kurar.
    #[must_use]
    pub fn new(cfg: MagConfig, seed: u64) -> Self {
        Self {
            sch: Schedule::new(cfg.common.rate_hz),
            cfg,
            rng: SimRng::new(seed),
        }
    }

    /// Örnek üretir.
    pub fn sample(&mut self, t_us: u64, s: &BodyState) -> Option<MagReading> {
        if !gate(&self.cfg.common, &mut self.sch, &mut self.rng, t_us) {
            return None;
        }
        Some(MagReading {
            t_us,
            field_gauss: s.att.rotate_inv(self.cfg.earth_field_ned_gauss)
                + self.rng.gaussian_v3(self.cfg.noise_gauss),
        })
    }
}

/// Bir aracın sensör takımı.
#[derive(Clone, Debug)]
pub struct SensorSuite {
    /// IMU.
    pub imu: ImuModel,
    /// Barometre.
    pub baro: BaroModel,
    /// GNSS.
    pub gnss: GnssModel,
    /// Manyetometre.
    pub mag: MagModel,
    /// Yerel NED başlangıcı.
    pub origin: GeoOrigin,
}

impl SensorSuite {
    /// Varsayılan modellerle; her sensörün tohumu ana tohumdan türetilir.
    #[must_use]
    pub fn new(seed: u64, origin: GeoOrigin) -> Self {
        Self {
            imu: ImuModel::new(ImuConfig::default(), seed ^ 0x1A1A_0000_0000_0001),
            baro: BaroModel::new(BaroConfig::default(), seed ^ 0x2B2B_0000_0000_0002),
            gnss: GnssModel::new(GnssConfig::default(), seed ^ 0x3C3C_0000_0000_0003),
            mag: MagModel::new(MagConfig::default(), seed ^ 0x4D4D_0000_0000_0004),
            origin,
        }
    }

    /// `t_us` anında zamanı gelen ölçümleri üretir.
    pub fn sample(&mut self, t_us: u64, s: &BodyState, env: &Environment) -> Readings {
        Readings {
            imu: self.imu.sample(t_us, s, env),
            baro: self.baro.sample(t_us, s, &self.origin),
            gnss: self.gnss.sample(t_us, s, &self.origin),
            mag: self.mag.sample(t_us, s),
        }
    }
}

#[cfg(test)]
mod tests;
