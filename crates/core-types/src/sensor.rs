// SPDX-License-Identifier: GPL-3.0-or-later
//! Sensör örnek tipleri.
//!
//! Soyutlama **ölçüm seviyesindedir**, bus seviyesinde değil. Çekirdek
//! [`ImuSample`] tüketir, `SpiBus` değil:
//!
//! ```text
//! Gerçek uçuş:  SPI  -> ICM42688 sürücüsü -> ImuSample -> çekirdek
//! SITL:         fizik motoru              -> ImuSample -> çekirdek
//! HIL:          UART (host'tan)           -> ImuSample -> çekirdek (MCU'da)
//! ```
//!
//! Soyutlama bus seviyesinde kalırsa HIL için sahte bir SPI cihazı simüle etmek
//! gerekir; bu, kaçınılması gereken bilinen bir tuzaktır.

use crate::time::Timestamp;
use crate::vec::Vec3;

/// Aynı türden birden fazla sensörü ayırt eden mantıksal kimlik.
///
/// Kart tanımındaki `imu0`, `imu1` sırasına karşılık gelir; fiziksel bus
/// adresine değil. Böylece bir sensör başka bir bus'a taşındığında log ve
/// parametre uyumluluğu bozulmaz.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SensorId(pub u8);

/// Eylemsizlik ölçüm birimi örneği.
///
/// Gövde çerçevesindedir ve **kart rotasyonu uygulanmış** haldedir: rotasyon
/// düzeltmesi sürücü katmanında yapılır, çekirdek daima gövde çerçevesi görür.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ImuSample {
    /// Örneğin alındığı an.
    pub t: Timestamp,
    /// Hangi IMU.
    pub id: SensorId,
    /// Açısal hız, gövde çerçevesi, radyan/saniye.
    pub gyro_rps: Vec3,
    /// Özgül kuvvet (proper acceleration), gövde çerçevesi, m/s².
    ///
    /// Yer çekimi **çıkarılmamıştır**: durağan bir araçta bu vektörün
    /// büyüklüğü ~9.81 olur. Yer çekimini çıkarmak kestirimcinin işidir.
    pub accel_mps2: Vec3,
    /// Sensör sıcaklığı (°C). Sıcaklık bağımlı bias düzeltmesi için taşınır.
    pub temp_c: f32,
}

impl ImuSample {
    /// Örnek sağlıklı mı: tüm bileşenler sonlu ve gyro makul aralıkta.
    ///
    /// Eşik 35 rad/s (~2000 °/s) tipik MEMS jiroskop tam ölçek sınırıdır;
    /// üzerindeki değer doyum veya bus hatası demektir ve kestirime girmemesi
    /// gerekir.
    #[must_use]
    pub fn is_plausible(&self) -> bool {
        self.gyro_rps.is_finite()
            && self.accel_mps2.is_finite()
            && self.gyro_rps.max_abs() < 35.0
            && self.accel_mps2.max_abs() < 400.0
    }
}

/// Manyetometre örneği.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MagSample {
    /// Örneğin alındığı an.
    pub t: Timestamp,
    /// Hangi manyetometre.
    pub id: SensorId,
    /// Manyetik alan, gövde çerçevesi, Gauss.
    pub field_gauss: Vec3,
}

/// Barometre örneği.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BaroSample {
    /// Örneğin alındığı an.
    pub t: Timestamp,
    /// Hangi barometre.
    pub id: SensorId,
    /// Mutlak basınç, Pascal.
    pub pressure_pa: f32,
    /// Sensör sıcaklığı, °C.
    pub temp_c: f32,
}

/// GNSS çözüm tipi.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum GnssFixType {
    /// Çözüm yok.
    #[default]
    NoFix,
    /// 2B çözüm (yükseklik güvenilmez).
    Fix2d,
    /// 3B çözüm.
    Fix3d,
    /// Diferansiyel düzeltmeli 3B.
    Dgps,
    /// RTK float.
    RtkFloat,
    /// RTK sabitlenmiş.
    RtkFixed,
}

impl GnssFixType {
    /// Yatay konum kullanılabilir mi.
    #[must_use]
    pub fn has_horizontal(self) -> bool {
        !matches!(self, Self::NoFix)
    }

    /// Dikey konum kullanılabilir mi.
    #[must_use]
    pub fn has_vertical(self) -> bool {
        !matches!(self, Self::NoFix | Self::Fix2d)
    }
}

/// GNSS konum çözümü.
///
/// Koordinatlar tamsayı ölçeklidir. Bunun nedeni `f64` yasağıdır: 1e-7 derece
/// çözünürlük ~1.1 cm'dir ve `i32` tüm dünyayı kapsar, oysa `f32` enlem/boylam
/// için yalnızca ~1 m çözünürlük verir — konum tutma için yetersizdir.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GnssFix {
    /// Örneğin alındığı an (yerel monotonik zaman, GNSS zamanı değil).
    pub t: Timestamp,
    /// Hangi alıcı.
    pub id: SensorId,
    /// Çözüm tipi.
    pub fix_type: GnssFixType,
    /// Enlem, 1e-7 derece.
    pub lat_1e7: i32,
    /// Boylam, 1e-7 derece.
    pub lon_1e7: i32,
    /// Elipsoit üstü yükseklik, milimetre.
    pub alt_mm: i32,
    /// NED çerçevesinde hız, m/s.
    pub vel_ned_mps: Vec3,
    /// Yatay konum doğruluğu, metre.
    pub h_acc_m: f32,
    /// Dikey konum doğruluğu, metre.
    pub v_acc_m: f32,
    /// Hız doğruluğu, m/s.
    pub s_acc_mps: f32,
    /// Kullanılan uydu sayısı.
    pub satellites: u8,
    /// UTC epoch'undan itibaren mikrosaniye. Remote ID ve İHATTYS için gerekir;
    /// kontrol döngüsü bu alanı **kullanmaz** (sıçrayabilir).
    pub utc_us: u64,
}

/// Hava hızı örneği (sabit kanat ve VTOL için).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AirspeedSample {
    /// Örneğin alındığı an.
    pub t: Timestamp,
    /// Hangi sensör.
    pub id: SensorId,
    /// Diferansiyel basınç, Pascal.
    pub diff_pressure_pa: f32,
    /// Sensör sıcaklığı, °C.
    pub temp_c: f32,
}

/// Mesafe sensörü örneği (lidar, sonar; kara ve deniz araçlarında engel
/// algılama, hava araçlarında iniş yüksekliği).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RangeSample {
    /// Örneğin alındığı an.
    pub t: Timestamp,
    /// Hangi sensör.
    pub id: SensorId,
    /// Ölçülen mesafe, metre.
    pub distance_m: f32,
    /// Sinyal kalitesi 0..=255; 0 geçersiz demektir.
    pub quality: u8,
    /// Ölçüm yönü, gövde çerçevesinde birim vektör (aşağı bakan sensör için
    /// `(0, 0, 1)`).
    pub direction_body: Vec3,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ornek(gyro: Vec3, accel: Vec3) -> ImuSample {
        ImuSample {
            t: Timestamp::ZERO,
            id: SensorId(0),
            gyro_rps: gyro,
            accel_mps2: accel,
            temp_c: 25.0,
        }
    }

    #[test]
    fn durgun_imu_makul() {
        let s = ornek(Vec3::ZERO, Vec3::new(0.0, 0.0, -9.81));
        assert!(s.is_plausible());
    }

    #[test]
    fn doymus_gyro_reddedilir() {
        let s = ornek(Vec3::new(100.0, 0.0, 0.0), Vec3::new(0.0, 0.0, -9.81));
        assert!(!s.is_plausible());
    }

    #[test]
    fn nan_reddedilir() {
        let s = ornek(Vec3::ZERO, Vec3::new(f32::NAN, 0.0, 0.0));
        assert!(!s.is_plausible());
    }

    #[test]
    fn fix_tipi_yetenekleri() {
        assert!(!GnssFixType::NoFix.has_horizontal());
        assert!(GnssFixType::Fix2d.has_horizontal());
        assert!(!GnssFixType::Fix2d.has_vertical());
        assert!(GnssFixType::Fix3d.has_vertical());
        assert!(GnssFixType::RtkFixed.has_vertical());
    }
}
