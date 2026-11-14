// SPDX-License-Identifier: GPL-3.0-or-later
//! Kestirilen araç durumu.
//!
//! Bu yapı InEKF'in dışa açtığı **yorumlanmış** durumdur: filtrenin iç
//! gösterimi (Lie grubu elemanı ve kovaryans) `core-estimator` içinde kalır.
//! Kontrol katmanı buradaki alanları görür, filtre matematiğini görmez.
//!
//! Alan-bağımsızlık burada somutlaşır: aynı yapı multikopter, sabit kanat,
//! rover ve su üstü aracı için kullanılır. Araç tipine göre bazı alanlar
//! anlamsızdır (bir rover için `pos_ned_m.z` zemin kotudur, kontrol edilen bir
//! büyüklük değildir) ve bunu [`crate::vehicle_spec::DofSpec`] belirler.

use crate::time::Timestamp;
use crate::vec::{Quat, Vec3};

/// Durumun hangi bileşenlerinin güvenilir olduğunu bildiren bayraklar.
///
/// Kontrol katmanı bir büyüklüğü kullanmadan önce ilgili bayrağı kontrol etmek
/// zorundadır. Bu, "GNSS yokken konum tutmaya çalışmak" sınıfı hataları tip
/// seviyesinde görünür kılar.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct StateFlags {
    /// Yönelim kestirimi yakınsadı.
    pub attitude_valid: bool,
    /// Yatay hız kestirimi geçerli.
    pub horizontal_velocity_valid: bool,
    /// Yatay konum kestirimi geçerli.
    pub horizontal_position_valid: bool,
    /// Dikey (yükseklik) kestirimi geçerli.
    pub vertical_valid: bool,
    /// Manyetik yön (heading) kestirimi geçerli.
    pub heading_valid: bool,
    /// Filtre başlatma tamamlandı.
    pub initialized: bool,
}

impl StateFlags {
    /// Yönelim kontrolü için yeterli mi.
    #[must_use]
    pub fn supports_attitude_control(self) -> bool {
        self.initialized && self.attitude_valid
    }

    /// Konum tutma için yeterli mi.
    #[must_use]
    pub fn supports_position_control(self) -> bool {
        // Heading too: a velocity command is turned into a tilt in the
        // body frame, so with an unknown heading the vehicle accelerates
        // in the wrong direction and the loop is unstable.
        self.supports_attitude_control()
            && self.heading_valid
            && self.horizontal_position_valid
            && self.horizontal_velocity_valid
            && self.vertical_valid
    }
}

/// Kestirilen durum.
///
/// Konum, ilk arm anında sabitlenen yerel bir NED başlangıcına göredir; küresel
/// koordinatlar ayrıca taşınır (`origin_lat_1e7` ve `origin_lon_1e7`), çünkü
/// `f32` ile enlem/boylam taşımak ~1 m hata demektir ve konum tutma için
/// yetersizdir.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct State {
    /// Durumun geçerli olduğu an.
    pub t: Timestamp,
    /// Yerel NED çerçevesinde konum, metre.
    pub pos_ned_m: Vec3,
    /// Yerel NED çerçevesinde hız, m/s.
    pub vel_ned_mps: Vec3,
    /// Gövdeden NED'e dönüşüm (yönelim).
    pub att: Quat,
    /// Bias düzeltmesi uygulanmış açısal hız, gövde çerçevesi, rad/s.
    pub gyro_rps: Vec3,
    /// Kestirilen jiroskop bias'ı, rad/s.
    pub gyro_bias_rps: Vec3,
    /// Kestirilen ivmeölçer bias'ı, m/s².
    pub accel_bias_mps2: Vec3,
    /// Kestirilen rüzgâr / akıntı hızı, NED, m/s.
    ///
    /// Hava araçlarında rüzgâr, deniz araçlarında yüzey akıntısı olarak
    /// yorumlanır; kara araçlarında sıfır tutulur. Aynı ölçüm modeli çerçevesi
    /// üç alanda da bu alanı besler.
    pub wind_ned_mps: Vec3,
    /// Yerel NED başlangıcının enlemi, 1e-7 derece.
    pub origin_lat_1e7: i32,
    /// Yerel NED başlangıcının boylamı, 1e-7 derece.
    pub origin_lon_1e7: i32,
    /// Yerel NED başlangıcının elipsoit üstü yüksekliği, milimetre.
    pub origin_alt_mm: i32,
    /// Hangi bileşenler güvenilir.
    pub flags: StateFlags,
}

impl Default for State {
    fn default() -> Self {
        Self {
            t: Timestamp::ZERO,
            pos_ned_m: Vec3::ZERO,
            vel_ned_mps: Vec3::ZERO,
            att: Quat::IDENTITY,
            gyro_rps: Vec3::ZERO,
            gyro_bias_rps: Vec3::ZERO,
            accel_bias_mps2: Vec3::ZERO,
            wind_ned_mps: Vec3::ZERO,
            origin_lat_1e7: 0,
            origin_lon_1e7: 0,
            origin_alt_mm: 0,
            flags: StateFlags::default(),
        }
    }
}

impl State {
    /// Yerden yükseklik (NED'de aşağı pozitif olduğu için işaret çevrilir).
    #[must_use]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned_m.z
    }

    /// Dikey hız, yukarı pozitif.
    #[must_use]
    pub fn climb_rate_mps(&self) -> f32 {
        -self.vel_ned_mps.z
    }

    /// Karesel yatay hız (`sqrt`'siz; eşik karşılaştırmaları için).
    #[must_use]
    pub fn ground_speed_squared(&self) -> f32 {
        let v = self.vel_ned_mps;
        v.x * v.x + v.y * v.y
    }

    /// Tüm kestirim alanları sonlu mu.
    ///
    /// Filtre ışınlaması (divergence) sonrası `NaN` yayılmasını kontrol
    /// katmanına girmeden yakalamak için `step` sonunda kontrol edilir.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.pos_ned_m.is_finite()
            && self.vel_ned_mps.is_finite()
            && self.att.is_finite()
            && self.gyro_rps.is_finite()
            && self.gyro_bias_rps.is_finite()
            && self.accel_bias_mps2.is_finite()
            && self.wind_ned_mps.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn varsayilan_durum_gecersizdir() {
        let s = State::default();
        // Başlatılmamış filtre hiçbir kontrol katmanını yetkilendirmemeli.
        assert!(!s.flags.supports_attitude_control());
        assert!(!s.flags.supports_position_control());
        assert!(s.is_finite());
    }

    #[test]
    fn ned_isaret_donusumleri() {
        let s = State {
            pos_ned_m: Vec3::new(0.0, 0.0, -25.0),
            vel_ned_mps: Vec3::new(3.0, 4.0, -1.5),
            ..State::default()
        };
        assert_eq!(s.altitude_m(), 25.0);
        assert_eq!(s.climb_rate_mps(), 1.5);
        assert_eq!(s.ground_speed_squared(), 25.0);
    }

    #[test]
    fn position_control_needs_attitude_and_heading() {
        let mut f = StateFlags {
            initialized: true,
            horizontal_position_valid: true,
            horizontal_velocity_valid: true,
            vertical_valid: true,
            ..StateFlags::default()
        };
        // No position control without a valid attitude...
        assert!(!f.supports_position_control());
        f.attitude_valid = true;
        // ...nor with an unknown heading: the velocity command would be
        // turned into a tilt in the wrong direction.
        assert!(!f.supports_position_control());
        f.heading_valid = true;
        assert!(f.supports_position_control());
    }

    #[test]
    fn nan_yayilmasi_yakalanir() {
        let s = State {
            vel_ned_mps: Vec3::new(f32::NAN, 0.0, 0.0),
            ..State::default()
        };
        assert!(!s.is_finite());
    }
}
