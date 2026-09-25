// SPDX-License-Identifier: GPL-3.0-or-later
//! Monotonik zaman tipleri.
//!
//! ADR-0003 gereği bu modül **bilinçli olarak** bir `now()` fonksiyonu
//! sunmaz. Zaman çekirdeğe daima argüman olarak girer; kim ürettiğini platform
//! katmanı bilir. Bu sayede aynı kod gerçek zamanda, hızlandırılmış SITL'de ve
//! log replay'inde ayrım gözetmeden koşar.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Bir referans noktasından (tipik olarak boot) itibaren geçen monotonik süre,
/// mikrosaniye çözünürlükte.
///
/// `u64` mikrosaniye ~584.000 yıl kapsar; uçuş süresince taşma mümkün değildir.
/// Duvar saati (UTC) **değildir** — UTC yalnızca telemetri ve Remote ID için
/// ayrıca taşınır, çünkü GNSS kaybında duvar saati sıçrayabilir ve kontrol
/// döngüsü asla sıçrayan bir zamana bağlanmamalıdır.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Timestamp {
    micros: u64,
}

impl Timestamp {
    /// Referans noktasının kendisi.
    pub const ZERO: Self = Self { micros: 0 };

    /// Mikrosaniyeden kurar.
    #[must_use]
    pub const fn from_micros(micros: u64) -> Self {
        Self { micros }
    }

    /// Milisaniyeden kurar.
    #[must_use]
    pub const fn from_millis(millis: u64) -> Self {
        Self {
            micros: millis.saturating_mul(1_000),
        }
    }

    /// Mikrosaniye olarak ham değer.
    #[must_use]
    pub const fn as_micros(self) -> u64 {
        self.micros
    }

    /// Milisaniyeye yuvarlar (aşağı).
    #[must_use]
    pub const fn as_millis(self) -> u64 {
        self.micros / 1_000
    }

    /// Saniye cinsinden `f32`.
    ///
    /// Uyarı: uzun koşumlarda `f32` mantis çözünürlüğü kaybolur (2^24 µs ≈ 17 s
    /// sonrasında mikrosaniye hassasiyeti gider). Fark hesapları için daima
    /// [`Timestamp::duration_since`] kullanılmalı, iki `as_secs_f32()`
    /// sonucunun çıkarılması **kullanılmamalıdır**.
    #[must_use]
    pub fn as_secs_f32(self) -> f32 {
        // Tamsayı bölme + kalan ile başlanır: doğrudan `as f32` dönüşümü büyük
        // değerlerde gereksiz hassasiyet kaybeder.
        let secs = (self.micros / 1_000_000) as f32;
        let rem = (self.micros % 1_000_000) as f32;
        secs + rem * 1e-6
    }

    /// `self` ile `earlier` arasındaki fark. `earlier` daha büyükse negatiftir;
    /// sensör zaman damgalarının sırasız gelmesi gerçek bir durumdur ve
    /// sessizce sıfıra kırpılmaz.
    #[must_use]
    pub const fn duration_since(self, earlier: Self) -> Duration {
        Duration {
            micros: self.micros as i64 - earlier.micros as i64,
        }
    }

    /// Süre ekler; taşmada doyurur.
    #[must_use]
    pub const fn saturating_add(self, d: Duration) -> Self {
        let sum = self.micros as i64 + d.micros;
        Self {
            micros: if sum < 0 { 0 } else { sum as u64 },
        }
    }

    /// Süre ekler; taşarsa `None`.
    #[must_use]
    pub const fn checked_add(self, d: Duration) -> Option<Self> {
        let sum = self.micros as i64 + d.micros;
        if sum < 0 {
            None
        } else {
            Some(Self { micros: sum as u64 })
        }
    }
}

/// İşaretli süre, mikrosaniye çözünürlükte.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Duration {
    micros: i64,
}

impl Duration {
    /// Sıfır süre.
    pub const ZERO: Self = Self { micros: 0 };

    /// Mikrosaniyeden kurar.
    #[must_use]
    pub const fn from_micros(micros: i64) -> Self {
        Self { micros }
    }

    /// Milisaniyeden kurar.
    #[must_use]
    pub const fn from_millis(millis: i64) -> Self {
        Self {
            micros: millis.saturating_mul(1_000),
        }
    }

    /// Saniyeden kurar.
    ///
    /// Rust'ta float-tamsayı `as` dönüşümü doyurucudur (saturating): aralık dışı
    /// veya NaN girdi tanımsız davranış üretmez, sınıra veya sıfıra gider.
    #[must_use]
    #[allow(clippy::cast_possible_truncation, reason = "as dönüşümü doyurucudur")]
    pub fn from_secs_f32(secs: f32) -> Self {
        Self {
            micros: (secs * 1e6) as i64,
        }
    }

    /// Frekanstan periyot kurar. `hz <= 0` ise [`Duration::ZERO`] döner.
    ///
    /// Kontrol döngüsü periyodunu tanımlamanın tercih edilen yolu budur:
    /// `Duration::from_hz(1000.0)` gibi bir çağrı, elle yazılmış `1000` µs
    /// sabitinden daha az hata yapar.
    #[must_use]
    #[allow(clippy::cast_possible_truncation, reason = "as dönüşümü doyurucudur")]
    pub fn from_hz(hz: f32) -> Self {
        if hz <= 0.0 {
            return Self::ZERO;
        }
        Self {
            micros: (1e6 / hz) as i64,
        }
    }

    /// Mikrosaniye olarak ham değer.
    #[must_use]
    pub const fn as_micros(self) -> i64 {
        self.micros
    }

    /// Saniye cinsinden `f32`. Kontrol adımı `dt` değeri olarak kullanılır.
    #[must_use]
    pub fn as_secs_f32(self) -> f32 {
        let secs = (self.micros / 1_000_000) as f32;
        let rem = (self.micros % 1_000_000) as f32;
        secs + rem * 1e-6
    }

    /// Negatif mi.
    #[must_use]
    pub const fn is_negative(self) -> bool {
        self.micros < 0
    }

    /// Mutlak değer.
    #[must_use]
    pub const fn abs(self) -> Self {
        Self {
            micros: self.micros.saturating_abs(),
        }
    }
}

impl Add for Duration {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            micros: self.micros.saturating_add(rhs.micros),
        }
    }
}

impl Sub for Duration {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self {
            micros: self.micros.saturating_sub(rhs.micros),
        }
    }
}

impl Neg for Duration {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            micros: self.micros.saturating_neg(),
        }
    }
}

impl Mul<u32> for Duration {
    type Output = Self;
    fn mul(self, rhs: u32) -> Self {
        Self {
            micros: self.micros.saturating_mul(i64::from(rhs)),
        }
    }
}

impl Div<u32> for Duration {
    type Output = Self;
    /// `rhs == 0` ise [`Duration::ZERO`] döner: çekirdek kodda panik yoktur.
    fn div(self, rhs: u32) -> Self {
        if rhs == 0 {
            return Self::ZERO;
        }
        Self {
            micros: self.micros / i64::from(rhs),
        }
    }
}

impl AddAssign for Duration {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl SubAssign for Duration {
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl Add<Duration> for Timestamp {
    type Output = Self;
    fn add(self, rhs: Duration) -> Self {
        self.saturating_add(rhs)
    }
}

impl Sub for Timestamp {
    type Output = Duration;
    fn sub(self, rhs: Self) -> Duration {
        self.duration_since(rhs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fark_negatif_olabilir() {
        let erken = Timestamp::from_micros(100);
        let gec = Timestamp::from_micros(400);
        assert_eq!(gec.duration_since(erken).as_micros(), 300);
        // Sırasız sensör örneği: fark negatif kalmalı, sıfıra kırpılmamalı.
        assert_eq!(erken.duration_since(gec).as_micros(), -300);
        assert!(erken.duration_since(gec).is_negative());
    }

    #[test]
    fn frekanstan_periyot() {
        assert_eq!(Duration::from_hz(1000.0).as_micros(), 1_000);
        assert_eq!(Duration::from_hz(400.0).as_micros(), 2_500);
        // Geçersiz frekans panik değil sıfır üretir.
        assert_eq!(Duration::from_hz(0.0), Duration::ZERO);
        assert_eq!(Duration::from_hz(-5.0), Duration::ZERO);
    }

    #[test]
    fn saniye_donusumu_uzun_surede_hassas() {
        // 3 saat 25 dakika: naif `micros as f32` burada mikrosaniyeleri yer.
        let t = Timestamp::from_micros(12_300_000_123);
        let s = t.as_secs_f32();
        assert!((s - 12_300.0).abs() < 0.01, "beklenen ~12300, bulunan {s}");
    }

    #[test]
    fn sifira_bolme_panik_etmez() {
        assert_eq!(Duration::from_millis(10) / 0, Duration::ZERO);
    }

    #[test]
    fn timestamp_negatife_dusmez() {
        let t = Timestamp::from_micros(100);
        assert_eq!(
            t.saturating_add(Duration::from_micros(-500)),
            Timestamp::ZERO
        );
        assert_eq!(t.checked_add(Duration::from_micros(-500)), None);
    }
}
