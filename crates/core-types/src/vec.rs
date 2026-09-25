// SPDX-License-Identifier: GPL-3.0-or-later
//! Üç boyutlu vektör ve kuaterniyon **veri** tipleri.
//!
//! Bu modül bilinçli olarak yalnızca `core` ile ifade edilebilen işlemleri
//! içerir: toplama, çıkarma, ölçekleme, iç ve dış çarpım, karesel norm.
//!
//! `sqrt`, `sin`, `atan2` gibi aşkın fonksiyonlar `no_std` ortamında `libm`
//! gerektirir; bu nedenle `norm()`, `normalize()` ve tüm Lie grubu işlemleri
//! `core-math` crate'inde uzantı trait'i olarak yaşar. Böylece `core-types`
//! sıfır bağımlılık kalır ve birim testleri hiçbir matematik kütüphanesi
//! olmadan koşar.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Üç bileşenli vektör. Birim, kullanıldığı alanın adında belirtilir
/// (`gyro_rps`, `accel_mps2`, `pos_ned_m`).
///
/// Koordinat çerçevesi de alan adında taşınır: `_ned` (North-East-Down, dünya)
/// veya `_body` (araç gövdesi: x ileri, y sağ, z aşağı). Çerçeve dönüşümü
/// yalnızca `core-math` içinde yapılır.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[repr(C)]
pub struct Vec3 {
    /// Birinci bileşen.
    pub x: f32,
    /// İkinci bileşen.
    pub y: f32,
    /// Üçüncü bileşen.
    pub z: f32,
}

impl Vec3 {
    /// Sıfır vektörü.
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Yeni vektör.
    #[must_use]
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    /// Tüm bileşenleri aynı değer.
    #[must_use]
    pub const fn splat(v: f32) -> Self {
        Self { x: v, y: v, z: v }
    }

    /// İç çarpım.
    #[must_use]
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Dış çarpım.
    #[must_use]
    pub fn cross(self, o: Self) -> Self {
        Self {
            x: self.y * o.z - self.z * o.y,
            y: self.z * o.x - self.x * o.z,
            z: self.x * o.y - self.y * o.x,
        }
    }

    /// Karesel uzunluk. `sqrt` gerektirmediği için burada bulunur; `norm()`
    /// `core-math` içindedir.
    #[must_use]
    pub fn norm_squared(self) -> f32 {
        self.dot(self)
    }

    /// Bileşen bazında mutlak değer.
    #[must_use]
    pub fn abs(self) -> Self {
        Self {
            x: self.x.abs(),
            y: self.y.abs(),
            z: self.z.abs(),
        }
    }

    /// En büyük bileşenin mutlak değeri (sonsuz norm). Doyum tespitinde
    /// `sqrt`'siz bir büyüklük ölçüsü olarak kullanılır.
    #[must_use]
    pub fn max_abs(self) -> f32 {
        let a = self.abs();
        let m = if a.x > a.y { a.x } else { a.y };
        if m > a.z { m } else { a.z }
    }

    /// Bileşenleri `[-limit, limit]` aralığına kırpar.
    #[must_use]
    pub fn clamp_symmetric(self, limit: f32) -> Self {
        let c = |v: f32| {
            if v > limit {
                limit
            } else if v < -limit {
                -limit
            } else {
                v
            }
        };
        Self {
            x: c(self.x),
            y: c(self.y),
            z: c(self.z),
        }
    }

    /// Tüm bileşenler sonlu mu (NaN ve sonsuz değil).
    ///
    /// Sensör sürücüleri ve kestirimci arasındaki sözleşmenin bir parçasıdır:
    /// geçersiz örnek kestirime **girmez**, olay olarak raporlanır.
    ///
    /// `is_finite` `core` içinde tanımlıdır; `libm` gerektirmez.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// Dizi gösterimi (matris arayüzleri ve log serileştirmesi için).
    #[must_use]
    pub const fn to_array(self) -> [f32; 3] {
        [self.x, self.y, self.z]
    }

    /// Diziden kurar.
    #[must_use]
    pub const fn from_array(a: [f32; 3]) -> Self {
        Self {
            x: a[0],
            y: a[1],
            z: a[2],
        }
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f32> for Vec3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Mul<Vec3> for f32 {
    type Output = Vec3;
    fn mul(self, v: Vec3) -> Vec3 {
        v * self
    }
}

impl Div<f32> for Vec3 {
    type Output = Self;
    /// Sıfıra bölme çekirdekte panik değil `NaN` üretmemesi için engellenir:
    /// `s == 0.0` ise sıfır vektörü döner ve çağıran taraf bunu doyum olarak
    /// görür.
    fn div(self, s: f32) -> Self {
        if s == 0.0 {
            return Self::ZERO;
        }
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl SubAssign for Vec3 {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

/// Birim kuaterniyon ile temsil edilen yönelim (gövdeden dünyaya dönüşüm).
///
/// Sıralama `w, x, y, z`. Yalnızca veri tutar; çarpım, normalizasyon, log/exp
/// eşlemeleri ve dönme matrisine dönüşüm `core-math` içindedir.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[repr(C)]
pub struct Quat {
    /// Skaler bileşen.
    pub w: f32,
    /// Birinci vektör bileşeni.
    pub x: f32,
    /// İkinci vektör bileşeni.
    pub y: f32,
    /// Üçüncü vektör bileşeni.
    pub z: f32,
}

impl Quat {
    /// Birim (dönmesiz) kuaterniyon.
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Bileşenlerden kurar. Normalize edildiği **varsayılmaz**; normalizasyon
    /// `core-math` sorumluluğundadır.
    #[must_use]
    pub const fn new(w: f32, x: f32, y: f32, z: f32) -> Self {
        Self { w, x, y, z }
    }

    /// Eşlenik (birim kuaterniyon için ters dönme).
    #[must_use]
    pub const fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Vektör kısmı.
    #[must_use]
    pub const fn vector(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    /// Karesel norm (`sqrt`'siz sağlık kontrolü için).
    #[must_use]
    pub fn norm_squared(self) -> f32 {
        self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z
    }

    /// Tüm bileşenler sonlu mu.
    #[must_use]
    pub fn is_finite(self) -> bool {
        self.w.is_finite() && self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// Dizi gösterimi `[w, x, y, z]`.
    #[must_use]
    pub const fn to_array(self) -> [f32; 4] {
        [self.w, self.x, self.y, self.z]
    }
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dis_carpim_sag_el_kurali() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        assert_eq!(x.cross(y), Vec3::new(0.0, 0.0, 1.0));
        assert_eq!(y.cross(x), Vec3::new(0.0, 0.0, -1.0));
    }

    #[test]
    fn sifira_bolme_nan_uretmez() {
        let v = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(v / 0.0, Vec3::ZERO);
        assert!((v / 0.0).is_finite());
    }

    #[test]
    fn gecersiz_deger_yakalanir() {
        assert!(Vec3::new(1.0, 2.0, 3.0).is_finite());
        assert!(!Vec3::new(f32::NAN, 0.0, 0.0).is_finite());
        assert!(!Vec3::new(0.0, f32::INFINITY, 0.0).is_finite());
        assert!(!Vec3::new(0.0, 0.0, f32::NEG_INFINITY).is_finite());
    }

    #[test]
    fn sonsuz_norm_ve_kirpma() {
        assert_eq!(Vec3::new(-4.0, 2.0, 3.0).max_abs(), 4.0);
        assert_eq!(
            Vec3::new(-4.0, 2.0, 3.0).clamp_symmetric(2.5),
            Vec3::new(-2.5, 2.0, 2.5)
        );
    }

    #[test]
    fn kuaterniyon_eslenigi() {
        let q = Quat::new(0.5, 0.5, 0.5, 0.5);
        assert_eq!(q.conjugate(), Quat::new(0.5, -0.5, -0.5, -0.5));
        assert!((q.norm_squared() - 1.0).abs() < 1e-6);
        assert_eq!(Quat::default(), Quat::IDENTITY);
    }
}
