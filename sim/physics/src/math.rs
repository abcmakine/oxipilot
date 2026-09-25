// SPDX-License-Identifier: Apache-2.0
//! Simülasyonun küçük vektör ve kuaterniyon matematiği.
//!
//! Çekirdekteki (`core-types`/`core-math`, GPL) karşılıklarından bilinçli
//! olarak bağımsızdır; bkz. crate dokümantasyonundaki lisans notu.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub};

/// Üç boyutlu vektör.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct V3 {
    /// x
    pub x: f32,
    /// y
    pub y: f32,
    /// z
    pub z: f32,
}

impl V3 {
    /// Sıfır.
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

    /// İç çarpım.
    #[must_use]
    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Dış çarpım.
    #[must_use]
    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    /// Uzunluk.
    #[must_use]
    pub fn norm(self) -> f32 {
        libm::sqrtf(self.dot(self))
    }

    /// Bileşen bazında çarpım (köşegen matrisle çarpım).
    #[must_use]
    pub fn hadamard(self, o: Self) -> Self {
        Self::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }
}

impl Add for V3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl AddAssign for V3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl Sub for V3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Neg for V3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f32> for V3 {
    type Output = Self;
    fn mul(self, s: f32) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Div<f32> for V3 {
    type Output = Self;
    fn div(self, s: f32) -> Self {
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

/// Birim kuaterniyon (Hamilton, `w, x, y, z`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Quat {
    /// Skaler.
    pub w: f32,
    /// x
    pub x: f32,
    /// y
    pub y: f32,
    /// z
    pub z: f32,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Quat {
    /// Dönmesiz.
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Euler açılarından (ZYX sırası: önce yaw, sonra pitch, sonra roll),
    /// radyan. Başlangıç koşulu vermek için.
    #[must_use]
    pub fn from_euler(roll: f32, pitch: f32, yaw: f32) -> Self {
        let (sr, cr) = libm::sincosf(roll * 0.5);
        let (sp, cp) = libm::sincosf(pitch * 0.5);
        let (sy, cy) = libm::sincosf(yaw * 0.5);
        Self {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
    }

    /// Eşlenik.
    #[must_use]
    pub const fn conj(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Normalize eder. Sıfır kuaterniyon birime döner.
    #[must_use]
    pub fn normalized(self) -> Self {
        let n = libm::sqrtf(self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z);
        if n <= f32::EPSILON {
            return Self::IDENTITY;
        }
        Self {
            w: self.w / n,
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
        }
    }

    /// Gövde çerçevesindeki vektörü dünya çerçevesine döndürür.
    #[must_use]
    pub fn rotate(self, v: V3) -> V3 {
        // v' = v + 2w(q×v) + 2 q×(q×v)
        let q = V3::new(self.x, self.y, self.z);
        let t = q.cross(v) * 2.0;
        v + t * self.w + q.cross(t)
    }

    /// Dünya çerçevesindeki vektörü gövde çerçevesine döndürür.
    #[must_use]
    pub fn rotate_inv(self, v: V3) -> V3 {
        self.conj().rotate(v)
    }

    /// Gövde açısal hızıyla `dt` kadar ilerletir: `q ← q ⊗ exp(ω·dt/2)`.
    ///
    /// Üstel eşleme kapalı formda hesaplanır; küçük açı yaklaşımı
    /// (`q + ½ q ⊗ ω dt`) yüksek dönüş hızlarında normu hızla bozar.
    #[must_use]
    pub fn integrate(self, omega_body: V3, dt: f32) -> Self {
        let angle = omega_body.norm() * dt;
        if angle < 1e-9 {
            return self;
        }
        let axis = omega_body / omega_body.norm();
        let (s, c) = libm::sincosf(angle * 0.5);
        let dq = Self {
            w: c,
            x: axis.x * s,
            y: axis.y * s,
            z: axis.z * s,
        };
        (self * dq).normalized()
    }
}

impl Mul for Quat {
    type Output = Self;
    /// Hamilton çarpımı.
    fn mul(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn yakin(a: V3, b: V3, tol: f32) -> bool {
        (a - b).norm() < tol
    }

    #[test]
    fn yaw_90_derece_kuzeyi_doguya_cevirir() {
        let q = Quat::from_euler(0.0, 0.0, core::f32::consts::FRAC_PI_2);
        // Gövde x (ileri) dünyada doğuyu göstermeli.
        assert!(yakin(
            q.rotate(V3::new(1.0, 0.0, 0.0)),
            V3::new(0.0, 1.0, 0.0),
            1e-6
        ));
        assert!(yakin(
            q.rotate_inv(V3::new(0.0, 1.0, 0.0)),
            V3::new(1.0, 0.0, 0.0),
            1e-6
        ));
    }

    #[test]
    fn integrasyon_sabit_hizda_dogru_aciya_ulasir() {
        // 1 rad/s'lik yaw, 1000 adım x 1 ms = 1 rad.
        let mut q = Quat::IDENTITY;
        for _ in 0..1000 {
            q = q.integrate(V3::new(0.0, 0.0, 1.0), 1e-3);
        }
        let hedef = Quat::from_euler(0.0, 0.0, 1.0);
        assert!(
            (q.w - hedef.w).abs() < 1e-4 && (q.z - hedef.z).abs() < 1e-4,
            "{q:?}"
        );
    }

    #[test]
    fn uzun_donuste_norm_korunur() {
        let mut q = Quat::from_euler(0.3, -0.2, 1.0);
        for _ in 0..200_000 {
            q = q.integrate(V3::new(7.0, -3.0, 11.0), 1e-3);
        }
        let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        assert!((n - 1.0).abs() < 1e-5, "norm={n}");
    }
}
