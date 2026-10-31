// SPDX-License-Identifier: GPL-3.0-or-later
//! `Vec3` ve `Quat` için `libm` gerektiren işlemler (uzantı trait'leri).
//!
//! Kuaterniyon kuralı: Hamilton çarpımı, `w, x, y, z` sırası, gövdeden
//! dünyaya (NED) dönüşüm: `v_ned = q ⊗ v_body ⊗ q*`. Euler açıları
//! havacılık sırasıdır: önce yaw (z), sonra pitch (y), sonra roll (x),
//! yani `R = Rz(yaw)·Ry(pitch)·Rx(roll)`.

use crate::mat::Mat3;
use core_types::{Quat, Vec3};

/// Bu eşiğin altındaki uzunluklar sıfır kabul edilir (normalizasyon nötr
/// değer döner).
const TINY: f32 = 1e-12;

/// `Vec3` uzantıları.
pub trait Vec3Ext: Sized {
    /// Öklid uzunluğu.
    fn norm(self) -> f32;
    /// Birim vektör; sıfır veya sonlu olmayan vektör için `None`.
    fn try_normalize(self) -> Option<Self>;
    /// Birim vektör; tanımsızsa sıfır vektörü (nötr değer).
    fn normalize_or_zero(self) -> Self;
}

impl Vec3Ext for Vec3 {
    fn norm(self) -> f32 {
        libm::sqrtf(self.norm_squared())
    }

    fn try_normalize(self) -> Option<Self> {
        let n = self.norm();
        (n > TINY && n.is_finite()).then(|| self * (1.0 / n))
    }

    fn normalize_or_zero(self) -> Self {
        self.try_normalize().unwrap_or(Self::ZERO)
    }
}

/// `Quat` uzantıları.
pub trait QuatExt: Sized {
    /// Hamilton çarpımı `self ⊗ o` (önce `o`, sonra `self` dönmesi).
    #[must_use]
    fn compose(self, o: Self) -> Self;
    /// Uzunluk.
    fn norm(self) -> f32;
    /// Birim kuaterniyon; sıfır veya sonlu değilse birim (dönmesiz).
    #[must_use]
    fn normalize(self) -> Self;
    /// Gövdeden dünyaya döndürür: `q ⊗ v ⊗ q*`.
    fn rotate(self, v: Vec3) -> Vec3;
    /// Dünyadan gövdeye döndürür: `q* ⊗ v ⊗ q`.
    fn rotate_inv(self, v: Vec3) -> Vec3;
    /// Dönme vektöründen (eksen × açı) kuaterniyon: SO(3) üsteli.
    fn from_rotvec(phi: Vec3) -> Self;
    /// Kuaterniyondan dönme vektörü: SO(3) logaritması, `|φ| ≤ π`.
    fn to_rotvec(self) -> Vec3;
    /// Dönme matrisi (gövdeden dünyaya).
    fn to_mat3(self) -> Mat3;
    /// Dönme matrisinden kuaterniyon (Shepperd yöntemi, her açıda kararlı).
    fn from_mat3(r: &Mat3) -> Self;
    /// Euler açılarından (roll, pitch, yaw), radyan.
    fn from_euler(roll: f32, pitch: f32, yaw: f32) -> Self;
    /// Euler açıları `(roll, pitch, yaw)`, radyan.
    fn to_euler(self) -> Vec3;
    /// İki yönelim arasındaki en kısa dönme açısı, `[0, π]`.
    fn angle_to(self, o: Self) -> f32;
}

impl QuatExt for Quat {
    fn compose(self, o: Self) -> Self {
        let (a, b) = (self, o);
        Self::new(
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        )
    }

    fn norm(self) -> f32 {
        libm::sqrtf(self.norm_squared())
    }

    fn normalize(self) -> Self {
        let n = self.norm();
        if !n.is_finite() || n <= TINY {
            return Self::IDENTITY;
        }
        let k = 1.0 / n;
        Self::new(self.w * k, self.x * k, self.y * k, self.z * k)
    }

    fn rotate(self, v: Vec3) -> Vec3 {
        // v' = v + 2w(u×v) + 2u×(u×v); kuaterniyon çarpımından daha ucuz.
        let u = self.vector();
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }

    fn rotate_inv(self, v: Vec3) -> Vec3 {
        self.conjugate().rotate(v)
    }

    fn from_rotvec(phi: Vec3) -> Self {
        let th2 = phi.norm_squared();
        let th = libm::sqrtf(th2);
        // sin(θ/2)/θ: küçük açıda Taylor açılımı (0/0 yok).
        let (s, c) = if th < 1e-4 {
            (0.5 - th2 / 48.0, 1.0 - th2 / 8.0)
        } else {
            let (sh, ch) = libm::sincosf(0.5 * th);
            (sh / th, ch)
        };
        Self::new(c, phi.x * s, phi.y * s, phi.z * s)
    }

    fn to_rotvec(self) -> Vec3 {
        // Çift kaplama: q ve -q aynı dönme; w ≥ 0 seçilerek |φ| ≤ π tutulur.
        let q = if self.w < 0.0 {
            Self::new(-self.w, -self.x, -self.y, -self.z)
        } else {
            self
        };
        let v = q.vector();
        let s = v.norm();
        if s < 1e-6 {
            // θ ≈ 2s/w; Taylor: φ ≈ 2v/w · (1 - s²/(3w²)).
            let w = if q.w > TINY { q.w } else { 1.0 };
            return v * (2.0 / w * (1.0 - s * s / (3.0 * w * w)));
        }
        let th = 2.0 * libm::atan2f(s, q.w);
        v * (th / s)
    }

    fn to_mat3(self) -> Mat3 {
        let Self { w, x, y, z } = self;
        let (xx, yy, zz) = (x * x, y * y, z * z);
        let (xy, xz, yz) = (x * y, x * z, y * z);
        let (wx, wy, wz) = (w * x, w * y, w * z);
        Mat3::from_rows([
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ])
    }

    fn from_mat3(r: &Mat3) -> Self {
        let m = &r.m;
        let tr = m[0][0] + m[1][1] + m[2][2];
        // En büyük bileşen önce bulunur; böylece bölen asla küçük olmaz.
        let q = if tr > m[0][0] && tr > m[1][1] && tr > m[2][2] {
            let s = 2.0 * libm::sqrtf((1.0 + tr).max(0.0));
            Self::new(
                0.25 * s,
                (m[2][1] - m[1][2]) / s,
                (m[0][2] - m[2][0]) / s,
                (m[1][0] - m[0][1]) / s,
            )
        } else if m[0][0] >= m[1][1] && m[0][0] >= m[2][2] {
            let s = 2.0 * libm::sqrtf((1.0 + m[0][0] - m[1][1] - m[2][2]).max(0.0));
            Self::new(
                (m[2][1] - m[1][2]) / s,
                0.25 * s,
                (m[0][1] + m[1][0]) / s,
                (m[0][2] + m[2][0]) / s,
            )
        } else if m[1][1] >= m[2][2] {
            let s = 2.0 * libm::sqrtf((1.0 + m[1][1] - m[0][0] - m[2][2]).max(0.0));
            Self::new(
                (m[0][2] - m[2][0]) / s,
                (m[0][1] + m[1][0]) / s,
                0.25 * s,
                (m[1][2] + m[2][1]) / s,
            )
        } else {
            let s = 2.0 * libm::sqrtf((1.0 + m[2][2] - m[0][0] - m[1][1]).max(0.0));
            Self::new(
                (m[1][0] - m[0][1]) / s,
                (m[0][2] + m[2][0]) / s,
                (m[1][2] + m[2][1]) / s,
                0.25 * s,
            )
        };
        q.normalize()
    }

    fn from_euler(roll: f32, pitch: f32, yaw: f32) -> Self {
        let (sr, cr) = libm::sincosf(0.5 * roll);
        let (sp, cp) = libm::sincosf(0.5 * pitch);
        let (sy, cy) = libm::sincosf(0.5 * yaw);
        Self::new(
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )
    }

    fn to_euler(self) -> Vec3 {
        let Self { w, x, y, z } = self;
        let roll = libm::atan2f(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
        // asin argümanı yuvarlama ile ±1'i aşabilir; kırpılmazsa NaN olur.
        let sp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
        let pitch = libm::asinf(sp);
        let yaw = libm::atan2f(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
        Vec3::new(roll, pitch, yaw)
    }

    fn angle_to(self, o: Self) -> f32 {
        self.conjugate().compose(o).to_rotvec().norm()
    }
}

/// Açıyı `(-π, π]` aralığına sarar. Sonlu olmayan girdi `0` döner (nötr).
#[must_use]
pub fn wrap_pi(a: f32) -> f32 {
    use core::f32::consts::PI;
    if !a.is_finite() {
        return 0.0;
    }
    let w = libm::remainderf(a, 2.0 * PI);
    if w <= -PI { w + 2.0 * PI } else { w }
}
