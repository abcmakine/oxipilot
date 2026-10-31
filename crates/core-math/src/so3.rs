// SPDX-License-Identifier: GPL-3.0-or-later
//! SO(3): üstel/logaritma eşlemeleri ve sol Jacobian.
//!
//! Kurallar (Rodrigues formülünden doğrudan):
//!
//! ```text
//! Exp(φ)  = I + a·φ^ + b·φ^²            a = sin θ / θ,  b = (1 - cos θ) / θ²
//! J_l(φ)  = I + b·φ^ + c·φ^²            c = (θ - sin θ) / θ³
//! J_l⁻¹(φ)= I - ½·φ^ + d·φ^²            d = 1/θ² - (1 + cos θ) / (2θ sin θ)
//! ```
//!
//! `J_l`, `Exp(φ + δ) ≈ Exp(J_l(φ)·δ)·Exp(φ)` ilişkisini sağlar (testli).
//! θ küçükken katsayılar Taylor serisinden hesaplanır; 0/0 oluşmaz.
//! Logaritma kuaterniyon üzerinden alınır ([`crate::QuatExt::to_rotvec`]):
//! θ ≈ π civarında da kararlıdır.

use crate::ext::QuatExt;
use crate::mat::Mat3;
use core_types::{Quat, Vec3};

/// Taylor eşiği (rad). `(θ - sin θ)/θ³` ve `J_l⁻¹` katsayısı `f32`'de
/// yıkıcı sadeleşmeye (catastrophic cancellation) uğrar: θ = 1e-3'te kapalı
/// form %10 hatalıdır. Bu eşiğin altında seri kullanılır; eşikte serinin
/// kesme hatası ~1e-10, kapalı formun yuvarlama hatası ~1e-5 bağıldır.
const SERIES: f32 = 0.2;

/// Rodrigues katsayıları `(a, b, c)`.
fn coeffs(th2: f32) -> (f32, f32, f32) {
    let th = libm::sqrtf(th2);
    if th < 1e-6 {
        return (1.0, 0.5, 1.0 / 6.0);
    }
    let (s, _) = libm::sincosf(th);
    // b = (1 - cos θ)/θ² = 2 sin²(θ/2)/θ²: sadeleşmesiz biçim.
    let sh = libm::sinf(0.5 * th);
    let b = 2.0 * sh * sh / th2;
    let c = if th < SERIES {
        1.0 / 6.0 - th2 / 120.0 + th2 * th2 / 5040.0
    } else {
        (th - s) / (th2 * th)
    };
    (s / th, b, c)
}

/// `Exp(φ)`: dönme vektöründen dönme matrisi.
#[must_use]
pub fn exp(phi: Vec3) -> Mat3 {
    let (a, b, _) = coeffs(phi.norm_squared());
    let k = Mat3::skew(phi);
    Mat3::IDENTITY + k.scale(a) + (k * k).scale(b)
}

/// `Log(R)`: dönme matrisinden dönme vektörü, `|φ| ≤ π`.
#[must_use]
pub fn log(r: &Mat3) -> Vec3 {
    Quat::from_mat3(r).to_rotvec()
}

/// Sol Jacobian `J_l(φ)`.
#[must_use]
pub fn left_jacobian(phi: Vec3) -> Mat3 {
    let (_, b, c) = coeffs(phi.norm_squared());
    let k = Mat3::skew(phi);
    Mat3::IDENTITY + k.scale(b) + (k * k).scale(c)
}

/// Sol Jacobian'ın tersi `J_l⁻¹(φ)`. `|φ|` 2π'ye yaklaştığında tekildir;
/// logaritma `|φ| ≤ π` döndürdüğü için grup işlemlerinde bu bölgeye
/// girilmez.
#[must_use]
pub fn left_jacobian_inv(phi: Vec3) -> Mat3 {
    let th2 = phi.norm_squared();
    let th = libm::sqrtf(th2);
    let d = if th < SERIES {
        1.0 / 12.0 + th2 / 720.0 + th2 * th2 / 30240.0
    } else {
        let (s, c) = libm::sincosf(th);
        let den = 2.0 * th * s;
        if den.abs() < 1e-9 {
            // θ = π: J_l⁻¹ sonlu kalır; c → 1/π² - 0.
            1.0 / th2
        } else {
            1.0 / th2 - (1.0 + c) / den
        }
    };
    let k = Mat3::skew(phi);
    Mat3::IDENTITY - k.scale(0.5) + (k * k).scale(d)
}

/// Dönme matrisini en yakın ortogonal matrise geri çeker (kuaterniyon
/// üzerinden). Uzun entegrasyonlarda biriken ortogonallik kaybını siler.
#[must_use]
pub fn orthonormalize(r: &Mat3) -> Mat3 {
    Quat::from_mat3(r).to_mat3()
}
