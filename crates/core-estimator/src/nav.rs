// SPDX-License-Identifier: GPL-3.0-or-later
//! Seyrüsefer durumu, IMU öngörüsü ve hata dinamiği Jacobian'ı.
//!
//! Buradaki fonksiyonlar saf fonksiyonlardır (durum almaz, yan etkisiz):
//! testler gerçek ve kestirilen yörüngeyi aynı fonksiyonla ilerletip
//! Jacobian'ı sayısal türevle karşılaştırır.

use core_math::se23::{self, Se23, Tangent};
use core_math::{Mat, Mat3, QuatExt};
use core_types::{Quat, Vec3};

/// Hata durumu boyutu: dönme 3 + hız 3 + konum 3 + gyro bias 3 + ivme bias 3.
pub const N: usize = 15;
/// Hata durumunda dönme bloğunun başı.
pub const IR: usize = 0;
/// Hız bloğu.
pub const IV: usize = 3;
/// Konum bloğu.
pub const IP: usize = 6;
/// Jiroskop bias bloğu.
pub const IBG: usize = 9;
/// İvmeölçer bias bloğu.
pub const IBA: usize = 12;

/// Kovaryans matrisi.
pub type Cov = Mat<N, N>;

/// Kestirilen seyrüsefer durumu: SE₂(3) elemanı `(R, v, p)` + bias'lar.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Nav {
    /// Yönelim (gövdeden NED'e). Dönme matrisi yerine kuaterniyon tutulur:
    /// her adımda normalize etmek ortogonalliği korumanın en ucuz yolu.
    pub q: Quat,
    /// Hız, NED, m/s.
    pub v: Vec3,
    /// Konum, yerel NED, m.
    pub p: Vec3,
    /// Jiroskop bias'ı, rad/s.
    pub bg: Vec3,
    /// İvmeölçer bias'ı, m/s².
    pub ba: Vec3,
}

impl Nav {
    /// Sıfır durum.
    pub const ZERO: Self = Self {
        q: Quat::IDENTITY,
        v: Vec3::ZERO,
        p: Vec3::ZERO,
        bg: Vec3::ZERO,
        ba: Vec3::ZERO,
    };

    /// Tüm alanlar sonlu mu.
    pub fn is_finite(&self) -> bool {
        self.q.is_finite()
            && self.v.is_finite()
            && self.p.is_finite()
            && self.bg.is_finite()
            && self.ba.is_finite()
    }

    /// SE₂(3) kısmı.
    pub fn group(&self) -> Se23 {
        Se23 {
            rot: self.q.to_mat3(),
            vel: self.v,
            pos: self.p,
        }
    }

    /// Düzeltme: `X⁺ = Exp(-δ)·X̂`, `b⁺ = b̂ - δ_b`.
    ///
    /// `δ`, sağ-değişmez hata `η = X̂·X⁻¹ = Exp(ξ)`'nin kestirimidir; gerçek
    /// durum `X = Exp(-ξ)·X̂` olduğundan düzeltme sola uygulanır.
    pub fn correct(&mut self, dx: &[f32; N]) {
        let mut neg: Tangent = [0.0; 9];
        for (n, d) in neg.iter_mut().zip(dx.iter()) {
            *n = -*d;
        }
        let e = Se23::exp(&neg);
        let (phi, _, _) = se23::split(&neg);
        self.q = Quat::from_rotvec(phi).compose(self.q).normalize();
        self.v = e.rot.mul_v3(self.v) + e.vel;
        self.p = e.rot.mul_v3(self.p) + e.pos;
        self.bg -= Vec3::new(dx[IBG], dx[IBG + 1], dx[IBG + 2]);
        self.ba -= Vec3::new(dx[IBA], dx[IBA + 1], dx[IBA + 2]);
    }
}

/// Bir IMU örneğiyle `dt` kadar öngörü (ortalama durum).
///
/// ```text
/// R⁺ = R·Exp((ω̃ - b_g)·dt)
/// v⁺ = v + (R(ã - b_a) + g)·dt
/// p⁺ = p + v·dt + ½(R(ã - b_a) + g)·dt²
/// ```
pub fn propagate(nav: &Nav, gyro: Vec3, accel: Vec3, g_ned: Vec3, dt: f32) -> Nav {
    let w = gyro - nav.bg;
    let a_ned = nav.q.rotate(accel - nav.ba) + g_ned;
    Nav {
        q: nav.q.compose(Quat::from_rotvec(w * dt)).normalize(),
        v: nav.v + a_ned * dt,
        p: nav.p + nav.v * dt + a_ned * (0.5 * dt * dt),
        bg: nav.bg,
        ba: nav.ba,
    }
}

/// Hata durumu geçiş matrisi `Φ ≈ I + A·dt` (öngörü öncesi durumda
/// değerlendirilir).
///
/// Sağ-değişmez hata ve bias hatası `ζ = b̂ - b` için türetilen sürekli
/// zaman hata dinamiği (modül dokümanında türetim):
///
/// ```text
/// ξ̇_R = -R̂ ζ_g
/// ξ̇_v = g^ ξ_R - v̂^R̂ ζ_g - R̂ ζ_a
/// ξ̇_p = ξ_v - p̂^R̂ ζ_g
/// ζ̇   = 0 (+ rastgele yürüyüş)
/// ```
///
/// Çekirdek blok (`ξ_R, ξ_v, ξ_p`) yalnızca `g`'ye bağlıdır, yörüngeye
/// bağlı değildir: InEKF'in tutarlılık özelliği budur. `Φ_pR` için ikinci
/// mertebe terim `½ g^ dt²` ucuz olduğu için eklenir.
pub fn transition(nav: &Nav, g_ned: Vec3, dt: f32) -> Cov {
    let r = nav.q.to_mat3();
    let gx = Mat3::skew(g_ned);
    let mut phi = Cov::IDENTITY;
    phi.set_block(IR, IBG, &r.scale(-dt));
    phi.set_block(IV, IR, &gx.scale(dt));
    phi.set_block(IV, IBG, &(Mat3::skew(nav.v) * r).scale(-dt));
    phi.set_block(IV, IBA, &r.scale(-dt));
    phi.set_block(IP, IR, &gx.scale(0.5 * dt * dt));
    phi.set_block(IP, IV, &Mat3::IDENTITY.scale(dt));
    phi.set_block(IP, IBG, &(Mat3::skew(nav.p) * r).scale(-dt));
    phi
}

/// Ayrık süreç gürültüsü `Q_d = G·Q_c·Gᵀ·dt`.
///
/// Gyro gürültüsü `n_g` hata durumuna `(R̂, v̂^R̂, p̂^R̂)` ile, ivme gürültüsü
/// `n_a` hıza `R̂` ile girer; ikisi de izotropik olduğu için `R̂·σ²I·R̂ᵀ =
/// σ²I` sadeleşmesi kullanılır.
pub fn process_noise(nav: &Nav, q_gyro: f32, q_accel: f32, q_bg: f32, q_ba: f32, dt: f32) -> Cov {
    let r = nav.q.to_mat3();
    let mut g = Mat::<9, 3>::ZERO;
    g.set_block(IR, 0, &r);
    g.set_block(IV, 0, &(Mat3::skew(nav.v) * r));
    g.set_block(IP, 0, &(Mat3::skew(nav.p) * r));
    let qg = g.mul_transpose(&g).scale(q_gyro * dt);
    let mut q = Cov::ZERO;
    q.set_block(0, 0, &qg);
    for i in 0..3 {
        let _ = q.set(
            IV + i,
            IV + i,
            q.get(IV + i, IV + i).unwrap_or(0.0) + q_accel * dt,
        );
        let _ = q.set(IBG + i, IBG + i, q_bg * dt);
        let _ = q.set(IBA + i, IBA + i, q_ba * dt);
    }
    q
}

/// The non-identity 3x3 blocks of `Φ = I + A` as `(row block, column block,
/// block)`, the same entries as [`transition`].
///
/// The covariance prediction is the most expensive part of a control step
/// (measured on an STM32F405); Φ has only 7 non-zero 3x3 blocks besides the
/// identity, so [`propagate_cov`] multiplies those instead of two dense
/// 15x15 matrices.
#[must_use]
pub fn transition_blocks(nav: &Nav, g_ned: Vec3, dt: f32) -> [(usize, usize, Mat3); 7] {
    let r = nav.q.to_mat3();
    let gx = Mat3::skew(g_ned);
    [
        (IR, IBG, r.scale(-dt)),
        (IV, IR, gx.scale(dt)),
        (IV, IBG, (Mat3::skew(nav.v) * r).scale(-dt)),
        (IV, IBA, r.scale(-dt)),
        (IP, IR, gx.scale(0.5 * dt * dt)),
        (IP, IV, Mat3::IDENTITY.scale(dt)),
        (IP, IBG, (Mat3::skew(nav.p) * r).scale(-dt)),
    ]
}

/// `Φ·P·Φᵀ` for `Φ = I + A` with `A` given as 3x3 blocks:
/// `M = P + A·P`, then `M·Φᵀ = M + M·Aᵀ` (identical result, without the
/// multiplications by zero). Not symmetrised.
#[must_use]
pub fn propagate_cov(p: &Cov, blocks: &[(usize, usize, Mat3)]) -> Cov {
    let mut m = *p;
    for &(rb, cb, ref b) in blocks {
        for (i, brow) in b.m.iter().enumerate() {
            for (k, &a) in brow.iter().enumerate() {
                if a == 0.0 {
                    continue;
                }
                let src = p.m[cb + k];
                for (d, s) in m.m[rb + i].iter_mut().zip(src.iter()) {
                    *d += a * s;
                }
            }
        }
    }
    let mut out = m;
    for &(rb, cb, ref b) in blocks {
        for (i, brow) in b.m.iter().enumerate() {
            for (k, &a) in brow.iter().enumerate() {
                if a == 0.0 {
                    continue;
                }
                for (orow, mrow) in out.m.iter_mut().zip(m.m.iter()) {
                    orow[rb + i] += a * mrow[cb + k];
                }
            }
        }
    }
    out
}

/// Adds the discrete process noise of [`process_noise`] to `p` in place
/// (no 15x15 temporary, no full-matrix addition).
pub fn add_process_noise(
    p: &mut Cov,
    nav: &Nav,
    q_gyro: f32,
    q_accel: f32,
    q_bg: f32,
    q_ba: f32,
    dt: f32,
) {
    let r = nav.q.to_mat3();
    let blocks = [r, Mat3::skew(nav.v) * r, Mat3::skew(nav.p) * r];
    let s = q_gyro * dt;
    // (G·Gᵀ)_{ab} for the 9 rows of G = [R; v^R; p^R].
    for (bi, gi) in blocks.iter().enumerate() {
        for (bj, gj) in blocks.iter().enumerate() {
            let gg = gi.mul_transpose(gj);
            for i in 0..3 {
                for j in 0..3 {
                    p.m[3 * bi + i][3 * bj + j] += s * gg.m[i][j];
                }
            }
        }
    }
    for i in 0..3 {
        p.m[IV + i][IV + i] += q_accel * dt;
        p.m[IBG + i][IBG + i] += q_bg * dt;
        p.m[IBA + i][IBA + i] += q_ba * dt;
    }
}
