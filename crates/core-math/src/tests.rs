// SPDX-License-Identifier: GPL-3.0-or-later
//! `core-math` birim testleri.

use crate::ext::wrap_pi;
use crate::se23::{self, Se23, Tangent};
use crate::{Mat, Mat3, QuatExt, Vec3Ext, so3};
use core::f32::consts::PI;
use core_types::{Quat, Vec3};

fn yakin(a: f32, b: f32, tol: f32) -> bool {
    (a - b).abs() <= tol
}

fn v_yakin(a: Vec3, b: Vec3, tol: f32) -> bool {
    (a - b).max_abs() <= tol
}

fn m_yakin<const R: usize, const C: usize>(a: &Mat<R, C>, b: &Mat<R, C>, tol: f32) -> bool {
    (*a - *b).max_abs() <= tol
}

/// Deterministik sözde rastgele test vektörleri (dış bağımlılık yok).
struct Lcg(u32);
impl Lcg {
    fn f(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        #[allow(clippy::cast_precision_loss, reason = "test üreteci")]
        let u = (self.0 >> 8) as f32 / (1u32 << 24) as f32;
        2.0 * u - 1.0
    }
    fn v(&mut self, s: f32) -> Vec3 {
        Vec3::new(self.f() * s, self.f() * s, self.f() * s)
    }
    fn xi(&mut self, s: f32) -> Tangent {
        let mut x = [0.0; 9];
        for e in &mut x {
            *e = self.f() * s;
        }
        x
    }
}

// ------------------------------------------------------------------ Vec3/Quat

#[test]
fn sifir_vektor_normalizasyonu_nan_uretmez() {
    assert_eq!(Vec3::ZERO.try_normalize(), None);
    assert_eq!(Vec3::ZERO.normalize_or_zero(), Vec3::ZERO);
    assert_eq!(Vec3::new(f32::NAN, 0.0, 0.0).try_normalize(), None);
    let n = Vec3::new(3.0, 0.0, 4.0).normalize_or_zero();
    assert!(yakin(n.norm(), 1.0, 1e-6));
}

#[test]
fn bozuk_kuaterniyon_normalizasyonu_birime_doner() {
    assert_eq!(Quat::new(0.0, 0.0, 0.0, 0.0).normalize(), Quat::IDENTITY);
    assert_eq!(
        Quat::new(f32::NAN, 1.0, 0.0, 0.0).normalize(),
        Quat::IDENTITY
    );
}

#[test]
fn kuaterniyon_dondurme_matrisle_tutarli() {
    let mut g = Lcg(7);
    for _ in 0..50 {
        let q = Quat::from_rotvec(g.v(3.0));
        let v = g.v(10.0);
        assert!(v_yakin(q.rotate(v), q.to_mat3().mul_v3(v), 1e-4));
        assert!(v_yakin(q.rotate_inv(q.rotate(v)), v, 1e-4));
        // Bileşke dönme: (q1⊗q2) v = q1 (q2 v).
        let q2 = Quat::from_rotvec(g.v(3.0));
        assert!(v_yakin(
            q.compose(q2).rotate(v),
            q.rotate(q2.rotate(v)),
            1e-4
        ));
    }
}

#[test]
fn yaw_ned_isaret_kurali() {
    // Pozitif yaw burnu kuzeyden doğuya çevirir (z aşağı, sağ el).
    let q = Quat::from_euler(0.0, 0.0, PI / 2.0);
    assert!(v_yakin(
        q.rotate(Vec3::new(1.0, 0.0, 0.0)),
        Vec3::new(0.0, 1.0, 0.0),
        1e-6
    ));
}

#[test]
fn euler_gidis_donus() {
    let mut g = Lcg(11);
    for _ in 0..50 {
        let e = Vec3::new(g.f() * 3.0, g.f() * 1.4, g.f() * 3.0);
        let back = Quat::from_euler(e.x, e.y, e.z).to_euler();
        assert!(v_yakin(back, e, 1e-4), "{e:?} -> {back:?}");
    }
}

#[test]
fn matristen_kuaterniyon_her_dalda_dogru() {
    // Shepperd'in dört dalı: iz baskın, x, y, z baskın (≈π dönmeler).
    for phi in [
        Vec3::new(0.1, -0.2, 0.3),
        Vec3::new(3.1, 0.05, 0.0),
        Vec3::new(0.0, 3.1, 0.05),
        Vec3::new(0.05, 0.0, 3.1),
    ] {
        let q = Quat::from_rotvec(phi);
        let back = Quat::from_mat3(&q.to_mat3());
        assert!(q.angle_to(back) < 1e-3, "{phi:?}");
    }
}

#[test]
fn aci_sarma() {
    assert!(yakin(wrap_pi(3.0 * PI / 2.0), -PI / 2.0, 1e-5));
    assert!(yakin(wrap_pi(-3.0 * PI / 2.0), PI / 2.0, 1e-5));
    assert!(yakin(wrap_pi(0.3), 0.3, 1e-7));
    assert_eq!(wrap_pi(f32::NAN), 0.0);
}

// --------------------------------------------------------------------- Mat

#[test]
fn sinir_disi_indeks_none_doner() {
    let mut m = Mat::<2, 3>::ZERO;
    assert_eq!(m.get(2, 0), None);
    assert_eq!(m.get(0, 3), None);
    assert!(!m.set(5, 5, 1.0));
    assert!(m.set(1, 2, 4.0));
    assert_eq!(m.get(1, 2), Some(4.0));
    assert!(m.block::<2, 2>(0, 2).is_none());
    assert!(m.block::<1, 1>(usize::MAX, 0).is_none());
    assert!(!m.set_block(1, 1, &Mat::<2, 2>::IDENTITY));
    assert_eq!(m, Mat::from_rows([[0.0, 0.0, 0.0], [0.0, 0.0, 4.0]]));
}

#[test]
fn carpim_devrik_ve_blok() {
    let a = Mat::from_rows([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
    let b = Mat::from_rows([[1.0, 0.0], [0.0, 1.0], [1.0, 1.0]]);
    assert_eq!(a * b, Mat::from_rows([[4.0, 5.0], [10.0, 11.0]]));
    assert_eq!(a.mul_transpose(&b.transpose()), a * b);
    assert_eq!((a * b).transpose(), b.transpose() * a.transpose());
    let mut c = Mat::<4, 4>::ZERO;
    assert!(c.set_block(1, 2, &Mat::<2, 2>::IDENTITY));
    assert_eq!(c.block::<2, 2>(1, 2), Some(Mat::<2, 2>::IDENTITY));
    assert_eq!(c.trace(), 0.0);
    assert_eq!(c.get(2, 3), Some(1.0));
}

#[test]
fn cholesky_pozitif_tanimliligi_ayirt_eder() {
    let a = Mat::from_rows([[4.0, 2.0, 0.6], [2.0, 5.0, 1.0], [0.6, 1.0, 3.0]]);
    let l = a.cholesky().expect("pozitif tanımlı");
    assert!(m_yakin(&l.mul_transpose(&l), &a, 1e-5));
    let tekil = Mat::from_rows([[1.0, 1.0], [1.0, 1.0]]);
    assert!(tekil.cholesky().is_none());
    let negatif = Mat::<2, 2>::from_diagonal(&[1.0, -1e-6]);
    assert!(negatif.cholesky().is_none());
    assert!(
        Mat::<2, 2>::from_diagonal(&[1.0, f32::NAN])
            .cholesky()
            .is_none()
    );
}

#[test]
fn simetriklestirme() {
    let mut a = Mat::from_rows([[1.0, 2.0], [2.5, 1.0]]);
    assert!(yakin(a.asymmetry(), 0.5, 1e-7));
    a.symmetrize();
    assert_eq!(a.asymmetry(), 0.0);
    assert_eq!(a.get(0, 1), Some(2.25));
}

#[test]
fn skew_dis_carpimdir() {
    let mut g = Lcg(3);
    for _ in 0..20 {
        let (a, b) = (g.v(5.0), g.v(5.0));
        assert!(v_yakin(Mat3::skew(a).mul_v3(b), a.cross(b), 1e-5));
    }
}

// --------------------------------------------------------------------- SO(3)

#[test]
fn so3_exp_kuaterniyonla_ayni() {
    let mut g = Lcg(5);
    for _ in 0..50 {
        let phi = g.v(3.0);
        assert!(m_yakin(
            &so3::exp(phi),
            &Quat::from_rotvec(phi).to_mat3(),
            2e-6 * 10.0
        ));
    }
}

#[test]
fn so3_exp_log_kimlik() {
    let mut g = Lcg(13);
    // Küçük, orta ve π'ye yakın açılar.
    for s in [1e-6, 1e-3, 0.1, 1.0, 1.8] {
        for _ in 0..30 {
            let phi = g.v(s);
            let back = so3::log(&so3::exp(phi));
            assert!(
                v_yakin(back, phi, 1e-5 + 1e-5 * phi.norm()),
                "{phi:?} -> {back:?}"
            );
        }
    }
    // π civarı: işaret belirsiz, ama dönme aynı olmalı.
    let phi = Vec3::new(0.0, 0.0, PI - 1e-4);
    let r = so3::exp(phi);
    assert!(m_yakin(&so3::exp(so3::log(&r)), &r, 1e-4));
}

#[test]
fn so3_exp_ortogonal_ve_determinant_bir() {
    let mut g = Lcg(17);
    for _ in 0..30 {
        let r = so3::exp(g.v(3.0));
        assert!(m_yakin(&(r.transpose() * r), &Mat3::IDENTITY, 1e-5));
        assert!(yakin(r.det(), 1.0, 1e-5));
    }
}

/// `Exp(φ + δ) ≈ Exp(J_l(φ)δ)·Exp(φ)`: sol Jacobian'ı sayısal türevle
/// karşılaştırır. Her sütun ayrı bir δ yönüdür.
#[test]
fn sol_jacobian_sayisal_turevle_ayni() {
    let mut g = Lcg(19);
    let h = 1e-3;
    for s in [0.01, 0.5, 2.0] {
        let phi = g.v(s);
        let r0 = so3::exp(phi);
        let jl = so3::left_jacobian(phi);
        for k in 0..3 {
            let mut d = [0.0; 3];
            d[k] = h;
            let r1 = so3::exp(phi + Vec3::from_array(d));
            // Sol artım: Log(R1·R0ᵀ)/h, J_l'nin k. sütunu.
            let col = so3::log(&(r1 * r0.transpose())) * (1.0 / h);
            let beklenen = Vec3::new(jl.m[0][k], jl.m[1][k], jl.m[2][k]);
            assert!(
                v_yakin(col, beklenen, 2e-3),
                "s={s} k={k}: {col:?} vs {beklenen:?}"
            );
        }
    }
}

#[test]
fn sol_jacobian_tersi_gercekten_ters() {
    let mut g = Lcg(23);
    for s in [1e-5, 0.05, 0.19, 0.21, 1.0, 2.5] {
        let phi = g.v(s);
        let p = so3::left_jacobian(phi) * so3::left_jacobian_inv(phi);
        assert!(m_yakin(&p, &Mat3::IDENTITY, 1e-4), "s={s}");
    }
}

#[test]
fn kucuk_aci_katsayilari_seri_esiginde_surekli() {
    // Seri/kapalı form geçişinde sıçrama olmamalı.
    let a = so3::left_jacobian(Vec3::new(0.0, 0.0, 0.199_99));
    let b = so3::left_jacobian(Vec3::new(0.0, 0.0, 0.200_01));
    assert!(m_yakin(&a, &b, 1e-4));
    let a = so3::left_jacobian_inv(Vec3::new(0.0, 0.199_99, 0.0));
    let b = so3::left_jacobian_inv(Vec3::new(0.0, 0.200_01, 0.0));
    assert!(m_yakin(&a, &b, 1e-4));
}

// -------------------------------------------------------------------- SE₂(3)

fn se_yakin(a: &Se23, b: &Se23, tol: f32) -> bool {
    m_yakin(&a.rot, &b.rot, tol) && v_yakin(a.vel, b.vel, tol) && v_yakin(a.pos, b.pos, tol)
}

#[test]
fn se23_exp_log_kimlik() {
    let mut g = Lcg(29);
    for s in [1e-4, 0.1, 1.0, 1.7] {
        for _ in 0..20 {
            let xi = g.xi(s);
            let back = Se23::exp(&xi).log();
            for (a, b) in back.iter().zip(xi.iter()) {
                assert!(yakin(*a, *b, 2e-5 + 2e-5 * s), "{xi:?} -> {back:?}");
            }
        }
    }
}

#[test]
fn se23_ters_ve_birlesme() {
    let mut g = Lcg(31);
    for _ in 0..20 {
        let x = Se23::exp(&g.xi(2.0));
        let y = Se23::exp(&g.xi(2.0));
        let z = Se23::exp(&g.xi(2.0));
        assert!(se_yakin(&x.compose(&x.inverse()), &Se23::IDENTITY, 1e-5));
        assert!(se_yakin(&x.inverse().compose(&x), &Se23::IDENTITY, 1e-5));
        // Birleşme özelliği.
        let a = x.compose(&y).compose(&z);
        let b = x.compose(&y.compose(&z));
        assert!(se_yakin(&a, &b, 1e-4));
    }
}

#[test]
fn se23_adjoint_tanimi() {
    // X·Exp(ξ)·X⁻¹ = Exp(Ad_X·ξ).
    let mut g = Lcg(37);
    for _ in 0..20 {
        let x = Se23::exp(&g.xi(1.5));
        let xi = g.xi(0.5);
        let sol = x.compose(&Se23::exp(&xi)).compose(&x.inverse());
        let sag = Se23::exp(&x.adjoint().mul_vec(&xi));
        assert!(se_yakin(&sol, &sag, 1e-4));
    }
}

#[test]
fn se23_exp_kucuk_aci_ilk_mertebe() {
    // Küçük ξ için Exp(ξ) ≈ I + ξ^: hız ve konum blokları doğrudan ν, ρ.
    let xi = se23::join(
        Vec3::new(1e-5, -2e-5, 3e-5),
        Vec3::new(0.1, 0.2, 0.3),
        Vec3::new(-1.0, 2.0, -3.0),
    );
    let x = Se23::exp(&xi);
    assert!(v_yakin(x.vel, Vec3::new(0.1, 0.2, 0.3), 1e-5));
    assert!(v_yakin(x.pos, Vec3::new(-1.0, 2.0, -3.0), 1e-4));
    assert!(x.is_finite());
}
