// SPDX-License-Identifier: GPL-3.0-or-later
//! Ayrık zamanlı filtreler.
//!
//! INDI kontrolcüsü açısal ivmeyi filtrelenmiş jiroskopun türevinden ve
//! üretilen momenti filtrelenmiş aktüatör tahmininden alır. İki sinyal **aynı**
//! filtreden geçmelidir; aksi hâlde aralarındaki faz farkı artımlı kontrol
//! yasasında kalıcı bir hataya dönüşür. Bu yüzden filtre tek bir tipte ve
//! tamamen yapılandırmasıyla belirlenir.

use core_types::Vec3;

/// İkinci derece Butterworth alçak geçiren filtre (bilineer dönüşüm,
/// ön-bükmeli), Direct Form II transpoze.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LowPass2 {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl LowPass2 {
    /// `cutoff_hz` kesim frekanslı, `sample_hz` örnekleme frekanslı filtre.
    ///
    /// Geçersiz yapılandırma (sıfır/negatif/`NaN` frekans veya Nyquist'e
    /// eşit/üstü kesim) panik etmez: filtre geçirgen olur (çıktı = girdi).
    #[must_use]
    pub fn new(cutoff_hz: f32, sample_hz: f32) -> Self {
        let valid = cutoff_hz > 0.0 && sample_hz > 0.0 && cutoff_hz < 0.5 * sample_hz;
        if !valid {
            return Self::passthrough();
        }
        let k = libm::tanf(core::f32::consts::PI * cutoff_hz / sample_hz);
        let q = core::f32::consts::FRAC_1_SQRT_2;
        let norm = 1.0 / (1.0 + k / q + k * k);
        let b0 = k * k * norm;
        Self {
            b0,
            b1: 2.0 * b0,
            b2: b0,
            a1: 2.0 * (k * k - 1.0) * norm,
            a2: (1.0 - k / q + k * k) * norm,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// Girdiyi değiştirmeden geçiren filtre.
    #[must_use]
    pub const fn passthrough() -> Self {
        Self {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }

    /// Filtreyi `x` değerinde durağan duruma getirir (adım geçişi olmadan
    /// başlamak için).
    pub fn reset(&mut self, x: f32) {
        // Durağan durumda y = x; DF2T durumları buna göre çözülür.
        self.z1 = x - self.b0 * x;
        self.z2 = self.b2 * x - self.a2 * x;
    }

    /// Bir örnek uygular. `NaN` girdi filtre durumunu bozmaz: son çıktıyı
    /// korumak yerine filtre sıfırlanır ve `0.0` döner (güvenli taraf).
    pub fn apply(&mut self, x: f32) -> f32 {
        if !x.is_finite() {
            self.reset(0.0);
            return 0.0;
        }
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
}

/// Üç eksenli [`LowPass2`].
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LowPass2V3 {
    f: [LowPass2; 3],
}

impl LowPass2V3 {
    /// Üç eksende aynı filtre.
    #[must_use]
    pub fn new(cutoff_hz: f32, sample_hz: f32) -> Self {
        Self {
            f: [LowPass2::new(cutoff_hz, sample_hz); 3],
        }
    }

    /// `v` değerinde durağan duruma getirir.
    pub fn reset(&mut self, v: Vec3) {
        self.f[0].reset(v.x);
        self.f[1].reset(v.y);
        self.f[2].reset(v.z);
    }

    /// Bir örnek uygular.
    pub fn apply(&mut self, v: Vec3) -> Vec3 {
        Vec3::new(
            self.f[0].apply(v.x),
            self.f[1].apply(v.y),
            self.f[2].apply(v.z),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dc_kazanci_birdir_ve_reset_gecis_uretmez() {
        let mut f = LowPass2::new(30.0, 1000.0);
        f.reset(2.5);
        for _ in 0..10 {
            // f32 katsayılarıyla DC kazancı 1'den ~1e-5 sapar.
            assert!((f.apply(2.5) - 2.5).abs() < 2e-4);
        }
        let mut g = LowPass2::new(30.0, 1000.0);
        let mut y = 0.0;
        for _ in 0..2000 {
            y = g.apply(1.0);
        }
        assert!((y - 1.0).abs() < 1e-4, "{y}");
    }

    #[test]
    fn kesim_frekansinda_yaklasik_3db() {
        let (fc, fs) = (30.0, 1000.0);
        let mut f = LowPass2::new(fc, fs);
        let mut tepe: f32 = 0.0;
        for k in 0..4000 {
            let t = k as f32 / fs;
            let y = f.apply(libm::sinf(2.0 * core::f32::consts::PI * fc * t));
            if k > 2000 {
                tepe = tepe.max(y.abs());
            }
        }
        assert!(
            (tepe - core::f32::consts::FRAC_1_SQRT_2).abs() < 0.02,
            "{tepe}"
        );
    }

    #[test]
    fn gecersiz_yapilandirma_gecirgendir() {
        for (fc, fs) in [
            (0.0, 1000.0),
            (600.0, 1000.0),
            (f32::NAN, 1000.0),
            (30.0, 0.0),
        ] {
            let mut f = LowPass2::new(fc, fs);
            assert_eq!(f.apply(3.0), 3.0);
        }
    }

    #[test]
    fn nan_filtreyi_bozmaz() {
        let mut f = LowPass2::new(30.0, 1000.0);
        f.reset(1.0);
        assert_eq!(f.apply(f32::NAN), 0.0);
        assert!(f.apply(1.0).is_finite());
    }
}
