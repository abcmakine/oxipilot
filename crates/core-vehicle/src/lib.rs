// SPDX-License-Identifier: GPL-3.0-or-later
//! Araç eklentileri: araç tipine özgü bilginin yaşadığı **tek** yer (plan
//! §5.6).
//!
//! Kestirim ve kontrol araçtan habersizdir; araç tipini yalnızca bu crate
//! bilir: geometri, aktüatör etkinliği, motor eğrisi ve güvenli durum.
//! Dağıtım enum iledir (ADR-0007 ruhu): [`Vehicle`] derlemeye giren tüm araç
//! tiplerinin varyantıdır, vtable ve tahsis yoktur.
//!
//! # Çerçeve ve işaretler
//!
//! Gövde FRD (x ileri, y sağ, z aşağı). Pozitif roll sağ kanat aşağı, pozitif
//! pitch burun yukarı, pozitif yaw üstten bakınca saat yönü.
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_types::{ActuatorSet, DofSpec, Vec3};

/// X-quad motor yerleşimi: `(ileri, sağ)` işaretleri; kol uzunluğunun `1/√2`
/// katıyla ölçeklenir.
///
/// | İndeks | Konum | Dönüş (üstten) |
/// |---|---|---|
/// | 0 | ön sağ | saat yönü tersi (CCW) |
/// | 1 | arka sol | CCW |
/// | 2 | ön sol | saat yönü (CW) |
/// | 3 | arka sağ | CW |
///
/// Simülasyon (`sim-vehicles::QUAD_X_*`) bu tabloyla birebir aynı olmak
/// zorundadır; `sim-runner` içindeki tutarlılık testi bunu zorlar. Aksi hâlde
/// simülasyon "doğru" uçar ama gerçek araç ters tepki verir.
pub const QUAD_X_POSITION_SIGN: [(f32, f32); 4] =
    [(1.0, 1.0), (-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0)];

/// Motor başına yaw reaksiyon momentinin işareti: CCW pervane gövdeye CW
/// (pozitif) moment uygular.
pub const QUAD_X_YAW_SIGN: [f32; 4] = [1.0, 1.0, -1.0, -1.0];

/// X-quad fiziksel parametreleri.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct QuadXParams {
    /// Kütle, kg.
    pub mass_kg: f32,
    /// Asal atalet momentleri (köşegen), kg·m².
    pub inertia_kgm2: Vec3,
    /// Merkezden motora uzaklık, m.
    pub arm_m: f32,
    /// Tek motorun tam gazda itkisi, N. İtki komutun karesiyle orantılıdır.
    pub max_thrust_n: f32,
    /// Yaw momenti / itki oranı, m.
    pub yaw_moment_per_thrust_m: f32,
    /// Motor hızının birinci derece zaman sabiti, s.
    pub motor_tau_s: f32,
    /// Hava göreli hıza orantılı doğrusal sürükleme (gövde yatay
    /// eksenleri), N/(m/s). Kestirimci GNSS yokken bunu hız bilgisi olarak
    /// kullanır (sürükleme füzyonu).
    pub drag_ns_per_m: f32,
}

impl QuadXParams {
    /// 2 kg sınıfı X-quad (itki/ağırlık ≈ 2.4).
    #[must_use]
    pub const fn quad_x_2kg() -> Self {
        Self {
            mass_kg: 2.0,
            inertia_kgm2: Vec3::new(0.02, 0.02, 0.04),
            arm_m: 0.25,
            max_thrust_n: 12.0,
            yaw_moment_per_thrust_m: 0.016,
            motor_tau_s: 0.03,
            drag_ns_per_m: 0.1,
        }
    }

    /// A quad of the given mass, arm and motor thrust; everything else
    /// follows the reference vehicle ([`Self::quad_x_2kg`]): inertia scales
    /// with `mass * arm^2`, the yaw moment per thrust with the arm (propeller
    /// size follows the frame). Non-finite or non-positive inputs fall back
    /// to the reference value.
    #[must_use]
    pub fn scaled(mass_kg: f32, arm_m: f32, max_thrust_n: f32) -> Self {
        let r = Self::quad_x_2kg();
        let ok = |v: f32, d: f32| if v.is_finite() && v > 0.0 { v } else { d };
        let (m, a, t) = (
            ok(mass_kg, r.mass_kg),
            ok(arm_m, r.arm_m),
            ok(max_thrust_n, r.max_thrust_n),
        );
        let k = (m / r.mass_kg) * (a / r.arm_m) * (a / r.arm_m);
        Self {
            mass_kg: m,
            inertia_kgm2: r.inertia_kgm2 * k,
            arm_m: a,
            max_thrust_n: t,
            yaw_moment_per_thrust_m: r.yaw_moment_per_thrust_m * (a / r.arm_m),
            ..r
        }
    }

    /// Motorun eksenlere dik moment kolu, m (`arm / √2`).
    #[must_use]
    pub fn lever_m(&self) -> f32 {
        self.arm_m * core::f32::consts::FRAC_1_SQRT_2
    }

    /// Normalize komut (`[0, 1]`) → motor itkisi, N.
    #[must_use]
    pub fn cmd_to_thrust(&self, cmd: f32) -> f32 {
        let c = if cmd.is_nan() {
            0.0
        } else {
            cmd.clamp(0.0, 1.0)
        };
        self.max_thrust_n * c * c
    }

    /// Motor itkisi, N → normalize komut. Aralık dışı kırpılır.
    #[must_use]
    pub fn thrust_to_cmd(&self, thrust_n: f32) -> f32 {
        // NaN de "pozitif değil" sayılır.
        let positive = |v: f32| v.is_finite() && v > 0.0;
        if !positive(thrust_n) || !positive(self.max_thrust_n) {
            return 0.0;
        }
        libm::sqrtf((thrust_n / self.max_thrust_n).min(1.0))
    }

    /// Motor itkilerinin gövdeye uyguladığı moment, N·m.
    #[must_use]
    pub fn torque_from_thrusts(&self, t: &[f32; 4]) -> Vec3 {
        let r = self.lever_m();
        let k = self.yaw_moment_per_thrust_m;
        let mut m = Vec3::ZERO;
        for i in 0..4 {
            let (sx, sy) = QUAD_X_POSITION_SIGN[i];
            // pos × (0, 0, -T) = (-sy·r·T, sx·r·T, 0)
            m.x -= sy * r * t[i];
            m.y += sx * r * t[i];
            m.z += QUAD_X_YAW_SIGN[i] * k * t[i];
        }
        m
    }
}

/// Motorların fiilen ürettiği itkinin modeli.
///
/// INDI, momenti "şu an üretilen moment + artım" olarak hesaplar; ESC'den hız
/// geri bildirimi olmayan donanımda "şu an üretilen" kısım, komutların motor
/// gecikmesinden geçirilmesiyle tahmin edilir. Model, simülasyonun motor
/// modeliyle aynı biçimdedir (birinci derece hız, itki ∝ hız²).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct MotorModel {
    speed: [f32; 4],
}

impl MotorModel {
    /// Motorlar durmuş.
    #[must_use]
    pub const fn new() -> Self {
        Self { speed: [0.0; 4] }
    }

    /// Motor hızlarını sıfırlar (disarm).
    pub fn reset(&mut self) {
        self.speed = [0.0; 4];
    }

    /// `cmds` komutlarıyla `dt_s` ilerletir; tahmini itkileri (N) döner.
    pub fn update(&mut self, p: &QuadXParams, cmds: &[f32], dt_s: f32) -> [f32; 4] {
        let alpha = if p.motor_tau_s > 0.0 && dt_s > 0.0 {
            1.0 - libm::expf(-dt_s / p.motor_tau_s)
        } else {
            1.0
        };
        let mut t = [0.0; 4];
        for (i, (speed, thrust)) in self.speed.iter_mut().zip(&mut t).enumerate() {
            let c = cmds.get(i).copied().unwrap_or(0.0);
            let c = if c.is_nan() { 0.0 } else { c.clamp(0.0, 1.0) };
            *speed += (c - *speed) * alpha;
            *thrust = p.cmd_to_thrust(*speed);
        }
        t
    }
}

/// Derlemeye giren araç tipleri.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Vehicle {
    /// X yerleşimli quadrotor.
    QuadX(QuadXParams),
}

impl Vehicle {
    /// Serbestlik tanımı.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        match self {
            Self::QuadX(_) => DofSpec::multirotor(),
        }
    }

    /// Kütle, kg.
    #[must_use]
    pub const fn mass_kg(&self) -> f32 {
        match self {
            Self::QuadX(p) => p.mass_kg,
        }
    }

    /// Asal atalet momentleri, kg·m².
    #[must_use]
    pub const fn inertia_kgm2(&self) -> Vec3 {
        match self {
            Self::QuadX(p) => p.inertia_kgm2,
        }
    }

    /// Sürükleme katsayısı / kütle, 1/s: yatay özgül kuvvet
    /// `f_xy ≈ -k · v_hava,gövde,xy`.
    #[must_use]
    pub fn drag_coeff_per_s(&self) -> f32 {
        match self {
            Self::QuadX(p) if p.mass_kg > 0.0 => p.drag_ns_per_m / p.mass_kg,
            Self::QuadX(_) => 0.0,
        }
    }

    /// Motor sayısı.
    #[must_use]
    pub const fn motor_count(&self) -> usize {
        match self {
            Self::QuadX(_) => 4,
        }
    }

    /// Güvenli (disarm/failsafe) çıkış.
    ///
    /// [`ActuatorSet::disarmed`]'den farkı kanal sayısının **dolu** olmasıdır:
    /// "4 motor, hepsi durdurma değerinde". Kanal sayısı 0 olan bir çıktı,
    /// yalnızca etkin kanalları yazan bir platform katmanında hiçbir kanalın
    /// güncellenmemesine, yani motorun son değerinde kalmasına yol açabilirdi.
    #[must_use]
    pub fn safe_state(&self) -> ActuatorSet {
        let mut a = ActuatorSet::disarmed();
        for i in 0..self.motor_count() {
            a.set_motor(i, 0.0);
        }
        a
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> QuadXParams {
        QuadXParams::quad_x_2kg()
    }

    #[test]
    fn itki_egrisi_ters_cevrilebilir() {
        for c in [0.0, 0.1, 0.5, 0.639, 1.0] {
            assert!((p().thrust_to_cmd(p().cmd_to_thrust(c)) - c).abs() < 1e-5);
        }
        assert_eq!(p().thrust_to_cmd(-3.0), 0.0);
        assert_eq!(p().thrust_to_cmd(f32::NAN), 0.0);
        assert_eq!(p().thrust_to_cmd(1e6), 1.0);
        assert_eq!(p().cmd_to_thrust(f32::NAN), 0.0);
    }

    #[test]
    fn sol_motorlar_saga_yatirir_on_motorlar_burnu_kaldirir() {
        let m = p().torque_from_thrusts(&[0.0, 1.0, 1.0, 0.0]);
        assert!(m.x > 0.0 && m.y.abs() < 1e-6, "{m:?}");
        let m = p().torque_from_thrusts(&[1.0, 0.0, 1.0, 0.0]);
        assert!(m.y > 0.0 && m.x.abs() < 1e-6, "{m:?}");
        let m = p().torque_from_thrusts(&[1.0, 1.0, 0.0, 0.0]);
        assert!(m.z > 0.0 && m.x.abs() < 1e-6 && m.y.abs() < 1e-6, "{m:?}");
    }

    #[test]
    fn esit_itki_moment_uretmez() {
        let m = p().torque_from_thrusts(&[3.0; 4]);
        assert!(m.x.abs() < 1e-6 && m.y.abs() < 1e-6 && m.z.abs() < 1e-6);
    }

    #[test]
    fn guvenli_durum_kanallari_doldurur() {
        let a = Vehicle::QuadX(p()).safe_state();
        assert_eq!(a.motor_count, 4);
        assert!(a.active_motors().iter().all(|m| *m == 0.0));
    }
}
