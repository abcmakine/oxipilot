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

/// Motors a frame can have.
pub const MAX_FRAME_MOTORS: usize = 8;

/// Multirotor frame geometry (ADR-0016). One firmware flies every frame;
/// `FRAME_TYPE` picks it at boot. The numbers are stable (parameter values,
/// log wire).
///
/// Positions are unit vectors in the body frame, `(forward, right)`, scaled
/// by the arm length; the yaw sign is the reaction torque of the motor's
/// spin (+1: the propeller turns counter-clockwise seen from above and
/// pushes the body clockwise). Quad X keeps the core's original order;
/// every other frame lists its motors in Betaflight's order, so a board
/// wired for Betaflight works with the default output assignment.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Frame {
    /// Quad X: front right, rear left, front left, rear right.
    QuadX = 0,
    /// Quad +: rear, right, left, front.
    QuadPlus = 1,
    /// Hexa X: rear right, front right, rear left, front left, right, left.
    HexX = 2,
    /// Hexa +: rear right, front right, rear left, front left, front, rear.
    HexPlus = 3,
    /// Octo X (flat): mid-front left, front right, mid-rear right, rear left,
    /// front left, mid-front right, rear right, mid-rear left.
    OctoX = 4,
    /// Octo + (flat): front left, front right, rear right, rear left, front,
    /// right, rear, left.
    OctoPlus = 5,
}

const H: f32 = core::f32::consts::FRAC_1_SQRT_2;
const C30: f32 = 0.866_025_4;
const C22: f32 = 0.923_879_5;
const S22: f32 = 0.382_683_43;

const QUAD_X: [(f32, f32, f32); 4] = [(H, H, 1.0), (-H, -H, 1.0), (H, -H, -1.0), (-H, H, -1.0)];
const QUAD_PLUS: [(f32, f32, f32); 4] = [
    (-1.0, 0.0, -1.0),
    (0.0, 1.0, 1.0),
    (0.0, -1.0, 1.0),
    (1.0, 0.0, -1.0),
];
const HEX_X: [(f32, f32, f32); 6] = [
    (-C30, 0.5, 1.0),
    (C30, 0.5, 1.0),
    (-C30, -0.5, -1.0),
    (C30, -0.5, -1.0),
    (0.0, 1.0, -1.0),
    (0.0, -1.0, 1.0),
];
const HEX_PLUS: [(f32, f32, f32); 6] = [
    (-0.5, C30, 1.0),
    (0.5, C30, -1.0),
    (-0.5, -C30, 1.0),
    (0.5, -C30, -1.0),
    (1.0, 0.0, 1.0),
    (-1.0, 0.0, -1.0),
];
const OCTO_X: [(f32, f32, f32); 8] = [
    (S22, -C22, 1.0),
    (C22, S22, 1.0),
    (-S22, C22, 1.0),
    (-C22, -S22, 1.0),
    (C22, -S22, -1.0),
    (S22, C22, -1.0),
    (-C22, S22, -1.0),
    (-S22, -C22, -1.0),
];
const OCTO_PLUS: [(f32, f32, f32); 8] = [
    (H, -H, 1.0),
    (H, H, 1.0),
    (-H, H, 1.0),
    (-H, -H, 1.0),
    (1.0, 0.0, -1.0),
    (0.0, 1.0, -1.0),
    (-1.0, 0.0, -1.0),
    (0.0, -1.0, -1.0),
];

impl Frame {
    /// Every frame, in code order.
    pub const ALL: [Self; 6] = [
        Self::QuadX,
        Self::QuadPlus,
        Self::HexX,
        Self::HexPlus,
        Self::OctoX,
        Self::OctoPlus,
    ];

    /// From a `FRAME_TYPE` value.
    #[must_use]
    pub fn from_code(c: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|f| *f as i32 == c)
    }

    /// `(forward, right, yaw sign)` of each motor, unit arm.
    #[must_use]
    pub const fn geometry(self) -> &'static [(f32, f32, f32)] {
        match self {
            Self::QuadX => &QUAD_X,
            Self::QuadPlus => &QUAD_PLUS,
            Self::HexX => &HEX_X,
            Self::HexPlus => &HEX_PLUS,
            Self::OctoX => &OCTO_X,
            Self::OctoPlus => &OCTO_PLUS,
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motors(self) -> usize {
        self.geometry().len()
    }
}

/// Multirotor physical parameters (the reference is a 2 kg quad X).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MultirotorParams {
    /// Frame geometry.
    pub frame: Frame,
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

impl MultirotorParams {
    /// 2 kg sınıfı X-quad (itki/ağırlık ≈ 2.4).
    #[must_use]
    pub const fn quad_x_2kg() -> Self {
        Self {
            frame: Frame::QuadX,
            mass_kg: 2.0,
            inertia_kgm2: Vec3::new(0.02, 0.02, 0.04),
            arm_m: 0.25,
            max_thrust_n: 12.0,
            yaw_moment_per_thrust_m: 0.016,
            motor_tau_s: 0.03,
            drag_ns_per_m: 0.1,
        }
    }

    /// The reference vehicle on another frame (same motors, mass and arm;
    /// the core learns the real thrust in flight).
    #[must_use]
    pub const fn reference_on(frame: Frame) -> Self {
        let mut p = Self::quad_x_2kg();
        p.frame = frame;
        p
    }

    /// Number of motors.
    #[must_use]
    pub const fn motors(&self) -> usize {
        self.frame.motors()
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
    pub fn torque_from_thrusts(&self, t: &[f32]) -> Vec3 {
        let a = self.arm_m;
        let k = self.yaw_moment_per_thrust_m;
        let mut m = Vec3::ZERO;
        for (&(fx, fy, s), &ti) in self.frame.geometry().iter().zip(t) {
            // pos × (0, 0, -T) = (-y·T, x·T, 0)
            m.x -= fy * a * ti;
            m.y += fx * a * ti;
            m.z += s * k * ti;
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
    speed: [f32; MAX_FRAME_MOTORS],
}

impl MotorModel {
    /// Motorlar durmuş.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            speed: [0.0; MAX_FRAME_MOTORS],
        }
    }

    /// Motor hızlarını sıfırlar (disarm).
    pub fn reset(&mut self) {
        self.speed = [0.0; MAX_FRAME_MOTORS];
    }

    /// `cmds` komutlarıyla `dt_s` ilerletir; tahmini itkileri (N) döner.
    pub fn update(
        &mut self,
        p: &MultirotorParams,
        cmds: &[f32],
        dt_s: f32,
    ) -> [f32; MAX_FRAME_MOTORS] {
        let alpha = if p.motor_tau_s > 0.0 && dt_s > 0.0 {
            1.0 - libm::expf(-dt_s / p.motor_tau_s)
        } else {
            1.0
        };
        let mut t = [0.0; MAX_FRAME_MOTORS];
        let n = p.motors();
        for (i, (speed, thrust)) in self.speed.iter_mut().zip(&mut t).enumerate().take(n) {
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
    /// Multirotor of any [`Frame`].
    Multirotor(MultirotorParams),
}

impl Vehicle {
    /// Serbestlik tanımı.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        match self {
            Self::Multirotor(_) => DofSpec::multirotor(),
        }
    }

    /// Kütle, kg.
    #[must_use]
    pub const fn mass_kg(&self) -> f32 {
        match self {
            Self::Multirotor(p) => p.mass_kg,
        }
    }

    /// Asal atalet momentleri, kg·m².
    #[must_use]
    pub const fn inertia_kgm2(&self) -> Vec3 {
        match self {
            Self::Multirotor(p) => p.inertia_kgm2,
        }
    }

    /// Sürükleme katsayısı / kütle, 1/s: yatay özgül kuvvet
    /// `f_xy ≈ -k · v_hava,gövde,xy`.
    #[must_use]
    pub fn drag_coeff_per_s(&self) -> f32 {
        match self {
            Self::Multirotor(p) if p.mass_kg > 0.0 => p.drag_ns_per_m / p.mass_kg,
            Self::Multirotor(_) => 0.0,
        }
    }

    /// The multirotor frame.
    #[must_use]
    pub const fn frame(&self) -> Frame {
        match self {
            Self::Multirotor(p) => p.frame,
        }
    }

    /// Motor sayısı.
    #[must_use]
    pub const fn motor_count(&self) -> usize {
        match self {
            Self::Multirotor(p) => p.motors(),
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

    fn p() -> MultirotorParams {
        MultirotorParams::quad_x_2kg()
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
    fn every_frame_is_balanced_so_equal_thrust_makes_no_torque() {
        for f in Frame::ALL {
            let p = MultirotorParams::reference_on(f);
            let m = p.torque_from_thrusts(&[3.0; MAX_FRAME_MOTORS][..f.motors()]);
            assert!(m.max_abs() < 1e-5, "{f:?}: {m:?}");
            assert_eq!(Frame::from_code(f as i32), Some(f));
            // Unit arms.
            for &(x, y, _) in f.geometry() {
                assert!(((x * x + y * y) - 1.0).abs() < 1e-5, "{f:?}");
            }
        }
    }

    #[test]
    fn guvenli_durum_kanallari_doldurur() {
        let a = Vehicle::Multirotor(p()).safe_state();
        assert_eq!(a.motor_count, 4);
        assert!(a.active_motors().iter().all(|m| *m == 0.0));
    }
}
