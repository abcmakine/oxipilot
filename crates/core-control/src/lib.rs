// SPDX-License-Identifier: GPL-3.0-or-later
//! Kontrol: yönelim (P) → açısal hız (INDI) ve dikey hız (PI).
//!
//! # INDI
//!
//! Artımlı doğrusal olmayan dinamik ters çevirme, aracın detaylı modeli
//! yerine yalnızca atalet ve **ölçülen** açısal ivmeyi kullanır:
//!
//! ```text
//! τ_cmd = τ_f + I · (α_des − α_f)
//! α_des = K_rate ⊙ (ω_sp − ω_f)
//! ```
//!
//! `α_f` filtrelenmiş jiroskopun türevi, `τ_f` aynı filtreden geçirilmiş
//! "fiilen üretilen moment" tahminidir (araç eklentisinin motor modeli).
//! Model hatası, rüzgâr ve ağırlık merkezi kayması `α_f`'ye zaten yansıdığı
//! için kontrol yasası bunları ayrıca modellemeden reddeder. Tahsis doyunca
//! `τ_f` fiilen üretileni izlediğinden integratör windup'ı yoktur.
//!
//! İki filtrenin **aynı** olması şarttır: aralarındaki faz farkı artımlı
//! yasada kalıcı hataya dönüşür.
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_math::QuatExt;
use core_math::filter::LowPass2V3;
use core_types::{Quat, SaturationFlags, Vec3};

/// Yönelim ve açısal hız kontrolcüsü kazançları.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeGains {
    /// Yönelim hatası → açısal hız hedefi, 1/s.
    pub att_p: Vec3,
    /// Açısal hız hatası → istenen açısal ivme, 1/s.
    pub rate_k: Vec3,
    /// Açısal hız hedefi sınırı, rad/s.
    pub rate_max_rps: Vec3,
    /// Jiroskop ve moment tahmini filtresinin kesim frekansı, Hz.
    pub filter_hz: f32,
}

impl AttitudeGains {
    /// 2 kg sınıfı multikopter için başlangıç kazançları.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            att_p: Vec3::new(7.0, 7.0, 3.0),
            rate_k: Vec3::new(25.0, 25.0, 12.0),
            rate_max_rps: Vec3::new(4.0, 4.0, 2.0),
            filter_hz: 30.0,
        }
    }
}

/// Yönelim hedefi.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeSetpoint {
    /// İstenen yönelim (gövdeden NED'e).
    pub att: Quat,
    /// Yaw hızı ileri beslemesi, rad/s (gövde z).
    pub yaw_rate_ff_rps: f32,
}

/// Yönelim + INDI açısal hız kontrolcüsü.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeController {
    gains: AttitudeGains,
    dt_s: f32,
    gyro_f: LowPass2V3,
    torque_f: LowPass2V3,
    prev_gyro_f: Vec3,
}

impl AttitudeController {
    /// `loop_rate_hz` frekansında koşacak kontrolcü.
    #[must_use]
    pub fn new(gains: AttitudeGains, loop_rate_hz: f32) -> Self {
        let dt_s = if loop_rate_hz > 0.0 {
            1.0 / loop_rate_hz
        } else {
            0.0
        };
        Self {
            gains,
            dt_s,
            gyro_f: LowPass2V3::new(gains.filter_hz, loop_rate_hz),
            torque_f: LowPass2V3::new(gains.filter_hz, loop_rate_hz),
            prev_gyro_f: Vec3::ZERO,
        }
    }

    /// Filtreleri verilen anlık değerlere oturtur (arm anında ve kontrol
    /// devre dışıyken her adımda: devreye girişte sıçrama olmasın).
    pub fn reset(&mut self, gyro_rps: Vec3, torque_est_nm: Vec3) {
        self.gyro_f.reset(gyro_rps);
        self.torque_f.reset(torque_est_nm);
        self.prev_gyro_f = gyro_rps;
    }

    /// Yönelim hatasından açısal hız hedefi (gövde çerçevesi).
    #[must_use]
    pub fn rate_setpoint(&self, att: Quat, sp: &AttitudeSetpoint) -> Vec3 {
        // Gövde çerçevesinde hata: q_err = q⁻¹ ⊗ q_sp. Kısa yol: w < 0 ise
        // eşdeğer kuaterniyon (-q) kullanılır, 360°'lik dönüş seçilmez.
        let mut q_err = att.conjugate().compose(sp.att);
        if q_err.w < 0.0 {
            q_err = Quat::new(-q_err.w, -q_err.x, -q_err.y, -q_err.z);
        }
        let e = q_err.to_rotvec();
        let g = &self.gains;
        let w = Vec3::new(
            g.att_p.x * e.x,
            g.att_p.y * e.y,
            g.att_p.z * e.z + sp.yaw_rate_ff_rps,
        );
        Vec3::new(
            clamp_sym(w.x, g.rate_max_rps.x),
            clamp_sym(w.y, g.rate_max_rps.y),
            clamp_sym(w.z, g.rate_max_rps.z),
        )
    }

    /// Bir adım: moment komutu (gövde, N·m).
    ///
    /// `gyro_rps` bias düzeltilmiş açısal hız, `torque_est_nm` motorların bir
    /// önceki komutla fiilen ürettiği moment tahmini, `inertia_kgm2` köşegen
    /// atalet.
    pub fn update(
        &mut self,
        att: Quat,
        gyro_rps: Vec3,
        sp: &AttitudeSetpoint,
        torque_est_nm: Vec3,
        inertia_kgm2: Vec3,
    ) -> Vec3 {
        let w_sp = self.rate_setpoint(att, sp);
        self.update_rate(gyro_rps, w_sp, torque_est_nm, inertia_kgm2)
    }

    /// Yalnızca açısal hız döngüsü (INDI): `w_sp` gövde açısal hız hedefi.
    ///
    /// Yönelim kestirimi yokken de kullanılabilir (ör. `w_sp = 0` ile sönümleme):
    /// INDI yalnızca jiroskoba ve moment tahminine dayanır.
    pub fn update_rate(
        &mut self,
        gyro_rps: Vec3,
        w_sp: Vec3,
        torque_est_nm: Vec3,
        inertia_kgm2: Vec3,
    ) -> Vec3 {
        let w_f = self.gyro_f.apply(gyro_rps);
        let tau_f = self.torque_f.apply(torque_est_nm);
        let alpha_f = if self.dt_s > 0.0 {
            (w_f - self.prev_gyro_f) / self.dt_s
        } else {
            Vec3::ZERO
        };
        self.prev_gyro_f = w_f;

        let k = self.gains.rate_k;
        let e = w_sp - w_f;
        let alpha_des = Vec3::new(k.x * e.x, k.y * e.y, k.z * e.z);
        let d = alpha_des - alpha_f;
        let tau = tau_f
            + Vec3::new(
                inertia_kgm2.x * d.x,
                inertia_kgm2.y * d.y,
                inertia_kgm2.z * d.z,
            );
        if tau.is_finite() { tau } else { Vec3::ZERO }
    }
}

/// Dikey hız (yukarı pozitif) PI kontrolcüsü; çıktı istenen yukarı ivme.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ClimbRateController {
    kp: f32,
    ki: f32,
    integ: f32,
    integ_max: f32,
}

impl ClimbRateController {
    /// Multikopter varsayılanı.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            kp: 3.0,
            ki: 1.0,
            integ: 0.0,
            integ_max: 4.0,
        }
    }

    /// İntegratörü sıfırlar.
    pub fn reset(&mut self) {
        self.integ = 0.0;
    }

    /// İstenen yukarı ivme, m/s². `sat` önceki tahsisin doyumudur: itki
    /// sınırdayken integratör o yönde büyümez (windup yok).
    pub fn update(
        &mut self,
        sp_up_mps: f32,
        climb_mps: f32,
        dt_s: f32,
        sat: SaturationFlags,
    ) -> f32 {
        let e = sp_up_mps - climb_mps;
        if !e.is_finite() {
            return 0.0;
        }
        let blocked = (e > 0.0 && sat.thrust_upper) || (e < 0.0 && sat.thrust_lower);
        if !blocked {
            self.integ = clamp_sym(self.integ + self.ki * e * dt_s, self.integ_max);
        }
        self.kp * e + self.integ
    }
}

/// Yatay hız (NED kuzey/doğu) PI kontrolcüsü; çıktı istenen yatay ivme.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HorizontalVelocityController {
    kp: f32,
    ki: f32,
    integ: [f32; 2],
    integ_max: f32,
    accel_max: f32,
}

impl HorizontalVelocityController {
    /// Multikopter varsayılanı.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            kp: 2.0,
            ki: 0.6,
            integ: [0.0; 2],
            integ_max: 3.0,
            accel_max: 5.0,
        }
    }

    /// İntegratörü sıfırlar.
    pub fn reset(&mut self) {
        self.integ = [0.0; 2];
    }

    /// İstenen yatay ivme `[kuzey, doğu]`, m/s² (büyüklüğü `accel_max` ile
    /// sınırlı). `saturated`: önceki adımda eğim sınırına dayanıldı; o zaman
    /// integratör büyümez (windup yok).
    pub fn update(
        &mut self,
        sp_ne: [f32; 2],
        v_ne: [f32; 2],
        dt_s: f32,
        saturated: bool,
    ) -> [f32; 2] {
        let e = [sp_ne[0] - v_ne[0], sp_ne[1] - v_ne[1]];
        if !(e[0].is_finite() && e[1].is_finite()) {
            return [0.0; 2];
        }
        if !saturated {
            for (i, ei) in self.integ.iter_mut().zip(e) {
                *i = clamp_sym(*i + self.ki * ei * dt_s, self.integ_max);
            }
        }
        let a = [
            self.kp * e[0] + self.integ[0],
            self.kp * e[1] + self.integ[1],
        ];
        let n = libm::sqrtf(a[0] * a[0] + a[1] * a[1]);
        if n > self.accel_max && n > 0.0 {
            let k = self.accel_max / n;
            [a[0] * k, a[1] * k]
        } else {
            a
        }
    }
}

/// İstenen yatay ivmeden (NED, m/s²) roll/pitch açıları, rad.
///
/// İvme önce yaw çerçevesine çevrilir (ileri, sağ); ileri ivme burun aşağı
/// (negatif pitch), sağa ivme sağa yatma (pozitif roll) ister. Toplam eğim
/// `max_tilt_rad` ile sınırlanır; sınırlandıysa üçüncü değer `true`.
#[must_use]
pub fn tilt_from_accel(
    accel_ne: [f32; 2],
    yaw_rad: f32,
    g: f32,
    max_tilt_rad: f32,
) -> (f32, f32, bool) {
    let (s, c) = (libm::sinf(yaw_rad), libm::cosf(yaw_rad));
    let fwd = c * accel_ne[0] + s * accel_ne[1];
    let right = -s * accel_ne[0] + c * accel_ne[1];
    let mut pitch = -libm::atan2f(fwd, g);
    let mut roll = libm::atan2f(right, g);
    let tilt = libm::sqrtf(roll * roll + pitch * pitch);
    let sat = tilt > max_tilt_rad;
    if sat {
        let k = max_tilt_rad / tilt;
        roll *= k;
        pitch *= k;
    }
    if roll.is_finite() && pitch.is_finite() {
        (roll, pitch, sat)
    } else {
        (0.0, 0.0, false)
    }
}

/// Eğim telafili kolektif itki: yatayken `m·(g + a_up)`, eğimde dikey bileşen
/// korunacak şekilde büyütülür (eğim 45°'de sınırlanır).
#[must_use]
pub fn tilt_compensated_thrust(mass_kg: f32, g: f32, accel_up: f32, att: Quat) -> f32 {
    tilt_compensate(mass_kg * (g + accel_up), att)
}

/// Dikey bileşeni `vertical_n` olacak kolektif itki (eğim 45°'de sınırlanır;
/// negatif istek sıfıra çekilir).
#[must_use]
pub fn tilt_compensate(vertical_n: f32, att: Quat) -> f32 {
    // NED'de gövde -z (itki yönü) vektörünün dünya z bileşeni: yatayken -1.
    let up_body_z = att.rotate(Vec3::new(0.0, 0.0, -1.0)).z;
    let cos_tilt = (-up_body_z).max(core::f32::consts::FRAC_1_SQRT_2);
    let t = vertical_n / cos_tilt;
    if t.is_finite() { t.max(0.0) } else { 0.0 }
}

/// Roll/pitch/yaw açılarından (rad) yönelim. Yaw dünya z ekseninde.
#[must_use]
pub fn attitude_from_euler(roll: f32, pitch: f32, yaw: f32) -> Quat {
    Quat::from_euler(roll, pitch, yaw).normalize()
}

fn clamp_sym(v: f32, lim: f32) -> f32 {
    if v.is_nan() {
        0.0
    } else {
        v.clamp(-lim.abs(), lim.abs())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core_math::Vec3Ext;

    fn norm(v: Vec3) -> f32 {
        v.norm()
    }

    fn kontrolcu() -> AttitudeController {
        AttitudeController::new(AttitudeGains::multirotor_default(), 1000.0)
    }

    #[test]
    fn hedefte_iken_hiz_hedefi_sifir() {
        let c = kontrolcu();
        let q = attitude_from_euler(0.1, -0.2, 1.0);
        let sp = AttitudeSetpoint {
            att: q,
            yaw_rate_ff_rps: 0.0,
        };
        assert!(norm(c.rate_setpoint(q, &sp)) < 1e-4);
    }

    #[test]
    fn saga_yatma_istegi_pozitif_roll_hizi_uretir() {
        let c = kontrolcu();
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.3, 0.0, 0.0),
            yaw_rate_ff_rps: 0.0,
        };
        let w = c.rate_setpoint(Quat::IDENTITY, &sp);
        assert!(w.x > 1.0 && w.y.abs() < 1e-4 && w.z.abs() < 1e-4, "{w:?}");
    }

    #[test]
    fn hiz_hedefi_sinirlanir_ve_kisa_yol_secilir() {
        let c = kontrolcu();
        // 170° yaw hatası: sınırda ve doğru yönde.
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.0, 0.0, 2.97),
            yaw_rate_ff_rps: 0.0,
        };
        let w = c.rate_setpoint(Quat::IDENTITY, &sp);
        assert!((w.z - 2.0).abs() < 1e-4, "{w:?}");
        // Aynı yönelimin işaret değiştirmiş kuaterniyonu aynı sonucu verir.
        let q = attitude_from_euler(0.0, 0.0, 2.97);
        let sp2 = AttitudeSetpoint {
            att: Quat::new(-q.w, -q.x, -q.y, -q.z),
            yaw_rate_ff_rps: 0.0,
        };
        assert!((c.rate_setpoint(Quat::IDENTITY, &sp2).z - 2.0).abs() < 1e-4);
    }

    #[test]
    fn indi_durgun_ve_hedefteyken_tahmini_momenti_korur() {
        let mut c = kontrolcu();
        let tau0 = Vec3::new(0.01, -0.02, 0.003);
        c.reset(Vec3::ZERO, tau0);
        let sp = AttitudeSetpoint {
            att: Quat::IDENTITY,
            yaw_rate_ff_rps: 0.0,
        };
        let tau = c.update(
            Quat::IDENTITY,
            Vec3::ZERO,
            &sp,
            tau0,
            Vec3::new(0.02, 0.02, 0.04),
        );
        assert!((tau - tau0).max_abs() < 1e-5, "{tau:?}");
    }

    #[test]
    fn nan_girdi_sifir_moment_uretir() {
        let mut c = kontrolcu();
        let sp = AttitudeSetpoint {
            att: Quat::IDENTITY,
            yaw_rate_ff_rps: 0.0,
        };
        let tau = c.update(
            Quat::IDENTITY,
            Vec3::new(f32::NAN, 0.0, 0.0),
            &sp,
            Vec3::ZERO,
            Vec3::new(0.02, 0.02, 0.04),
        );
        assert!(tau.is_finite());
    }

    #[test]
    fn tirmanma_integratoru_doyumda_buyumez() {
        let mut v = ClimbRateController::multirotor_default();
        let sat = SaturationFlags {
            thrust_upper: true,
            ..SaturationFlags::default()
        };
        for _ in 0..1000 {
            let _ = v.update(2.0, 0.0, 1e-3, sat);
        }
        assert_eq!(v.integ, 0.0);
        let _ = v.update(2.0, 0.0, 1e-3, SaturationFlags::default());
        assert!(v.integ > 0.0);
    }

    #[test]
    fn ileri_ivme_burun_asagi_saga_ivme_saga_yatma() {
        // Yaw 0: kuzey = ileri.
        let (r, p, sat) = tilt_from_accel([2.0, 0.0], 0.0, 9.8, 0.5);
        assert!(p < -0.1 && r.abs() < 1e-6 && !sat, "{r} {p}");
        let (r, p, _) = tilt_from_accel([0.0, 2.0], 0.0, 9.8, 0.5);
        assert!(r > 0.1 && p.abs() < 1e-6, "{r} {p}");
        // Yaw 90° (doğuya bakıyor): doğuya ivme ileri demektir.
        let (r, p, _) = tilt_from_accel([0.0, 2.0], core::f32::consts::FRAC_PI_2, 9.8, 0.5);
        assert!(p < -0.1 && r.abs() < 1e-5, "{r} {p}");
    }

    #[test]
    fn egim_siniri_yonu_korur() {
        let (r, p, sat) = tilt_from_accel([20.0, 20.0], 0.0, 9.8, 0.3);
        assert!(sat);
        assert!((libm::sqrtf(r * r + p * p) - 0.3).abs() < 1e-5);
        assert!((r + p).abs() < 1e-5, "kuzeydoğu: roll = -pitch");
    }

    #[test]
    fn yatay_hiz_integratoru_doyumda_buyumez_ivme_sinirli() {
        let mut v = HorizontalVelocityController::multirotor_default();
        for _ in 0..1000 {
            let _ = v.update([10.0, 0.0], [0.0, 0.0], 1e-3, true);
        }
        assert_eq!(v.integ, [0.0; 2]);
        let a = v.update([10.0, 10.0], [0.0, 0.0], 1e-3, false);
        assert!((libm::sqrtf(a[0] * a[0] + a[1] * a[1]) - 5.0).abs() < 1e-4);
        assert_eq!(v.update([f32::NAN, 0.0], [0.0, 0.0], 1e-3, false), [0.0; 2]);
    }

    #[test]
    fn egim_telafisi() {
        let t0 = tilt_compensated_thrust(2.0, 9.8, 0.0, Quat::IDENTITY);
        assert!((t0 - 19.6).abs() < 1e-4);
        let t30 = tilt_compensated_thrust(
            2.0,
            9.8,
            0.0,
            attitude_from_euler(core::f32::consts::FRAC_PI_6, 0.0, 0.0),
        );
        assert!((t30 - 19.6 / 0.866).abs() < 0.01, "{t30}");
        // Sınır: 80° eğimde 45°'lik telafiyle kalır.
        let t80 = tilt_compensated_thrust(2.0, 9.8, 0.0, attitude_from_euler(1.4, 0.0, 0.0));
        assert!((t80 - 19.6 * core::f32::consts::SQRT_2).abs() < 0.01);
    }
}
