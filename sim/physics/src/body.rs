// SPDX-License-Identifier: Apache-2.0
//! Altı serbestlik dereceli rijit cisim ve ortam.

use crate::math::{Quat, V3};

/// Kütle ve atalet.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BodyParams {
    /// Kütle, kg.
    pub mass_kg: f32,
    /// Asal atalet momentleri (köşegen atalet tensörü), kg·m².
    pub inertia_kgm2: V3,
}

/// Cismin gerçek (ground truth) durumu.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct BodyState {
    /// Konum, NED, m.
    pub pos_ned_m: V3,
    /// Hız, NED, m/s.
    pub vel_ned_mps: V3,
    /// Gövdeden dünyaya dönüşüm.
    pub att: Quat,
    /// Açısal hız, gövde, rad/s.
    pub omega_body_rps: V3,
    /// Son adımda uygulanan ivme, NED, m/s². IMU modeli özgül kuvveti bundan
    /// üretir.
    pub accel_ned_mps2: V3,
    /// Yerde mi.
    pub on_ground: bool,
    /// Temas anında sıfırlanan ama ivmeölçere henüz yansımamış hız, NED, m/s.
    ///
    /// Esnek olmayan temas hızı tek adımda sıfırlar; gerçek bir IMU ise bu
    /// darbeyi (iniş takımının birkaç ms'lik sönümlemesi) ölçer. Bu alan
    /// darbeyi sonraki adımların ivmesine, [`MAX_CONTACT_DECEL_MPS2`] ile
    /// sınırlı olarak yayar; aksi hâlde kestirimci yere değdiğini yalnızca
    /// GNSS/baro üzerinden, saniyeler içinde öğrenir.
    pub contact_impulse_ned_mps: V3,
}

/// Temas darbesinin ivmeölçere yansıtıldığı en büyük ivme, m/s² (~15 g;
/// tipik MEMS ±16 g aralığının içinde, makullük eşiğinin altında).
pub const MAX_CONTACT_DECEL_MPS2: f32 = 150.0;

impl BodyState {
    /// Verilen yükseklikte (m), durağan ve düz başlangıç.
    #[must_use]
    pub fn at_altitude(alt_m: f32) -> Self {
        Self {
            pos_ned_m: V3::new(0.0, 0.0, -alt_m),
            on_ground: alt_m <= 0.0,
            ..Self::default()
        }
    }

    /// Yerden yükseklik, m.
    #[must_use]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned_m.z
    }

    /// Gövdede ölçülen özgül kuvvet (ivmeölçerin gerçek değeri), m/s².
    ///
    /// Serbest düşüşte sıfır, yerde durağanken `(0, 0, -g)`.
    #[must_use]
    pub fn specific_force_body(&self, env: &Environment) -> V3 {
        self.att.rotate_inv(self.accel_ned_mps2 - env.gravity_ned())
    }
}

/// Ortam.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Environment {
    /// Yer çekimi ivmesi, m/s².
    pub gravity_mps2: f32,
    /// Sabit rüzgâr, NED, m/s.
    pub wind_ned_mps: V3,
    /// Hava yoğunluğu, kg/m³.
    pub air_density: f32,
    /// Yer yüzeyinin NED z koordinatı.
    pub ground_z_m: f32,
}

impl Default for Environment {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.806_65,
            wind_ned_mps: V3::ZERO,
            air_density: 1.225,
            ground_z_m: 0.0,
        }
    }
}

impl Environment {
    /// Yer çekimi vektörü, NED.
    #[must_use]
    pub fn gravity_ned(&self) -> V3 {
        V3::new(0.0, 0.0, self.gravity_mps2)
    }
}

/// Gövdeye etkiyen toplam kuvvet ve moment (yer çekimi hariç), gövde çerçevesi.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Wrench {
    /// Kuvvet, N.
    pub force_body_n: V3,
    /// Moment, N·m.
    pub torque_body_nm: V3,
}

/// Bir adımın yan bilgisi.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct StepInfo {
    /// Bu adımda yere değdi mi (havadan yere geçiş).
    pub touched_down: bool,
    /// Temas anındaki dikey hız, m/s (aşağı pozitif). Kaza analizi ve iniş
    /// testleri için.
    pub impact_speed_mps: f32,
}

/// Cismi `dt` kadar ilerletir (yarı örtük Euler).
///
/// Yer teması basit ve esnek olmayandır: cisim yere değdiğinde dikey hız
/// sıfırlanır; yerdeyken net kuvvet aşağı yönlüyse yer onu taşır (ivme, hız ve
/// açısal hız sıfır), yukarı yönlüyse kalkar. Bu model iniş/kalkış mantığını ve
/// IMU'nun yerdeki okumasını doğru üretir; sekme, devrilme ve sürtünme
/// dinamiği bu fazın kapsamı dışındadır.
pub fn step(s: &mut BodyState, p: &BodyParams, env: &Environment, w: &Wrench, dt: f32) -> StepInfo {
    let mut info = StepInfo::default();

    // Öteleme.
    let mut accel = (s.att.rotate(w.force_body_n) / p.mass_kg) + env.gravity_ned();

    // Dönme: I·ω̇ = τ − ω × (I·ω)  (köşegen atalet).
    let i = p.inertia_kgm2;
    let iw = s.omega_body_rps.hadamard(i);
    let net = w.torque_body_nm - s.omega_body_rps.cross(iw);
    let mut omega_dot = V3::new(net.x / i.x, net.y / i.y, net.z / i.z);

    // Yerdeyken aşağı itilen cisim yerinde kalır.
    if s.on_ground && accel.z >= 0.0 {
        accel = V3::ZERO;
        omega_dot = V3::ZERO;
        s.vel_ned_mps = V3::ZERO;
        s.omega_body_rps = V3::ZERO;
    }

    s.vel_ned_mps += accel * dt;
    s.pos_ned_m += s.vel_ned_mps * dt;
    s.omega_body_rps += omega_dot * dt;
    s.att = s.att.integrate(s.omega_body_rps, dt);
    s.accel_ned_mps2 = accel;

    // Yere nüfuz etme: temas.
    if s.pos_ned_m.z >= env.ground_z_m {
        if !s.on_ground {
            info.touched_down = true;
            info.impact_speed_mps = s.vel_ned_mps.z.max(0.0);
        }
        s.pos_ned_m.z = env.ground_z_m;
        if !s.on_ground {
            s.contact_impulse_ned_mps = s.vel_ned_mps;
        }
        s.vel_ned_mps = V3::ZERO;
        s.omega_body_rps = V3::ZERO;
        s.accel_ned_mps2 = V3::ZERO;
        s.on_ground = true;
        // Darbe, sınırlı yavaşlama olarak IMU'nun gördüğü ivmeye yayılır.
        let imp = s.contact_impulse_ned_mps;
        let n = imp.norm();
        if n > 0.0 && dt > 0.0 {
            let dv = n.min(MAX_CONTACT_DECEL_MPS2 * dt);
            s.accel_ned_mps2 = imp * (-dv / (n * dt));
            s.contact_impulse_ned_mps = if dv >= n {
                V3::ZERO
            } else {
                imp * (1.0 - dv / n)
            };
        }
    } else {
        s.on_ground = false;
        s.contact_impulse_ned_mps = V3::ZERO;
    }
    info
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1e-3;

    fn kutu() -> BodyParams {
        BodyParams {
            mass_kg: 2.0,
            inertia_kgm2: V3::new(0.02, 0.02, 0.04),
        }
    }

    #[test]
    fn serbest_dusus_analitik_sonuca_uyar() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(100.0);
        for _ in 0..1000 {
            step(&mut s, &kutu(), &env, &Wrench::default(), DT);
        }
        // 1 s sonra: düşülen mesafe ½gt² ≈ 4.903 m, hız g·t.
        assert!(
            (s.altitude_m() - (100.0 - 4.903)).abs() < 0.01,
            "{}",
            s.altitude_m()
        );
        assert!((s.vel_ned_mps.z - 9.807).abs() < 1e-3);
        // Serbest düşüşte ivmeölçer sıfır okur.
        assert!(s.specific_force_body(&env).norm() < 1e-4);
    }

    #[test]
    fn yere_carpma_hizi_ve_zamani() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(10.0);
        let mut temas = None;
        for k in 0..3000 {
            let info = step(&mut s, &kutu(), &env, &Wrench::default(), DT);
            if info.touched_down {
                temas = Some((k as f32 * DT, info.impact_speed_mps));
                break;
            }
        }
        let (t, v) = temas.expect("yere inmedi");
        // √(2h/g) = 1.428 s, √(2gh) = 14.0 m/s.
        assert!((t - 1.428).abs() < 0.01, "t={t}");
        assert!((v - 14.0).abs() < 0.05, "v={v}");
        assert_eq!(s.altitude_m(), 0.0);
    }

    #[test]
    fn yerdeki_cisim_yere_gomulmez_ve_ivmeolcer_g_okur() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(0.0);
        for _ in 0..500 {
            step(&mut s, &kutu(), &env, &Wrench::default(), DT);
        }
        assert_eq!(s.altitude_m(), 0.0);
        assert!(s.on_ground);
        let f = s.specific_force_body(&env);
        assert!((f.z + 9.806_65).abs() < 1e-4 && f.x.abs() < 1e-6, "{f:?}");
    }

    #[test]
    fn carpma_darbesi_ivmeolcere_sinirli_yansir() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(1.0);
        let mut carpma = 0.0;
        let mut dv = 0.0;
        let mut en_buyuk: f32 = 0.0;
        for _ in 0..2000 {
            let info = step(&mut s, &kutu(), &env, &Wrench::default(), DT);
            if info.touched_down {
                carpma = info.impact_speed_mps;
            }
            if s.on_ground {
                let a = s.accel_ned_mps2.norm();
                en_buyuk = en_buyuk.max(a);
                dv += a * DT;
            }
        }
        assert!(carpma > 4.0, "{carpma}");
        // Kaybolan hızın tamamı IMU'ya yansıdı, sınır aşılmadı.
        assert!((dv - carpma).abs() < 1e-3, "dv {dv} çarpma {carpma}");
        assert!(en_buyuk <= MAX_CONTACT_DECEL_MPS2 + 1e-3);
        // Darbe bitince yerde durağan okuma geri gelir.
        assert!((s.specific_force_body(&env).z + 9.806_65).abs() < 1e-4);
    }

    #[test]
    fn yeterli_itki_ile_kalkar() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(0.0);
        let itki = Wrench {
            force_body_n: V3::new(0.0, 0.0, -2.0 * 9.806_65 * 1.5),
            ..Wrench::default()
        };
        for _ in 0..500 {
            step(&mut s, &kutu(), &env, &itki, DT);
        }
        assert!(!s.on_ground);
        // Net ivme 0.5g yukarı, 0.5 s: ½·4.9·0.25 ≈ 0.61 m.
        assert!((s.altitude_m() - 0.613).abs() < 0.01, "{}", s.altitude_m());
    }

    #[test]
    fn sabit_moment_acisal_ivme_uretir() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(1000.0);
        let w = Wrench {
            torque_body_nm: V3::new(0.02, 0.0, 0.0),
            ..Wrench::default()
        };
        for _ in 0..100 {
            step(&mut s, &kutu(), &env, &w, DT);
        }
        // τ/I = 1 rad/s², 0.1 s -> 0.1 rad/s.
        assert!(
            (s.omega_body_rps.x - 0.1).abs() < 1e-4,
            "{:?}",
            s.omega_body_rps
        );
    }
}
