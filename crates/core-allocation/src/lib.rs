// SPDX-License-Identifier: GPL-3.0-or-later
//! Kontrol tahsisi (mixer) ve doyum yönetimi.
//!
//! İstenen genelleştirilmiş kuvvet (kolektif itki + gövde momenti) motor
//! itkilerine, oradan normalize komutlara çevrilir. Motorlar `[t_min, t_max]`
//! aralığına sığmadığında istenen kuvvet **sessizce kırpılmaz**: öncelik
//! sırasıyla feda edilir ve hangi eksenin feda edildiği [`SaturationFlags`]
//! ile bildirilir. INDI ve dikey hız döngüsü bu bayraklarla windup'ı önler.
//!
//! # Öncelik (plan: "moment daima itkiden önce gelir")
//!
//! 1. **Roll/pitch** — yönelimi korumak aracı havada tutar. Sığmıyorsa
//!    orantılı küçültülür (yön korunur).
//! 2. **Kolektif itki** — roll/pitch'e yer açmak için kaydırılır.
//! 3. **Yaw** — en zayıf eksen; kalan boşluğa göre küçültülür.

#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_types::{ActuatorSet, SaturationFlags, Vec3, Wrench};
use core_vehicle::{MAX_FRAME_MOTORS, MultirotorParams};

/// Tahsis sonucu.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Allocation {
    /// Motor komutları (`motor_count` dolu) ve doyum bayrakları.
    pub actuators: ActuatorSet,
    /// Komutlanan motor itkileri, N (the frame's motors are filled).
    pub thrust_n: [f32; MAX_FRAME_MOTORS],
    /// Bu itkilerin fiilen ürettiği kuvvet/moment (gövde çerçevesi).
    pub achieved: Wrench,
}

/// Multirotor allocation for the frame in `p` (the name is historical).
///
/// `collective_n`: yukarı yönlü toplam itki isteği (N). `torque_nm`: gövde
/// momenti isteği. `idle_cmd`: arm iken motorların düşmeyeceği en düşük
/// normalize komut (havada pervane durmasın).
///
/// Girdi `NaN` ise o bileşen sıfır sayılır; çıktı daima sonludur.
#[must_use]
pub fn allocate_quad_x(
    p: &MultirotorParams,
    collective_n: f32,
    torque_nm: Vec3,
    idle_cmd: f32,
) -> Allocation {
    let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
    let tq = Vec3::new(fin(torque_nm.x), fin(torque_nm.y), fin(torque_nm.z));
    let t_max = p.max_thrust_n.max(0.0);
    let t_min = p.cmd_to_thrust(fin(idle_cmd)).min(t_max);
    let avail = t_max - t_min;
    let a_m = p.arm_m;
    let k = p.yaw_moment_per_thrust_m;
    let g = p.frame.geometry();
    let n = g.len();
    #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
    let nf = n as f32;
    let mut sat = SaturationFlags::default();

    // Least-squares inverse of the frame's roll/pitch effectiveness (2x2,
    // `sum b b^T` with b = (-y, x) * arm); every frame here is balanced, so
    // yaw is decoupled and is `s * tz / (n k)`. For a quad X this is the
    // original `(-sy tx + sx ty) / (4 r)`.
    let (mut sxx, mut syy, mut sxy) = (0.0f32, 0.0f32, 0.0f32);
    for &(x, y, _) in g {
        sxx += y * y;
        syy += x * x;
        sxy -= x * y;
    }
    let a2 = a_m * a_m;
    let (sxx, syy, sxy) = (sxx * a2, syy * a2, sxy * a2);
    let det = sxx * syy - sxy * sxy;
    // u = M^-1 (tx, ty)
    let (ux, uy) = if det.abs() > 1e-12 {
        (
            (syy * tq.x - sxy * tq.y) / det,
            (sxx * tq.y - sxy * tq.x) / det,
        )
    } else {
        (0.0, 0.0)
    };
    let mut rp = [0.0f32; MAX_FRAME_MOTORS];
    let mut yw = [0.0f32; MAX_FRAME_MOTORS];
    for (i, &(x, y, s)) in g.iter().enumerate() {
        rp[i] = -y * a_m * ux + x * a_m * uy;
        yw[i] = if k > 0.0 { s * tq.z / (nf * k) } else { 0.0 };
    }

    // 1. Roll/pitch farkı motor aralığına sığmalı.
    let (lo, hi) = min_max(&rp[..n]);
    let span = hi - lo;
    if span > avail {
        let s = if span > 0.0 { avail / span } else { 0.0 };
        for v in &mut rp[..n] {
            *v *= s;
        }
        sat.roll = tq.x != 0.0;
        sat.pitch = tq.y != 0.0;
    }
    let (lo, hi) = min_max(&rp[..n]);
    // 2. Kolektif, roll/pitch'e yer açacak şekilde kaydırılır.
    let c_req = fin(collective_n) / nf;
    let c = c_req.clamp(t_min - lo, (t_max - hi).max(t_min - lo));
    if c > c_req {
        sat.thrust_lower = true;
    } else if c < c_req {
        sat.thrust_upper = true;
    }

    // 3. Yaw kalan boşluğa sığdırılır.
    let mut s_yaw: f32 = 1.0;
    for i in 0..n {
        let base = c + rp[i];
        let room = if yw[i] > 0.0 {
            t_max - base
        } else {
            base - t_min
        };
        let need = yw[i].abs();
        if need > 0.0 {
            s_yaw = s_yaw.min((room / need).max(0.0));
        }
    }
    if s_yaw < 1.0 {
        sat.yaw = true;
    }

    let mut a = ActuatorSet::disarmed();
    let mut t = [0.0f32; MAX_FRAME_MOTORS];
    for i in 0..n {
        t[i] = (c + rp[i] + yw[i] * s_yaw).clamp(t_min, t_max);
        a.set_motor(i, p.thrust_to_cmd(t[i]));
    }
    a.saturation = sat;
    a.sanitize();

    Allocation {
        actuators: a,
        thrust_n: t,
        achieved: Wrench {
            force_n: Vec3::new(0.0, 0.0, -t[..n].iter().sum::<f32>()),
            torque_nm: p.torque_from_thrusts(&t[..n]),
        },
    }
}

fn min_max(v: &[f32]) -> (f32, f32) {
    v.iter()
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), &x| {
            (lo.min(x), hi.max(x))
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDLE: f32 = 0.08;

    fn p() -> MultirotorParams {
        MultirotorParams::quad_x_2kg()
    }

    fn yakin(a: Vec3, b: Vec3, tol: f32) -> bool {
        (a - b).max_abs() < tol
    }

    #[test]
    fn every_frame_produces_the_requested_torque_and_thrust() {
        for f in core_vehicle::Frame::ALL {
            let p = MultirotorParams::reference_on(f);
            let tq = Vec3::new(0.3, -0.2, 0.05);
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let collective = 5.0 * f.motors() as f32;
            let a = allocate_quad_x(&p, collective, tq, IDLE);
            assert!(
                !a.actuators.saturation.any(),
                "{f:?}: {:?}",
                a.actuators.saturation
            );
            assert!(
                yakin(a.achieved.torque_nm, tq, 1e-4),
                "{f:?}: {:?}",
                a.achieved
            );
            assert!((a.achieved.force_n.z + collective).abs() < 1e-3, "{f:?}");
            assert_eq!(usize::from(a.actuators.motor_count), f.motors());
        }
    }

    #[test]
    fn doyumsuz_istek_birebir_uretilir() {
        let tq = Vec3::new(0.3, -0.2, 0.05);
        let a = allocate_quad_x(&p(), 20.0, tq, IDLE);
        assert!(
            !a.actuators.saturation.any(),
            "{:?}",
            a.actuators.saturation
        );
        assert!(yakin(a.achieved.torque_nm, tq, 1e-4), "{:?}", a.achieved);
        assert!((a.achieved.force_n.z + 20.0).abs() < 1e-4);
        assert_eq!(a.actuators.motor_count, 4);
    }

    #[test]
    fn asiri_roll_istegi_yonu_koruyarak_kucultulur() {
        let tq = Vec3::new(50.0, 25.0, 0.0);
        let a = allocate_quad_x(&p(), 20.0, tq, IDLE);
        let s = a.actuators.saturation;
        assert!(s.roll && s.pitch);
        let m = a.achieved.torque_nm;
        // Yön korunur: roll/pitch oranı 2.
        assert!((m.x / m.y - 2.0).abs() < 1e-3, "{m:?}");
        assert!(a.thrust_n.iter().all(|t| *t >= 0.0 && *t <= 12.0));
    }

    #[test]
    fn yaw_roll_pitch_icin_feda_edilir() {
        // Neredeyse tam gaz + büyük roll + büyük yaw: yaw küçülür, roll kalır.
        let tq = Vec3::new(1.5, 0.0, 1.0);
        let a = allocate_quad_x(&p(), 44.0, tq, IDLE);
        let s = a.actuators.saturation;
        assert!(s.yaw && !s.roll, "{s:?}");
        assert!((a.achieved.torque_nm.x - 1.5).abs() < 1e-3);
        assert!(a.achieved.torque_nm.z < 1.0);
    }

    #[test]
    fn dusuk_gazda_moment_icin_itki_yukseltilir_ve_bildirilir() {
        let a = allocate_quad_x(&p(), 0.0, Vec3::new(0.5, 0.0, 0.0), IDLE);
        assert!(a.actuators.saturation.thrust_lower);
        assert!((a.achieved.torque_nm.x - 0.5).abs() < 1e-3);
        assert!(
            a.actuators
                .active_motors()
                .iter()
                .all(|c| *c >= IDLE - 1e-6)
        );
    }

    #[test]
    fn gecersiz_girdi_sonlu_cikti_uretir() {
        let a = allocate_quad_x(
            &p(),
            f32::NAN,
            Vec3::new(f32::INFINITY, 0.0, f32::NAN),
            IDLE,
        );
        assert!(a.actuators.motors.iter().all(|m| m.is_finite()));
        assert!(a.thrust_n.iter().all(|t| t.is_finite()));
    }
}
