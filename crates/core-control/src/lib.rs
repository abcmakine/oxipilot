// SPDX-License-Identifier: GPL-3.0-or-later
//! Control: attitude (P) → angular rate (INDI) and vertical speed (PI).
//!
//! # INDI
//!
//! Incremental nonlinear dynamic inversion uses only the inertia and the **measured**
//! angular acceleration instead of a detailed vehicle model:
//!
//! ```text
//! τ_cmd = τ_f + I · (α_des − α_f)
//! α_des = K_rate ⊙ (ω_sp − ω_f)
//! ```
//!
//! `α_f` is the derivative of the filtered gyro, `τ_f` is the "actually produced
//! moment" estimate passed through the same filter (the vehicle plugin's motor model).
//! Model error, wind and centre-of-gravity shift already show up in `α_f`, so
//! the control law rejects them without modelling them separately. When allocation saturates,
//! `τ_f` tracks what was actually produced, so the integrator has no windup.
//!
//! The two filters must be **the same**: a phase difference between them turns
//! into a permanent error in the incremental law.
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_math::QuatExt;
use core_math::filter::LowPass2V3;
use core_types::{Quat, SaturationFlags, Vec3};

/// Attitude and angular-rate controller gains.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeGains {
    /// Attitude error → angular-rate target, 1/s.
    pub att_p: Vec3,
    /// Angular-rate error → requested angular acceleration, 1/s.
    pub rate_k: Vec3,
    /// Angular-rate target limit, rad/s.
    pub rate_max_rps: Vec3,
    /// Cutoff frequency of the gyro and moment-estimate filter, Hz.
    pub filter_hz: f32,
}

impl AttitudeGains {
    /// Initial gains for a 2 kg class multicopter.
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

/// Attitude target.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeSetpoint {
    /// Requested attitude (body to NED).
    pub att: Quat,
    /// Yaw-rate feed-forward, rad/s (body z).
    pub yaw_rate_ff_rps: f32,
}

/// Attitude + INDI angular-rate controller.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeController {
    gains: AttitudeGains,
    dt_s: f32,
    gyro_f: LowPass2V3,
    torque_f: LowPass2V3,
    prev_gyro_f: Vec3,
    yaw_g2: f32,
    yaw_inc_nm: f32,
    /// The body-rate target of the last rate-loop step, rad/s; zero after
    /// a reset (logged as the rate setpoint).
    rate_sp_rps: Vec3,
}

impl AttitudeController {
    /// Controller that will run at `loop_rate_hz`.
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
            yaw_g2: 0.0,
            yaw_inc_nm: 0.0,
            rate_sp_rps: Vec3::ZERO,
        }
    }

    /// The body-rate target the last rate-loop step ran on, rad/s (body
    /// frame): what the attitude loop handed down, or the sticks in rate
    /// mode; zero after a reset (no rate loop ran since).
    #[must_use]
    pub const fn rate_setpoint_rps(&self) -> Vec3 {
        self.rate_sp_rps
    }

    /// The rotor-acceleration share of the yaw effectiveness, `G2 / G1`
    /// (ADR-0020 stage b): how much more yaw a command step makes in its
    /// first step through the rotors' spin-up reaction than through their
    /// drag torque. The yaw increment becomes
    /// `(J_z Δα + g2 · previous increment) / (1 + g2)`: the same increment
    /// as without it once steady, but a step is spread over about
    /// `(1 + g2)` steps instead of being thrown at rotors whose reaction
    /// alone would overshoot it. 0 (the default) is plain INDI; a negative
    /// or non-finite value counts as 0.
    pub fn set_yaw_g2(&mut self, g2: f32) {
        self.yaw_g2 = if g2.is_finite() { g2.max(0.0) } else { 0.0 };
    }

    /// Settles the filters to the given instantaneous values (at arming and
    /// every step while control is disabled: no jump when it engages).
    pub fn reset(&mut self, gyro_rps: Vec3, torque_est_nm: Vec3) {
        self.gyro_f.reset(gyro_rps);
        self.torque_f.reset(torque_est_nm);
        self.prev_gyro_f = gyro_rps;
        self.yaw_inc_nm = 0.0;
        self.rate_sp_rps = Vec3::ZERO;
    }

    /// Angular-rate target from the attitude error (body frame).
    #[must_use]
    pub fn rate_setpoint(&self, att: Quat, sp: &AttitudeSetpoint) -> Vec3 {
        // Error in the body frame: q_err = q⁻¹ ⊗ q_sp. Shortest path: if w < 0,
        // the equivalent quaternion (-q) is used, so a 360° rotation is not chosen.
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

    /// One step: moment command (body, N·m).
    ///
    /// `gyro_rps` is the bias-corrected angular rate, `torque_est_nm` is the estimate of the
    /// moment the motors actually produced with the previous command, `inertia_kgm2` is the
    /// diagonal inertia.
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

    /// One step with the yaw as a rate only (Betaflight angle mode): roll
    /// and pitch rates come from the attitude error as in [`Self::update`],
    /// the body yaw rate target is the feed-forward alone, so no heading
    /// error ever reaches the yaw torque.
    pub fn update_yaw_rate(
        &mut self,
        att: Quat,
        gyro_rps: Vec3,
        sp: &AttitudeSetpoint,
        torque_est_nm: Vec3,
        inertia_kgm2: Vec3,
    ) -> Vec3 {
        let w = self.rate_setpoint(att, sp);
        let w_sp = Vec3::new(
            w.x,
            w.y,
            clamp_sym(sp.yaw_rate_ff_rps, self.gains.rate_max_rps.z),
        );
        self.update_rate(gyro_rps, w_sp, torque_est_nm, inertia_kgm2)
    }

    /// [`Self::update_yaw_rate`] without the incremental part: the moment is
    /// `I · K_rate ⊙ (ω_sp − ω_f)` alone, from the same filtered gyro, with
    /// no estimate of the moment produced added to it. It cannot build up
    /// moment while the ground holds the vehicle (INDI does: the commanded
    /// moment grows every step the vehicle does not turn), at the price of
    /// INDI's disturbance rejection: a constant disturbance moment leaves a
    /// small steady rate (and attitude) error. The moment filter is kept
    /// settled at zero, so a later INDI step starts from no increment.
    pub fn update_yaw_rate_direct(
        &mut self,
        att: Quat,
        gyro_rps: Vec3,
        sp: &AttitudeSetpoint,
        inertia_kgm2: Vec3,
    ) -> Vec3 {
        let w = self.rate_setpoint(att, sp);
        let w_sp = Vec3::new(
            w.x,
            w.y,
            clamp_sym(sp.yaw_rate_ff_rps, self.gains.rate_max_rps.z),
        );
        self.update_rate_direct(gyro_rps, w_sp, inertia_kgm2)
    }

    /// The angular-rate loop without the incremental part (see
    /// [`Self::update_yaw_rate_direct`]): `w_sp` is the body rate target.
    pub fn update_rate_direct(&mut self, gyro_rps: Vec3, w_sp: Vec3, inertia_kgm2: Vec3) -> Vec3 {
        self.rate_sp_rps = if w_sp.is_finite() { w_sp } else { Vec3::ZERO };
        let w_f = self.gyro_f.apply(gyro_rps);
        self.prev_gyro_f = w_f;
        self.torque_f.reset(Vec3::ZERO);
        self.yaw_inc_nm = 0.0;
        let k = self.gains.rate_k;
        let e = self.rate_sp_rps - w_f;
        let tau = Vec3::new(
            inertia_kgm2.x * k.x * e.x,
            inertia_kgm2.y * k.y * e.y,
            inertia_kgm2.z * k.z * e.z,
        );
        if tau.is_finite() { tau } else { Vec3::ZERO }
    }

    /// Angular-rate loop only (INDI): `w_sp` is the body angular-rate target.
    ///
    /// It can also be used without an attitude estimate (e.g. damping with `w_sp = 0`):
    /// INDI relies only on the gyro and the moment estimate.
    pub fn update_rate(
        &mut self,
        gyro_rps: Vec3,
        w_sp: Vec3,
        torque_est_nm: Vec3,
        inertia_kgm2: Vec3,
    ) -> Vec3 {
        self.rate_sp_rps = if w_sp.is_finite() { w_sp } else { Vec3::ZERO };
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
        let g2 = self.yaw_g2;
        let yaw_inc = (inertia_kgm2.z * d.z + g2 * self.yaw_inc_nm) / (1.0 + g2);
        self.yaw_inc_nm = if yaw_inc.is_finite() { yaw_inc } else { 0.0 };
        let tau = tau_f + Vec3::new(inertia_kgm2.x * d.x, inertia_kgm2.y * d.y, yaw_inc);
        if tau.is_finite() { tau } else { Vec3::ZERO }
    }
}

/// Vertical-speed (up positive) PI controller; the output is the requested upward acceleration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ClimbRateController {
    kp: f32,
    ki: f32,
    integ: f32,
    integ_max: f32,
}

impl ClimbRateController {
    /// Multicopter default.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            kp: 3.0,
            ki: 1.0,
            integ: 0.0,
            integ_max: 4.0,
        }
    }

    /// Resets the integrator.
    pub fn reset(&mut self) {
        self.integ = 0.0;
    }

    /// Requested upward acceleration, m/s². `sat` is the saturation of the previous allocation: thrust
    /// at its limit means the integrator does not grow in that direction (no windup).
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

/// Horizontal-speed (NED north/east) PI controller; the output is the requested horizontal acceleration.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HorizontalVelocityController {
    kp: f32,
    ki: f32,
    integ: [f32; 2],
    integ_max: f32,
    accel_max: f32,
}

impl HorizontalVelocityController {
    /// Multicopter default.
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

    /// Resets the integrator.
    pub fn reset(&mut self) {
        self.integ = [0.0; 2];
    }

    /// Requested horizontal acceleration `[north, east]`, m/s² (its magnitude is limited by `accel_max`).
    /// `saturated`: the tilt limit was reached in the previous step; then the
    /// integrator does not grow (no windup).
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

/// Roll/pitch angles, rad, from the requested horizontal acceleration (NED, m/s²).
///
/// The acceleration is first rotated into the yaw frame (forward, right); forward acceleration puts the nose down
/// (negative pitch), acceleration to the right requires rolling right (positive roll). Total tilt
/// is limited by `max_tilt_rad`; if it was limited, the third value is `true`.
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

/// Tilt-compensated collective thrust: when level `m·(g + a_up)`; when tilted, it is increased so the vertical
/// component is preserved (tilt is limited at 45°).
#[must_use]
pub fn tilt_compensated_thrust(mass_kg: f32, g: f32, accel_up: f32, att: Quat) -> f32 {
    tilt_compensate(mass_kg * (g + accel_up), att)
}

/// Collective thrust whose vertical component is `vertical_n` (tilt limited at 45°;
/// a negative request is pulled to zero).
#[must_use]
pub fn tilt_compensate(vertical_n: f32, att: Quat) -> f32 {
    // In NED, the world z component of the body -z (thrust direction) vector: -1 when level.
    let up_body_z = att.rotate(Vec3::new(0.0, 0.0, -1.0)).z;
    let cos_tilt = (-up_body_z).max(core::f32::consts::FRAC_1_SQRT_2);
    let t = vertical_n / cos_tilt;
    if t.is_finite() { t.max(0.0) } else { 0.0 }
}

/// Attitude from roll/pitch/yaw angles (rad). Yaw is about the world z axis.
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

    fn controller() -> AttitudeController {
        AttitudeController::new(AttitudeGains::multirotor_default(), 1000.0)
    }

    #[test]
    fn the_rate_target_handed_to_the_rate_loop_is_kept_for_the_log() {
        let mut c = controller();
        let i = Vec3::new(0.01, 0.01, 0.02);
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.3, 0.0, 0.0),
            yaw_rate_ff_rps: 0.0,
        };
        let w = c.rate_setpoint(Quat::IDENTITY, &sp);
        let _ = c.update(Quat::IDENTITY, Vec3::ZERO, &sp, Vec3::ZERO, i);
        assert_eq!(c.rate_setpoint_rps(), w);
        // Rate mode: the target is the one given.
        let _ = c.update_rate(Vec3::ZERO, Vec3::new(1.0, -2.0, 0.5), Vec3::ZERO, i);
        assert_eq!(c.rate_setpoint_rps(), Vec3::new(1.0, -2.0, 0.5));
        // A NaN target is logged as no target, and a reset clears it.
        let _ = c.update_rate(Vec3::ZERO, Vec3::new(f32::NAN, 0.0, 0.0), Vec3::ZERO, i);
        assert_eq!(c.rate_setpoint_rps(), Vec3::ZERO);
        let _ = c.update_rate(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), Vec3::ZERO, i);
        c.reset(Vec3::ZERO, Vec3::ZERO);
        assert_eq!(c.rate_setpoint_rps(), Vec3::ZERO);
    }

    #[test]
    fn rate_target_is_zero_on_target() {
        let c = controller();
        let q = attitude_from_euler(0.1, -0.2, 1.0);
        let sp = AttitudeSetpoint {
            att: q,
            yaw_rate_ff_rps: 0.0,
        };
        assert!(norm(c.rate_setpoint(q, &sp)) < 1e-4);
    }

    #[test]
    fn right_roll_request_produces_a_positive_roll_rate() {
        let c = controller();
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.3, 0.0, 0.0),
            yaw_rate_ff_rps: 0.0,
        };
        let w = c.rate_setpoint(Quat::IDENTITY, &sp);
        assert!(w.x > 1.0 && w.y.abs() < 1e-4 && w.z.abs() < 1e-4, "{w:?}");
    }

    #[test]
    fn rate_target_is_limited_and_the_short_way_is_chosen() {
        let c = controller();
        // 170° yaw error: at the limit and in the right direction.
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.0, 0.0, 2.97),
            yaw_rate_ff_rps: 0.0,
        };
        let w = c.rate_setpoint(Quat::IDENTITY, &sp);
        assert!((w.z - 2.0).abs() < 1e-4, "{w:?}");
        // The sign-flipped quaternion of the same attitude gives the same result.
        let q = attitude_from_euler(0.0, 0.0, 2.97);
        let sp2 = AttitudeSetpoint {
            att: Quat::new(-q.w, -q.x, -q.y, -q.z),
            yaw_rate_ff_rps: 0.0,
        };
        assert!((c.rate_setpoint(Quat::IDENTITY, &sp2).z - 2.0).abs() < 1e-4);
    }

    #[test]
    fn with_yaw_as_a_rate_a_heading_error_asks_for_no_yaw_torque() {
        // 40° heading error, stick centred: the full update asks for a yaw
        // moment, the rate-only one for none; roll is corrected in both.
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.2, 0.0, 0.7),
            yaw_rate_ff_rps: 0.0,
        };
        let inertia = Vec3::new(0.02, 0.02, 0.04);
        let mut full = controller();
        let mut rate = controller();
        let a = full.update(Quat::IDENTITY, Vec3::ZERO, &sp, Vec3::ZERO, inertia);
        let b = rate.update_yaw_rate(Quat::IDENTITY, Vec3::ZERO, &sp, Vec3::ZERO, inertia);
        assert!(a.z > 1e-3, "{a:?}");
        assert!(b.z.abs() < 1e-6 && b.x > 1e-3, "{b:?}");
        // The stick's rate still turns it, within the yaw rate limit.
        let sp = AttitudeSetpoint {
            yaw_rate_ff_rps: 50.0,
            ..sp
        };
        let mut c = controller();
        let w = c.update_yaw_rate(Quat::IDENTITY, Vec3::ZERO, &sp, Vec3::ZERO, inertia);
        assert!((w.z - inertia.z * 12.0 * 2.0).abs() < 1e-4, "{w:?}");
    }

    #[test]
    fn held_on_the_ground_the_direct_rate_loop_does_not_build_up_moment() {
        // 2 degrees of roll error, the vehicle cannot turn (the ground holds
        // it): INDI's commanded moment grows step after step (its estimate
        // of the moment produced follows the command), the direct law's
        // stays the same proportional moment.
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.035, 0.0, 0.0),
            yaw_rate_ff_rps: 0.0,
        };
        let inertia = Vec3::new(1.66e-5, 1.66e-5, 2.93e-5);
        let mut indi = controller();
        let mut direct = controller();
        let (mut tau_i, mut tau_d) = (Vec3::ZERO, Vec3::ZERO);
        let mut first_d = None;
        for _ in 0..500 {
            tau_i = indi.update_yaw_rate(Quat::IDENTITY, Vec3::ZERO, &sp, tau_i, inertia);
            tau_d = direct.update_yaw_rate_direct(Quat::IDENTITY, Vec3::ZERO, &sp, inertia);
            first_d.get_or_insert(tau_d);
        }
        let first_d = first_d.unwrap_or(Vec3::ZERO);
        assert!(tau_i.x > 20.0 * tau_d.x, "{tau_i:?} {tau_d:?}");
        assert!((tau_d - first_d).max_abs() < 1e-9, "{tau_d:?} {first_d:?}");
        let expect = inertia.x * 25.0 * 7.0 * 0.035;
        assert!((tau_d.x - expect).abs() < 0.02 * expect, "{tau_d:?}");
        assert!(tau_d.z.abs() < 1e-9 && direct.rate_setpoint_rps().x > 0.0);
        // A NaN rate gives no moment.
        let w = direct.update_rate_direct(Vec3::new(f32::NAN, 0.0, 0.0), Vec3::ZERO, inertia);
        assert!(w.is_finite());
    }

    #[test]
    fn indi_keeps_the_estimated_moment_when_still_and_on_target() {
        let mut c = controller();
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
    fn the_rotor_term_spreads_a_yaw_step_but_ends_at_the_same_increment() {
        let inertia = Vec3::new(0.0016, 0.0018, 0.003);
        let w_sp = Vec3::new(0.0, 0.0, 1.0);
        let mut plain = controller();
        let mut g2 = controller();
        g2.set_yaw_g2(99.0);
        let a = plain.update_rate(Vec3::ZERO, w_sp, Vec3::ZERO, inertia);
        let b = g2.update_rate(Vec3::ZERO, w_sp, Vec3::ZERO, inertia);
        // First step: a hundredth of the plain increment; roll and pitch untouched.
        assert!((b.z - a.z / 100.0).abs() < 1e-6, "{a:?} {b:?}");
        assert_eq!((a.x, a.y), (b.x, b.y));
        // Held demand: it converges on the plain increment.
        let mut last = b;
        for _ in 0..2000 {
            last = g2.update_rate(Vec3::ZERO, w_sp, Vec3::ZERO, inertia);
        }
        assert!((last.z - a.z).abs() < 1e-3 * a.z, "{last:?} vs {a:?}");
        // A reset forgets the spread increment.
        g2.reset(Vec3::ZERO, Vec3::ZERO);
        let c = g2.update_rate(Vec3::ZERO, w_sp, Vec3::ZERO, inertia);
        assert!((c.z - b.z).abs() < 1e-6);
        // Nonsense is plain INDI.
        g2.set_yaw_g2(f32::NAN);
        g2.reset(Vec3::ZERO, Vec3::ZERO);
        let d = g2.update_rate(Vec3::ZERO, w_sp, Vec3::ZERO, inertia);
        assert!((d.z - a.z).abs() < 1e-6);
    }

    #[test]
    fn nan_input_produces_zero_moment() {
        let mut c = controller();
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
    fn climb_integrator_does_not_grow_in_saturation() {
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
    fn forward_acceleration_is_nose_down_right_acceleration_is_roll_right() {
        // Yaw 0: north = forward.
        let (r, p, sat) = tilt_from_accel([2.0, 0.0], 0.0, 9.8, 0.5);
        assert!(p < -0.1 && r.abs() < 1e-6 && !sat, "{r} {p}");
        let (r, p, _) = tilt_from_accel([0.0, 2.0], 0.0, 9.8, 0.5);
        assert!(r > 0.1 && p.abs() < 1e-6, "{r} {p}");
        // Yaw 90° (facing east): acceleration to the east means forward.
        let (r, p, _) = tilt_from_accel([0.0, 2.0], core::f32::consts::FRAC_PI_2, 9.8, 0.5);
        assert!(p < -0.1 && r.abs() < 1e-5, "{r} {p}");
    }

    #[test]
    fn tilt_limit_keeps_the_direction() {
        let (r, p, sat) = tilt_from_accel([20.0, 20.0], 0.0, 9.8, 0.3);
        assert!(sat);
        assert!((libm::sqrtf(r * r + p * p) - 0.3).abs() < 1e-5);
        assert!((r + p).abs() < 1e-5, "north-east: roll = -pitch");
    }

    #[test]
    fn horizontal_speed_integrator_does_not_grow_in_saturation_and_acceleration_is_limited() {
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
    fn tilt_compensation() {
        let t0 = tilt_compensated_thrust(2.0, 9.8, 0.0, Quat::IDENTITY);
        assert!((t0 - 19.6).abs() < 1e-4);
        let t30 = tilt_compensated_thrust(
            2.0,
            9.8,
            0.0,
            attitude_from_euler(core::f32::consts::FRAC_PI_6, 0.0, 0.0),
        );
        assert!((t30 - 19.6 / 0.866).abs() < 0.01, "{t30}");
        // Limit: at 80° tilt it stays with 45° compensation.
        let t80 = tilt_compensated_thrust(2.0, 9.8, 0.0, attitude_from_euler(1.4, 0.0, 0.0));
        assert!((t80 - 19.6 * core::f32::consts::SQRT_2).abs() < 0.01);
    }
}
