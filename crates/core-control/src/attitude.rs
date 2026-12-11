// SPDX-License-Identifier: BSD-3-Clause
//! Attitude P and angular-rate PID controller (ADR-0030; the crate's
//! documentation describes the rate loop).

use crate::clamp_sym;
use crate::rpm_notch::{RpmNotch, RpmNotchConfig};
use core_math::QuatExt;
use core_math::filter::LowPass2V3;
use core_types::{Quat, Vec3};

/// Default cutoff of the first-order low-pass on the derivative term, Hz
/// (PX4's `IMU_DGYRO_CUTOFF` default): the derivative of a gyro amplifies
/// its noise with frequency.
pub const D_LPF_HZ: f32 = 30.0;

/// Rate error at which the integrator's gain has fallen to zero, rad/s
/// (PX4: 400 deg/s; up to 100 deg/s the gain is almost whole, at 200 deg/s
/// three quarters).
pub const I_FACTOR_RPS: f32 = 400.0 * core::f32::consts::PI / 180.0;

/// Cutoff of the first-order low-pass on the yaw torque the rate loop
/// hands to the mixer, Hz (PX4 `MC_YAW_TQ_CUTOFF` and its default). A yaw
/// torque comes from the rotors' drag only slowly; a fast change of it is
/// mostly the reaction of rotors speeding up and down, which on a small
/// vehicle with a large rotor momentum against its yaw inertia closed a
/// fast yaw limit cycle (the 3-inch SITL vehicle, the motors swinging
/// between idle and full). 2 Hz is far below the 500 Hz loop and the
/// motors' 20..30 ms lag, and above the yaw loop's own bandwidth on every
/// simulated vehicle (DL353).
pub const YAW_TORQUE_LPF_HZ: f32 = 2.0;

/// Attitude and angular-rate controller gains.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeGains {
    /// Attitude error → angular-rate target, 1/s.
    pub att_p: Vec3,
    /// Angular-rate target limit, rad/s.
    pub rate_max_rps: Vec3,
    /// Cutoff frequency of the gyro low-pass, Hz.
    pub filter_hz: f32,
    /// Cutoff frequency of the D term's low-pass, Hz.
    pub d_filter_hz: f32,
    /// Rate error → normalised torque, per rad/s.
    pub rate_p: Vec3,
    /// Integrated rate error → normalised torque, per rad.
    pub rate_i: Vec3,
    /// Angular acceleration → normalised torque, per rad/s².
    pub rate_d: Vec3,
    /// Bound of the integrator, normalised torque.
    pub i_max: Vec3,
}

impl AttitudeGains {
    /// PX4's defaults: attitude P 6.5 / 6.5 / 2.8 (`MC_ROLL_P`, `MC_PITCH_P`,
    /// `MC_YAW_P`), rate limits 220 / 220 / 200 deg/s (`MC_*RATE_MAX`), rate
    /// P 0.15 / 0.15 / 0.2, I 0.2 / 0.2 / 0.1, D 0.003 / 0.003 / 0
    /// (`MC_*RATE_P/I/D`), integrator limit 0.3 (`MC_*_INT_LIM`).
    #[must_use]
    pub const fn multirotor_default() -> Self {
        const DEG: f32 = core::f32::consts::PI / 180.0;
        Self {
            att_p: Vec3::new(6.5, 6.5, 2.8),
            rate_max_rps: Vec3::new(220.0 * DEG, 220.0 * DEG, 200.0 * DEG),
            filter_hz: 60.0,
            d_filter_hz: D_LPF_HZ,
            rate_p: Vec3::new(0.15, 0.15, 0.2),
            rate_i: Vec3::new(0.2, 0.2, 0.1),
            rate_d: Vec3::new(0.003, 0.003, 0.0),
            i_max: Vec3::new(0.3, 0.3, 0.3),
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

/// Attitude P + angular-rate PID controller.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AttitudeController {
    gains: AttitudeGains,
    dt_s: f32,
    gyro_f: LowPass2V3,
    /// The motor-following notches after the low-pass (`GYRO_RPM_EN`,
    /// ADR-0021 order).
    rpm_notch: RpmNotch,
    prev_gyro_f: Vec3,
    /// Filtered derivative of the filtered gyro, rad/s².
    accel_f: Vec3,
    /// First-order coefficient of the derivative's low-pass.
    d_alpha: f32,
    /// First-order coefficient of the yaw torque's low-pass
    /// ([`YAW_TORQUE_LPF_HZ`]).
    yaw_alpha: f32,
    /// The filtered yaw torque, normalised.
    yaw_tq_f: f32,
    integ: Vec3,
    integrating: bool,
    /// Signed torque the mixer could not deliver on the last step.
    unallocated: Vec3,
    /// The body-rate target of the last rate-loop step, rad/s; zero after
    /// a reset (logged as the rate setpoint).
    rate_sp_rps: Vec3,
    /// The attitude target of the last attitude-loop step; `None` after a
    /// reset or a rate-only step (diagnostics: the simulation measures the
    /// commanded tilt with it, HL2).
    att_sp: Option<Quat>,
    /// The rate set-point residual port's term, rad/s (body), added to
    /// every rate target (ADR-0054 section 5.2; already clamped, slewed
    /// and blended by the port). Zero when the port acts on nothing.
    #[cfg(feature = "nn")]
    rate_sp_residual_rps: Vec3,
    /// Whether [`Self::rate_sp_residual_rps`] is added at all.
    #[cfg(feature = "nn")]
    rate_sp_residual_on: bool,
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
        let d_hz = if gains.d_filter_hz.is_finite() && gains.d_filter_hz > 0.0 {
            gains.d_filter_hz
        } else {
            D_LPF_HZ
        };
        let rc = 1.0 / (2.0 * core::f32::consts::PI * d_hz);
        let rc_yaw = 1.0 / (2.0 * core::f32::consts::PI * YAW_TORQUE_LPF_HZ);
        Self {
            gains,
            dt_s,
            gyro_f: LowPass2V3::new(gains.filter_hz, loop_rate_hz),
            rpm_notch: RpmNotch::new(loop_rate_hz),
            prev_gyro_f: Vec3::ZERO,
            accel_f: Vec3::ZERO,
            d_alpha: if dt_s > 0.0 { dt_s / (dt_s + rc) } else { 0.0 },
            yaw_alpha: if dt_s > 0.0 {
                dt_s / (dt_s + rc_yaw)
            } else {
                1.0
            },
            yaw_tq_f: 0.0,
            integ: Vec3::ZERO,
            integrating: false,
            unallocated: Vec3::ZERO,
            rate_sp_rps: Vec3::ZERO,
            att_sp: None,
            #[cfg(feature = "nn")]
            rate_sp_residual_rps: Vec3::ZERO,
            #[cfg(feature = "nn")]
            rate_sp_residual_on: false,
        }
    }

    /// The rate set-point residual (ADR-0054): added to the body-rate
    /// target of every rate-loop step until set again. `None` (the port
    /// acts on nothing) adds nothing at all, so the loop's numbers are
    /// those of a build without the port; a non-finite term is nothing.
    #[cfg(feature = "nn")]
    pub fn set_rate_sp_residual(&mut self, r: Option<Vec3>) {
        self.rate_sp_residual_rps = match r {
            Some(v) if v.is_finite() => v,
            _ => Vec3::ZERO,
        };
        self.rate_sp_residual_on = r.is_some_and(Vec3::is_finite);
    }

    /// The attitude target the last attitude-loop step ran on (body to
    /// NED); `None` after a reset or when the last step was a rate-only
    /// one ([`Self::update_rate`] called directly).
    #[must_use]
    pub const fn attitude_setpoint(&self) -> Option<Quat> {
        self.att_sp
    }

    /// The body-rate target the last rate-loop step ran on, rad/s (body
    /// frame): what the attitude loop handed down, or the sticks in rate
    /// mode; zero after a reset (no rate loop ran since).
    #[must_use]
    pub const fn rate_setpoint_rps(&self) -> Vec3 {
        self.rate_sp_rps
    }

    /// The integrator, normalised torque.
    #[must_use]
    pub const fn integrator(&self) -> Vec3 {
        self.integ
    }

    /// The rate-loop gains (P, I, D and the integrator bound); a negative
    /// or non-finite component counts as zero. The attitude gains and the
    /// filter stay as built.
    pub fn set_rate_gains(&mut self, p: Vec3, i: Vec3, d: Vec3) {
        let f = |v: Vec3| {
            let c = |x: f32| if x.is_finite() { x.max(0.0) } else { 0.0 };
            Vec3::new(c(v.x), c(v.y), c(v.z))
        };
        self.gains.rate_p = f(p);
        self.gains.rate_i = f(i);
        self.gains.rate_d = f(d);
    }

    /// Whether the integrator may grow this step: `false` while the vehicle
    /// may be on the ground (landed, or a take-off that has not left it),
    /// where a held attitude error would wind it up against the floor. It
    /// keeps its value while frozen.
    pub const fn set_integrating(&mut self, on: bool) {
        self.integrating = on;
    }

    /// Clears the integrator alone; the filters and the targets are kept,
    /// so P and D carry on without a jump (the integrator held at zero on
    /// the ground, and cleared when the vehicle is landed again).
    pub const fn clear_integrator(&mut self) {
        self.integ = Vec3::ZERO;
    }

    /// The signed torque the mixer left out on the last step (demanded
    /// minus achieved, normalised): the integrator does not grow towards
    /// that side. A non-finite component counts as zero.
    pub fn set_unallocated(&mut self, u: Vec3) {
        let f = |x: f32| if x.is_finite() { x } else { 0.0 };
        self.unallocated = Vec3::new(f(u.x), f(u.y), f(u.z));
    }

    /// Follows the ESC speed replies of this step with the gyro's RPM
    /// notches ([`rpm_notch`](crate::rpm_notch)); call it every step, before the rate loop.
    pub fn update_rpm(
        &mut self,
        t: core_types::Timestamp,
        samples: &[core_types::EscRpmSample],
        cfg: &RpmNotchConfig,
    ) {
        self.rpm_notch.update(t, samples, cfg);
    }

    /// The gyro's RPM notch bank (diagnostics).
    #[must_use]
    pub const fn rpm_notch(&self) -> &RpmNotch {
        &self.rpm_notch
    }

    /// Settles the filters to `gyro_rps` and clears the integrator (at
    /// arming and every step while control is disabled: no jump when it
    /// engages).
    pub fn reset(&mut self, gyro_rps: Vec3) {
        self.gyro_f.reset(gyro_rps);
        self.rpm_notch.reset();
        self.prev_gyro_f = gyro_rps;
        self.accel_f = Vec3::ZERO;
        self.integ = Vec3::ZERO;
        self.rate_sp_rps = Vec3::ZERO;
        self.yaw_tq_f = 0.0;
        self.att_sp = None;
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

    /// One step: normalised torque command (body).
    pub fn update(&mut self, att: Quat, gyro_rps: Vec3, sp: &AttitudeSetpoint) -> Vec3 {
        let w_sp = self.rate_setpoint(att, sp);
        let tau = self.update_rate(gyro_rps, w_sp);
        self.att_sp = Some(sp.att);
        tau
    }

    /// One step with the yaw as a rate only (Betaflight angle mode): roll
    /// and pitch rates come from the attitude error as in [`Self::update`],
    /// the body yaw rate target is the feed-forward alone, so no heading
    /// error ever reaches the yaw torque.
    pub fn update_yaw_rate(&mut self, att: Quat, gyro_rps: Vec3, sp: &AttitudeSetpoint) -> Vec3 {
        let w = self.rate_setpoint(att, sp);
        let w_sp = Vec3::new(
            w.x,
            w.y,
            clamp_sym(sp.yaw_rate_ff_rps, self.gains.rate_max_rps.z),
        );
        let tau = self.update_rate(gyro_rps, w_sp);
        self.att_sp = Some(sp.att);
        tau
    }

    /// The angular-rate PID: `w_sp` is the body angular-rate target. It
    /// needs no attitude (damping with `w_sp = 0` works on the gyro alone).
    pub fn update_rate(&mut self, gyro_rps: Vec3, w_sp: Vec3) -> Vec3 {
        self.att_sp = None;
        #[cfg(feature = "nn")]
        let w_sp = if self.rate_sp_residual_on {
            w_sp + self.rate_sp_residual_rps
        } else {
            w_sp
        };
        self.rate_sp_rps = if w_sp.is_finite() { w_sp } else { Vec3::ZERO };
        let w_f = self.rpm_notch.apply(self.gyro_f.apply(gyro_rps));
        let raw = if self.dt_s > 0.0 {
            (w_f - self.prev_gyro_f) / self.dt_s
        } else {
            Vec3::ZERO
        };
        self.prev_gyro_f = w_f;
        if raw.is_finite() {
            self.accel_f = self.accel_f + (raw - self.accel_f) * self.d_alpha;
        }
        if !self.accel_f.is_finite() {
            self.accel_f = Vec3::ZERO;
        }
        let g = self.gains;
        let e = self.rate_sp_rps - w_f;
        if self.integrating && e.is_finite() {
            let step = |i: f32, ki: f32, e: f32, left: f32, lim: f32| {
                // Not towards a side the mixer could not deliver.
                if (left > 0.0 && e > 0.0) || (left < 0.0 && e < 0.0) {
                    i
                } else {
                    // Less integration for a large error (PX4's factor).
                    let r = e / I_FACTOR_RPS;
                    let f = (1.0 - r * r).max(0.0);
                    clamp_sym(i + f * ki * e * self.dt_s, lim)
                }
            };
            let u = self.unallocated;
            self.integ = Vec3::new(
                step(self.integ.x, g.rate_i.x, e.x, u.x, g.i_max.x),
                step(self.integ.y, g.rate_i.y, e.y, u.y, g.i_max.y),
                step(self.integ.z, g.rate_i.z, e.z, u.z, g.i_max.z),
            );
        }
        let a = self.accel_f;
        let tau = Vec3::new(
            g.rate_p.x * e.x + self.integ.x - g.rate_d.x * a.x,
            g.rate_p.y * e.y + self.integ.y - g.rate_d.y * a.y,
            g.rate_p.z * e.z + self.integ.z - g.rate_d.z * a.z,
        );
        if !tau.is_finite() {
            return Vec3::ZERO;
        }
        // PX4: the yaw torque through a low-pass (rotor acceleration).
        self.yaw_tq_f += (tau.z - self.yaw_tq_f) * self.yaw_alpha;
        if !self.yaw_tq_f.is_finite() {
            self.yaw_tq_f = 0.0;
        }
        Vec3::new(tau.x, tau.y, self.yaw_tq_f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::attitude_from_euler;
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
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.3, 0.0, 0.0),
            yaw_rate_ff_rps: 0.0,
        };
        let w = c.rate_setpoint(Quat::IDENTITY, &sp);
        let _ = c.update(Quat::IDENTITY, Vec3::ZERO, &sp);
        assert_eq!(c.rate_setpoint_rps(), w);
        let _ = c.update_rate(Vec3::ZERO, Vec3::new(1.0, -2.0, 0.5));
        assert_eq!(c.rate_setpoint_rps(), Vec3::new(1.0, -2.0, 0.5));
        let _ = c.update_rate(Vec3::ZERO, Vec3::new(f32::NAN, 0.0, 0.0));
        assert_eq!(c.rate_setpoint_rps(), Vec3::ZERO);
        let _ = c.update_rate(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
        c.reset(Vec3::ZERO);
        assert_eq!(c.rate_setpoint_rps(), Vec3::ZERO);
    }

    #[test]
    fn with_yaw_as_a_rate_a_heading_error_asks_for_no_yaw_torque() {
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.2, 0.0, 0.7),
            yaw_rate_ff_rps: 0.0,
        };
        let mut full = controller();
        let mut rate = controller();
        let a = full.update(Quat::IDENTITY, Vec3::ZERO, &sp);
        let b = rate.update_yaw_rate(Quat::IDENTITY, Vec3::ZERO, &sp);
        assert!(a.z > 1e-3, "{a:?}");
        assert!(b.z.abs() < 1e-6 && b.x > 1e-3, "{b:?}");
        // The stick's rate still turns it, within the yaw rate limit.
        let sp = AttitudeSetpoint {
            yaw_rate_ff_rps: 50.0,
            ..sp
        };
        // The yaw torque reaches it through its low-pass (2 Hz): settled
        // after a few time constants.
        let mut c = controller();
        let mut w = Vec3::ZERO;
        for _ in 0..1000 {
            w = c.update_yaw_rate(Quat::IDENTITY, Vec3::ZERO, &sp);
        }
        let g = AttitudeGains::multirotor_default();
        assert!((w.z - g.rate_p.z * g.rate_max_rps.z).abs() < 1e-4, "{w:?}");
    }

    #[test]
    fn a_frozen_integrator_does_not_grow_against_a_held_error() {
        // 2 degrees of roll error the ground holds: while the vehicle may be
        // on the ground the torque stays the proportional one; released, the
        // integrator grows, and stops at its bound.
        let sp = AttitudeSetpoint {
            att: attitude_from_euler(0.035, 0.0, 0.0),
            yaw_rate_ff_rps: 0.0,
        };
        let g = AttitudeGains::multirotor_default();
        let mut c = controller();
        let first = c.update(Quat::IDENTITY, Vec3::ZERO, &sp);
        let mut t = first;
        for _ in 0..5000 {
            t = c.update(Quat::IDENTITY, Vec3::ZERO, &sp);
        }
        assert!((t.x - first.x).abs() < 1e-6, "{t:?} {first:?}");
        assert!((t.x - g.rate_p.x * g.att_p.x * 0.035).abs() < 1e-4);
        c.set_integrating(true);
        for _ in 0..50_000 {
            let _ = c.update(Quat::IDENTITY, Vec3::ZERO, &sp);
        }
        assert!(
            (c.integrator().x - g.i_max.x).abs() < 1e-6,
            "{:?}",
            c.integrator()
        );
        // Frozen again: kept; a reset clears it.
        c.set_integrating(false);
        let _ = c.update(Quat::IDENTITY, Vec3::ZERO, &sp);
        assert!((c.integrator().x - g.i_max.x).abs() < 1e-6);
        c.reset(Vec3::ZERO);
        assert_eq!(c.integrator(), Vec3::ZERO);
    }

    #[test]
    fn the_integrator_does_not_grow_towards_a_side_the_mixer_could_not_deliver() {
        let mut c = controller();
        c.set_integrating(true);
        c.set_unallocated(Vec3::new(0.1, -0.1, f32::NAN));
        for _ in 0..100 {
            let _ = c.update_rate(Vec3::ZERO, Vec3::new(1.0, -1.0, 0.0));
        }
        assert_eq!(c.integrator(), Vec3::ZERO);
        // The other way it may (it unwinds).
        for _ in 0..100 {
            let _ = c.update_rate(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0));
        }
        assert!(c.integrator().x < 0.0 && c.integrator().y > 0.0);
    }

    #[test]
    fn the_derivative_acts_on_the_gyro_not_on_the_set_point() {
        let mut c = controller();
        let a = c.update_rate(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
        let g = AttitudeGains::multirotor_default();
        assert!((a.x - g.rate_p.x).abs() < 1e-6, "{a:?}");
        // A roll rate growing opposes itself through D.
        let mut d = controller();
        let mut t = Vec3::ZERO;
        for k in 0..100u16 {
            t = d.update_rate(Vec3::new(f32::from(k) * 0.01, 0.0, 0.0), Vec3::ZERO);
        }
        let p_only = -g.rate_p.x * 0.99;
        assert!(t.x < p_only, "{t:?} vs {p_only}");
    }

    #[test]
    fn nan_input_produces_a_finite_torque_and_bad_gains_count_as_zero() {
        let mut c = controller();
        let sp = AttitudeSetpoint {
            att: Quat::IDENTITY,
            yaw_rate_ff_rps: 0.0,
        };
        let tau = c.update(Quat::IDENTITY, Vec3::new(f32::NAN, 0.0, 0.0), &sp);
        assert!(tau.is_finite());
        let mut z = controller();
        z.set_rate_gains(
            Vec3::new(f32::NAN, -1.0, 0.0),
            Vec3::ZERO,
            Vec3::new(f32::INFINITY, 0.0, 0.0),
        );
        assert_eq!(
            z.update_rate(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)),
            Vec3::ZERO
        );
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
        let lim = AttitudeGains::multirotor_default().rate_max_rps.z;
        assert!((w.z - lim).abs() < 1e-4, "{w:?}");
        // The sign-flipped quaternion of the same attitude gives the same result.
        let q = attitude_from_euler(0.0, 0.0, 2.97);
        let sp2 = AttitudeSetpoint {
            att: Quat::new(-q.w, -q.x, -q.y, -q.z),
            yaw_rate_ff_rps: 0.0,
        };
        assert!((c.rate_setpoint(Quat::IDENTITY, &sp2).z - lim).abs() < 1e-4);
    }
}
