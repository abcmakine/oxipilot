// SPDX-License-Identifier: BSD-3-Clause
//! Control: attitude (P) → angular rate (PID) and vertical speed (PI).
//!
//! # The rate loop (ADR-0030)
//!
//! PX4's multicopter rate controller (`mc_rate_control`, its behaviour and
//! default numbers; clean-room log 2026-11-19), in our own code:
//!
//! ```text
//! τ = K · (P ⊙ e + ∫ I ⊙ e dt − D ⊙ dω_f/dt + FF ⊙ ω_sp),   e = ω_sp − ω_f
//! ```
//!
//! `τ` is a **normalised torque**, as PX4's: 1 is the full demand the
//! normalised mixer maps to the actuators (ADR-0030), not newton-metres, so
//! nothing in the loop knows the vehicle's mass, inertia or motors and the
//! gains depend on the vehicle class (PX4 tunes them per airframe). `ω_f`
//! is the gyro through the main low-pass (`GYRO_LPF_HZ`, ADR-0021); the
//! derivative is taken on it, not on the error (a set point step gives no
//! kick), and low-passed again ([`AttitudeGains::d_filter_hz`],
//! `GYRO_DLPF_HZ`, PX4 `IMU_DGYRO_CUTOFF`, default [`D_LPF_HZ`]).
//! Oxipilot has no feed-forward and `K` is 1 (PX4's defaults).
//!
//! The integrator, as PX4's: bounded per axis ([`AttitudeGains::i_max`],
//! PX4 `MC_RR_INT_LIM` 0.3), its gain reduced for large errors (the
//! factor `1 − (e / 400 deg/s)²`, PX4's remedy for the bounce-back after a
//! flip), not grown towards a side the mixer could not deliver on the last
//! step, frozen while the caller says the vehicle may be landed
//! ([`AttitudeController::set_integrating`]: PX4 freezes it while landed or
//! maybe landed), and cleared by a reset (PX4 at disarm).
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_math::QuatExt;
use core_math::filter::LowPass2V3;
use core_types::{Quat, SaturationFlags, Vec3};

pub mod params;
pub mod rpm_notch;
pub use params::{AltitudeParams, ManualParams, PositionParams, RateParams, StabilizeParams};
pub use rpm_notch::{RpmNotch, RpmNotchConfig};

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
    /// notches ([`rpm_notch`]); call it every step, before the rate loop.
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

    /// The proportional gain, (m/s²) per (m/s).
    #[must_use]
    pub const fn kp(&self) -> f32 {
        self.kp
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

/// Horizontal-speed (NED north/east) PI controller; the output is the
/// requested horizontal acceleration. As PX4's velocity controller it has
/// no acceleration limit of its own: the tilt limit (`tilt_from_accel`)
/// bounds it, and its saturation flag stops the integrator (DL122).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HorizontalVelocityController {
    kp: f32,
    ki: f32,
    integ: [f32; 2],
    integ_max: f32,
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
        }
    }

    /// Resets the integrator.
    pub fn reset(&mut self) {
        self.integ = [0.0; 2];
    }

    /// The integrator `[north, east]`, m/s².
    #[must_use]
    pub const fn integrator(&self) -> [f32; 2] {
        self.integ
    }

    /// Requested horizontal acceleration `[north, east]`, m/s², to which the
    /// caller adds its feedforward and applies the tilt limit.
    /// `saturated`: the tilt limit was reached in the previous step; then the
    /// integrator does not grow (no windup), each axis may still shrink
    /// towards zero (an error that unwinds it is taken).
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
        for (i, ei) in self.integ.iter_mut().zip(e) {
            let next = clamp_sym(*i + self.ki * ei * dt_s, self.integ_max);
            if !saturated || next.abs() < i.abs() {
                *i = next;
            }
        }
        [
            self.kp * e[0] + self.integ[0],
            self.kp * e[1] + self.integ[1],
        ]
    }
}

/// Time constant of the brake boost's low-pass, s (PX4's stick
/// acceleration mapping).
const BRAKE_BOOST_TAU_S: f32 = 0.8;

/// The limits of [`StickAccelerationXy::update`], each a parameter.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct StickLimits {
    /// Speed at full stick, m/s (`POS_VEL_MAX`, PX4 `MPC_VEL_MANUAL`).
    pub vel_max_mps: f32,
    /// Acceleration, m/s² (`POS_ACC_HOR`, PX4 `MPC_ACC_HOR`).
    pub accel_mps2: f32,
    /// Jerk, m/s³ (`POS_JERK_MAX`, PX4 `MPC_JERK_MAX`).
    pub jerk_mps3: f32,
    /// The acceleration the tilt limit allows, `g tan(tilt)`, m/s².
    pub accel_tilt_mps2: f32,
}

/// PositionHold's stick shaping, as PX4's acceleration-based Position
/// mode (`MPC_POS_MODE` 4) behaves: the stick asks for an acceleration
/// (`2 accel` at full stick), a drag proportional to the velocity set
/// point makes full stick settle at `vel_max` and brakes when the stick
/// is released (harder then: the drag is boosted up to `max(2, √vel_max)`
/// through a 0.8 s low-pass, and below 1 m/s grows as a square root so
/// the set point reaches zero), the acceleration changes at most at
/// `jerk` and stays inside the tilt limit, and the velocity set point is
/// its integral. When the velocity set point is zero the caller holds the
/// position where the vehicle is (no pull back to where the stick was let
/// go). Our own code from PX4's behaviour (clean-room log 2026-11-25).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct StickAccelerationXy {
    vel: [f32; 2],
    acc: [f32; 2],
    slew: [f32; 2],
    boost: f32,
}

impl Default for StickAccelerationXy {
    fn default() -> Self {
        Self::new()
    }
}

impl StickAccelerationXy {
    /// At rest.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            vel: [0.0; 2],
            acc: [0.0; 2],
            slew: [0.0; 2],
            boost: 1.0,
        }
    }

    /// Starts from a velocity set point (the one the loop was flying) with
    /// no acceleration.
    pub fn reset(&mut self, vel_ne: [f32; 2]) {
        let ok = vel_ne[0].is_finite() && vel_ne[1].is_finite();
        *self = Self {
            vel: if ok { vel_ne } else { [0.0; 2] },
            ..Self::new()
        };
    }

    /// Applies a limit found outside (the fence's) to the velocity set
    /// point: the set point becomes `vel_ne`, and the acceleration loses its
    /// component along the cut (it pushed into the limit), as PX4's
    /// collision prevention constrains the stick's acceleration. A limit
    /// that cut nothing changes nothing.
    pub fn limit_velocity(&mut self, vel_ne: [f32; 2]) {
        if !(vel_ne[0].is_finite() && vel_ne[1].is_finite()) {
            return;
        }
        let cut = [self.vel[0] - vel_ne[0], self.vel[1] - vel_ne[1]];
        let n = norm2(cut);
        if n > 0.0 {
            let u = [cut[0] / n, cut[1] / n];
            for a in [&mut self.acc, &mut self.slew] {
                let c = a[0] * u[0] + a[1] * u[1];
                if c > 0.0 {
                    a[0] -= c * u[0];
                    a[1] -= c * u[1];
                }
            }
        }
        self.vel = vel_ne;
    }

    /// The velocity set point `[north, east]`, m/s.
    #[must_use]
    pub const fn velocity(&self) -> [f32; 2] {
        self.vel
    }

    /// The acceleration set point `[north, east]`, m/s² (the velocity
    /// loop's feedforward).
    #[must_use]
    pub const fn acceleration(&self) -> [f32; 2] {
        self.acc
    }

    /// Whether the velocity set point is not zero (the position is not held).
    #[must_use]
    pub fn moving(&self) -> bool {
        self.vel[0] != 0.0 || self.vel[1] != 0.0
    }

    /// One step: `stick_ne` is the stick in the world frame (north, east;
    /// length at most 1, zero when centred). Limits that are not positive
    /// numbers stop the vehicle (set points zero).
    pub fn update(&mut self, stick_ne: [f32; 2], lim: &StickLimits, dt_s: f32) {
        let usable = lim.vel_max_mps > 0.0
            && lim.accel_mps2 > 0.0
            && lim.jerk_mps3 > 0.0
            && lim.accel_tilt_mps2 > 0.0
            && dt_s > 0.0
            && dt_s.is_finite()
            && lim.vel_max_mps.is_finite()
            && stick_ne[0].is_finite()
            && stick_ne[1].is_finite();
        if !usable {
            *self = Self::new();
            return;
        }
        let mut stick = stick_ne;
        let n = norm2(stick);
        if n > 1.0 {
            stick = [stick[0] / n, stick[1] / n];
        }
        let centred = stick[0] == 0.0 && stick[1] == 0.0;
        let scale = 2.0 * lim.accel_mps2;
        let mut acc = [stick[0] * scale, stick[1] * scale];
        // Drag: settles full stick at vel_max; boosted to brake on release.
        let target = if centred {
            libm::sqrtf(lim.vel_max_mps).max(2.0)
        } else {
            1.0
        };
        self.boost += (target - self.boost) * dt_s / (dt_s + BRAKE_BOOST_TAU_S);
        let speed = norm2(self.vel);
        let sqrt_speed = if speed < 1.0 {
            libm::sqrtf(speed)
        } else {
            speed
        };
        let brake = (self.boost - 1.0).clamp(0.0, 1.0);
        let k = scale / lim.vel_max_mps * self.boost;
        let mut drag = [0.0f32; 2];
        for (i, d) in drag.iter_mut().enumerate() {
            let unit = if speed > 0.0 {
                self.vel[i] / speed
            } else {
                0.0
            };
            *d = k * (brake * unit * sqrt_speed + (1.0 - brake) * self.vel[i]);
        }
        // The drag never reverses the set point (no chatter around zero).
        let sign_flip = (0..2).any(|i| sign(self.acc[i]) != sign(acc[i]));
        let d = norm2(drag) * dt_s;
        if (centred || sign_flip) && speed < d {
            drag = [0.0; 2];
            self.vel = [0.0; 2];
        }
        acc = [acc[0] - drag[0], acc[1] - drag[1]];
        // Jerk: the change of the acceleration, shared out along its direction.
        let step = [acc[0] - self.slew[0], acc[1] - self.slew[1]];
        let sn = norm2(step);
        for (i, sl) in self.slew.iter_mut().enumerate() {
            let share = if sn > 0.0 { (step[i] / sn).abs() } else { 0.0 };
            let rate = share * lim.jerk_mps3 * dt_s;
            *sl += (acc[i] - *sl).clamp(-rate, rate);
            acc[i] = *sl;
        }
        // Tilt.
        let an = norm2(acc);
        if an > lim.accel_tilt_mps2 {
            let r = lim.accel_tilt_mps2 / an;
            acc = [acc[0] * r, acc[1] * r];
        }
        self.vel = [self.vel[0] + acc[0] * dt_s, self.vel[1] + acc[1] * dt_s];
        self.acc = acc;
        if !(self.vel[0].is_finite() && self.vel[1].is_finite()) {
            *self = Self::new();
        }
    }
}

fn norm2(v: [f32; 2]) -> f32 {
    libm::sqrtf(v[0] * v[0] + v[1] * v[1])
}

fn sign(v: f32) -> i8 {
    if v > 0.0 {
        1
    } else if v < 0.0 {
        -1
    } else {
        0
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

/// Collective thrust whose vertical component is `vertical` (tilt limited at 45°;
/// a negative request is pulled to zero). Same unit in and out: newtons,
/// or the normalised collective `core-autopilot` passes.
#[must_use]
pub fn tilt_compensate(vertical: f32, att: Quat) -> f32 {
    // In NED, the world z component of the body -z (thrust direction) vector: -1 when level.
    let up_body_z = att.rotate(Vec3::new(0.0, 0.0, -1.0)).z;
    let cos_tilt = (-up_body_z).max(core::f32::consts::FRAC_1_SQRT_2);
    let t = vertical / cos_tilt;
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
    fn horizontal_speed_integrator_does_not_grow_in_saturation() {
        let mut v = HorizontalVelocityController::multirotor_default();
        for _ in 0..1000 {
            let _ = v.update([10.0, 0.0], [0.0, 0.0], 1e-3, true);
        }
        assert_eq!(v.integ, [0.0; 2]);
        // No limit of its own: the tilt limit bounds it.
        let a = v.update([10.0, 0.0], [0.0, 0.0], 1e-3, false);
        assert!(a[0] > 19.9, "{a:?}");
        assert_eq!(v.update([f32::NAN, 0.0], [0.0, 0.0], 1e-3, false), [0.0; 2]);
    }

    #[test]
    fn a_saturated_horizontal_integrator_unwinds_but_does_not_grow() {
        let mut v = HorizontalVelocityController::multirotor_default();
        for _ in 0..1000 {
            let _ = v.update([2.0, -2.0], [0.0, 0.0], 1e-3, false);
        }
        let wound = v.integ;
        assert!(wound[0] > 1.0 && wound[1] < -1.0, "{wound:?}");
        // Saturated: north's error now unwinds it and is taken; east's
        // error still winds it further and is not.
        let _ = v.update([-1.0, -3.0], [0.0, 0.0], 0.1, true);
        assert!(v.integ[0] < wound[0], "{:?}", v.integ);
        assert!((v.integ[1] - wound[1]).abs() < 1e-6, "{:?}", v.integ);
    }

    /// PX4's defaults, 45 degrees of tilt.
    const LIM: StickLimits = StickLimits {
        vel_max_mps: 10.0,
        accel_mps2: 3.0,
        jerk_mps3: 8.0,
        accel_tilt_mps2: 9.806_65,
    };

    #[test]
    fn full_stick_settles_at_the_maximum_speed() {
        let mut s = StickAccelerationXy::new();
        for _ in 0..20_000 {
            s.update([1.0, 0.0], &LIM, 1e-3);
        }
        assert!((s.velocity()[0] - 10.0).abs() < 0.05, "{:?}", s.velocity());
        assert!(s.velocity()[1].abs() < 1e-6);
    }

    #[test]
    fn released_it_brakes_to_exactly_zero_within_jerk_and_tilt() {
        let mut s = StickAccelerationXy::new();
        for _ in 0..20_000 {
            s.update([1.0, 0.0], &LIM, 1e-3);
        }
        let mut prev = s.acceleration();
        let mut stopped_ms = None;
        for k in 0..10_000 {
            s.update([0.0, 0.0], &LIM, 1e-3);
            let a = s.acceleration();
            // Jerk at most 8 m/s^3, acceleration inside the tilt limit.
            assert!((a[0] - prev[0]).abs() <= 8.0e-3 + 1e-5, "jerk at {k}");
            assert!(norm2(a) <= LIM.accel_tilt_mps2 + 1e-4);
            assert!(s.velocity()[0] >= 0.0, "never reverses");
            prev = a;
            if !s.moving() && stopped_ms.is_none() {
                stopped_ms = Some(k);
            }
        }
        let t = stopped_ms.expect("never stopped");
        assert!(t < 4000, "stopped after {t} ms");
    }

    #[test]
    fn a_limit_takes_the_push_into_it_out_of_the_acceleration() {
        let mut s = StickAccelerationXy::new();
        for _ in 0..1000 {
            s.update([1.0, 1.0], &LIM, 1e-3);
        }
        assert!(s.acceleration()[0] > 1.0);
        // North capped at 1 m/s: no northward push left, east kept.
        let east = s.acceleration()[1];
        s.limit_velocity([1.0, s.velocity()[1]]);
        assert_eq!(s.velocity()[0], 1.0);
        assert!(s.acceleration()[0].abs() < 1e-6, "{:?}", s.acceleration());
        assert!((s.acceleration()[1] - east).abs() < 1e-6);
    }

    #[test]
    fn nonsense_limits_or_sticks_stop_and_do_not_panic() {
        let mut s = StickAccelerationXy::new();
        s.reset([3.0, 0.0]);
        s.update([f32::NAN, 0.0], &LIM, 1e-3);
        assert!(!s.moving());
        s.reset([3.0, 0.0]);
        let bad = StickLimits {
            vel_max_mps: 0.0,
            ..LIM
        };
        s.update([1.0, 0.0], &bad, 1e-3);
        assert!(!s.moving());
        s.reset([f32::INFINITY, 0.0]);
        assert!(!s.moving());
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
