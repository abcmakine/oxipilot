// SPDX-License-Identifier: BSD-3-Clause
//! What the estimator knows on the ground without GNSS: a vehicle at rest
//! does not move or turn and feels gravity, a vehicle moved by hand on the
//! bench stays about where it was; and when the biases may be learned.
//!
//! The bench case (Cube Orange, 2026-12-01, CO16): turned hard by hand
//! for 70 s without GNSS, the estimate learned an accelerometer bias of
//! about 2 m/s² (12 degrees of tilt) and a velocity of 10 m/s; at rest
//! the zero-velocity update was refused by the innovation gate, the
//! velocity grew to 108 m/s and the filter restarted; the yaw gyro bias
//! stayed 1.6 deg/s wrong, which nothing observes without a compass.
//!
//! The ideas are PX4 EKF2's: the zero velocity and zero gyro rate updates
//! at rest are fused without a gate (`ZeroVelocityUpdate`,
//! `ZeroGyroUpdate`); the fake position is held at 0.5 m on the ground
//! and, when it keeps failing, the position and velocity are reset to it
//! (`controlFakePosFusion`, `resetFakePosFusion`); the accelerometer bias
//! is limited (`EKF2_ABL_LIM`, 0.4 m/s²) and not learned during a hard
//! manoeuvre (`EKF2_ABL_GYRLIM` 3 rad/s, `EKF2_ABL_ACCLIM` 25 m/s², a
//! decaying envelope of `EKF2_ABL_TAU` 0.5 s) or, on the fake position,
//! on an axis that is not near vertical (`updateIMUBiasInhibit`).

use crate::nav::{IBA, IBG, IV, N};
use crate::{Estimator, pos_row, vel_row};
use core_math::{QuatExt, Vec3Ext};
use core_types::{Quat, Timestamp, Vec3};

/// The accelerometer bias is held within this, m/s², per axis (PX4
/// `EKF2_ABL_LIM`). It was 2.0: a bias that large stands for 12 degrees
/// of tilt at rest, and the hand turning on the bench filled it.
pub const ACCEL_BIAS_LIMIT_MPS2: f32 = 0.4;
/// The gyro bias is held within this, rad/s, per axis.
pub const GYRO_BIAS_LIMIT_RPS: f32 = 0.2;
/// No accelerometer bias is learned while the rate envelope is above
/// this, rad/s (PX4 `EKF2_ABL_GYRLIM`).
pub const BIAS_LEARN_RATE_MAX_RPS: f32 = 3.0;
/// ... or the specific force envelope above this, m/s² (PX4
/// `EKF2_ABL_ACCLIM`).
pub const BIAS_LEARN_ACCEL_MAX_MPS2: f32 = 25.0;
/// Time constant of the two envelopes' decay, s (PX4 `EKF2_ABL_TAU`).
const ENVELOPE_TAU_S: f32 = 0.5;
/// Noise (1σ) of the fixed position on the ground while the vehicle is
/// moved without GNSS, m (PX4: 0.5 m when not in the air).
pub const GROUND_NO_AID_POS_NOISE_M: f32 = 0.5;
/// A fixed wing estimated faster than this over the ground, m/s, is
/// moving: its fixed position without aiding follows it
/// ([`Estimator::fuse_fixed_position`]). PX4's `LNDFW_VEL_XY_MAX` default,
/// the speed under which its fixed-wing land detector may call a plane
/// still.
pub const FIXED_WING_MOVING_MPS: f32 = 5.0;
/// The gyro is averaged over this long at rest for one zero rate update,
/// s (PX4 `ZeroGyroUpdate`: 0.2 s).
const ZERO_RATE_WINDOW_S: f32 = 0.2;
/// Noise (1σ) of one zero rate update, rad/s: the mean of 0.2 s of a
/// MEMS gyro and what a vehicle at rest may still turn (a hand on the
/// bench, a fan).
const ZERO_RATE_NOISE_RPS: f32 = 0.002;
/// At rest, a tilt further than this from the accelerometer's down is
/// reset to it, rad (3 degrees: beyond the 2.3 degrees a bias at
/// [`ACCEL_BIAS_LIMIT_MPS2`] can stand for).
pub const TILT_RESET_RAD: f32 = 0.052;
/// The tilt's uncertainty after such a reset, rad (1σ, each axis).
const TILT_RESET_SD_RAD: f32 = 0.02;
/// A body axis within 15 degrees of the vertical keeps its accelerometer
/// bias observable on the fixed position (PX4: cos 15° = 0.966).
const VERTICAL_AXIS_COS: f32 = 0.966;

/// The accelerometer and gyro envelopes and the zero rate sum.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct RestState {
    rate_env_rps: f32,
    accel_env_mps2: f32,
    /// Gyro integral at rest since the last zero rate update, rad, and
    /// its length, s.
    rate_sum: Vec3,
    /// Specific force integral over the same window, m/s.
    accel_sum: Vec3,
    rate_dt: f32,
    /// No accelerometer bias learning on this body axis this step.
    pub(crate) ba_inhibit: [bool; 3],
    /// No gyro bias learning this step (a hard manoeuvre).
    pub(crate) bg_inhibit: bool,
}

impl RestState {
    pub(crate) const EMPTY: Self = Self {
        rate_env_rps: 0.0,
        accel_env_mps2: 0.0,
        rate_sum: Vec3::ZERO,
        accel_sum: Vec3::ZERO,
        rate_dt: 0.0,
        ba_inhibit: [false; 3],
        bg_inhibit: false,
    };
}

impl Estimator {
    /// One IMU sample: the envelopes of the bias-corrected rate and
    /// specific force, and the gyro sum while at rest on the ground.
    pub(crate) fn rest_on_imu(&mut self, t: Timestamp, gyro_rps: Vec3, accel_mps2: Vec3, dt: f32) {
        let resting = self.ground_hint && self.at_rest(t);
        let r = &mut self.rest;
        let beta = 1.0 - (dt / ENVELOPE_TAU_S).clamp(0.0, 1.0);
        let w = (gyro_rps - self.nav.bg).norm();
        let a = (accel_mps2 - self.nav.ba).norm();
        r.rate_env_rps = if w.is_finite() {
            w.max(beta * r.rate_env_rps)
        } else {
            f32::MAX
        };
        r.accel_env_mps2 = if a.is_finite() {
            a.max(beta * r.accel_env_mps2)
        } else {
            f32::MAX
        };
        if resting && gyro_rps.is_finite() && accel_mps2.is_finite() {
            r.rate_sum += gyro_rps * dt;
            r.accel_sum += accel_mps2 * dt;
            r.rate_dt += dt;
        } else {
            r.rate_sum = Vec3::ZERO;
            r.accel_sum = Vec3::ZERO;
            r.rate_dt = 0.0;
        }
    }

    /// Which accelerometer bias axes may learn this step: none during a
    /// hard manoeuvre; on the ground, moving and without GNSS (the fixed
    /// position is all there is), only an axis near the vertical.
    pub(crate) fn update_bias_inhibit(&mut self, t: Timestamp) {
        let r = &self.rest;
        let hard = r.rate_env_rps > BIAS_LEARN_RATE_MAX_RPS
            || r.accel_env_mps2 > BIAS_LEARN_ACCEL_MAX_MPS2;
        let on_fixed_pos = self.ground_hint && !self.at_rest(t) && !self.horizontal_aided(t);
        let q = self.nav.q;
        let axes = [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        for (inhibit, axis) in self.rest.ba_inhibit.iter_mut().zip(axes) {
            let vertical = q.rotate(axis).z.abs() > VERTICAL_AXIS_COS;
            *inhibit = hard || (on_fixed_pos && !vertical);
        }
        // Not PX4 (its gyro bias inhibit is a placeholder): a hard turn's
        // scale error, read as a bias, put 4.6 deg/s into it in the hand
        // turning test, past the still test's 2.9: the vehicle at rest
        // never counted as still again.
        self.rest.bg_inhibit = hard;
    }

    /// At rest on the ground: zero velocity and, every 0.2 s, the mean
    /// gyro as the gyro bias. Neither has a gate (PX4 fuses both
    /// directly): the vehicle is known not to move. A velocity the gate
    /// would refuse is not fused through the attitude and the biases (it
    /// would shove them as far as it is wrong): it is reset to zero.
    pub(crate) fn fuse_at_rest(&mut self) {
        let window = (self.rest.rate_dt >= ZERO_RATE_WINDOW_S).then(|| {
            let inv = 1.0 / self.rest.rate_dt;
            let m = (self.rest.rate_sum * inv, self.rest.accel_sum * inv);
            self.rest.rate_sum = Vec3::ZERO;
            self.rest.accel_sum = Vec3::ZERO;
            self.rest.rate_dt = 0.0;
            m
        });
        if let Some((_, accel)) = window {
            self.tilt_to_gravity(accel);
        }
        let sd = self.cfg.zupt_vel_noise_mps;
        let gate = self.cfg.gate_sigma;
        let prior = self.nav;
        let refused = (0..3).any(|i| {
            let h = vel_row(&prior, i);
            let s = self.cov.quadratic_form(&h) + sd * sd;
            let r = prior.v.to_array()[i];
            let fits = r.is_finite() && s.is_finite() && r * r <= gate * gate * s;
            !fits
        });
        if refused {
            self.reset_velocity_to_zero(sd);
        }
        let prior = self.nav;
        let mut dx = [0.0; N];
        for i in 0..3 {
            let r = prior.v.to_array()[i];
            let _ = self.fuse_scalar_ungated(&vel_row(&prior, i), r, sd * sd, &mut dx);
        }
        if let Some((mean, _)) = window {
            let bg = prior.bg.to_array();
            let m = mean.to_array();
            for i in 0..3 {
                let mut h = [0.0; N];
                h[IBG + i] = 1.0;
                let var = ZERO_RATE_NOISE_RPS * ZERO_RATE_NOISE_RPS;
                let _ = self.fuse_scalar_ungated(&h, bg[i] - m[i], var, &mut dx);
            }
        }
        self.apply(&dx);
    }

    /// The fixed horizontal position without GNSS. On the ground it is
    /// held at [`GROUND_NO_AID_POS_NOISE_M`]; refused there, the vehicle
    /// is taken to be where it was and still (PX4 `resetFakePosFusion`).
    /// In the air it is loose and a refused one moves the reference to
    /// where the vehicle is.
    ///
    /// A fixed wing in the air and moving (faster than
    /// [`FIXED_WING_MOVING_MPS`]) is never where it was: its reference is
    /// where the vehicle is now, so the measurement only bounds the
    /// position's (and, through it, the velocity's) variance and moves no
    /// state. Fused against the last position it took the velocity off
    /// a plane flying at 15 m/s and the tilt with it, and the trainer flew
    /// into the ground in Stabilize (DL-new). Slower, it is held where it
    /// was as any vehicle: a plane landed without a position never counts
    /// as landed (`plane/landed.rs`), and on the ground with nothing to
    /// hold it its velocity walked to 23 m/s and the filter diverged.
    pub(crate) fn fuse_fixed_position(&mut self) {
        let prior = self.nav;
        let mut dx = [0.0; N];
        let ground = self.ground_hint;
        let speed2 = prior.v.x * prior.v.x + prior.v.y * prior.v.y;
        if self.cfg.fixed_wing && !ground && speed2 > FIXED_WING_MOVING_MPS * FIXED_WING_MOVING_MPS
        {
            self.no_aid_ref = Some(prior.p);
        }
        let reference = *self.no_aid_ref.get_or_insert(prior.p);
        let sd = if ground {
            GROUND_NO_AID_POS_NOISE_M
        } else {
            self.cfg.no_aid_pos_noise_m
        };
        let rp = prior.p - reference;
        let mut ok = true;
        for i in 0..2 {
            ok &= self.fuse_scalar(&pos_row(&prior, i), rp.to_array()[i], sd * sd, &mut dx);
        }
        self.apply(&dx);
        if ok {
            return;
        }
        if ground {
            self.nav.p.x = reference.x;
            self.nav.p.y = reference.y;
            self.reset_velocity_to_zero(self.cfg.zupt_vel_noise_mps);
            self.cut_horizontal_position(sd);
        } else {
            self.no_aid_ref = Some(self.nav.p);
        }
    }

    /// At rest the specific force is gravity: a tilt further than
    /// [`TILT_RESET_RAD`] from the accelerometer's down (the mean of the
    /// window, less the bias) is turned onto it, the smallest rotation,
    /// with the tilt's uncertainty [`TILT_RESET_SD_RAD`] and no relation to
    /// the other states. A tilt the hand turning left wrong is otherwise
    /// corrected only through the velocity, at the pace of the gyro noise
    /// (Cube Orange, 2026-12-01: 13 degrees took 50 s, and went into the
    /// accelerometer bias meanwhile).
    fn tilt_to_gravity(&mut self, accel_mps2: Vec3) {
        let f = accel_mps2 - self.nav.ba;
        let n = f.norm();
        if !(n > 0.5 * self.cfg.gravity_mps2 && n < 1.5 * self.cfg.gravity_mps2) {
            return;
        }
        // Down in the body: measured (opposite to the specific force) and
        // estimated.
        let measured = f * (-1.0 / n);
        let estimated = self.nav.q.rotate_inv(Vec3::new(0.0, 0.0, 1.0));
        let c = measured.dot(estimated).clamp(-1.0, 1.0);
        let angle = libm::acosf(c);
        if angle.is_nan() || angle <= TILT_RESET_RAD {
            return;
        }
        // The body rotation taking the measured down onto the estimated
        // one: then the new attitude sees down where the accelerometer
        // does.
        let axis = measured.cross(estimated);
        let s = axis.norm();
        if s.is_nan() || s <= 1e-6 {
            return;
        }
        let turn = Quat::from_rotvec(axis * (angle / s));
        self.flush_cov();
        self.nav.q = self.nav.q.compose(turn).normalize();
        self.cut_states(crate::nav::IR, 2, TILT_RESET_SD_RAD * TILT_RESET_SD_RAD);
    }

    /// The velocity is set to zero with an uncertainty of `sd` per axis
    /// and no relation to the other states.
    fn reset_velocity_to_zero(&mut self, sd: f32) {
        self.flush_cov();
        self.nav.v = Vec3::ZERO;
        self.cut_states(IV, 3, sd * sd);
    }

    fn cut_horizontal_position(&mut self, sd: f32) {
        self.cut_states(crate::nav::IP, 2, sd * sd);
    }

    /// States `from..from + n` lose every relation to the others and get
    /// the variance `var`.
    fn cut_states(&mut self, from: usize, n: usize, var: f32) {
        for i in from..from + n {
            for j in 0..N {
                let _ = self.cov.set(i, j, 0.0);
                let _ = self.cov.set(j, i, 0.0);
            }
            let _ = self.cov.set(i, i, var);
        }
    }

    /// The bias gains this step's inhibit removes.
    pub(crate) fn mask_bias_gain(&self, k: &mut [f32; N]) {
        if self.rest.bg_inhibit {
            for x in k.iter_mut().skip(IBG).take(3) {
                *x = 0.0;
            }
        }
        for (i, &inhibit) in self.rest.ba_inhibit.iter().enumerate() {
            if inhibit && let Some(x) = k.get_mut(IBA + i) {
                *x = 0.0;
            }
        }
    }
}
