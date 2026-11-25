// SPDX-License-Identifier: BSD-3-Clause
//! The output predictor (ADR-0041 part 2, "Fusion time horizon and
//! output predictor"; part 6, the current half): the state at the current
//! time, carried from the delayed horizon on every IMU sample and pulled
//! towards the delayed solution.
//!
//! As EKF2 does it (read 2026-11-24):
//!
//! - **every IMU sample** ([`OutputPredictor::update`]): the sample's
//!   increments less the bias states, plus the attitude correction held in
//!   the NED frame (rotated into the body frame), rotate the attitude;
//!   velocity takes the rotated delta velocity plus gravity, position the
//!   trapezoidal integral of velocity. The sample period is averaged with
//!   `0.8 / 0.2` (starting at 5 ms, each sample constrained to
//!   0.1..30 ms);
//! - **every filter period** ([`OutputPredictor::push_period`]): the
//!   output is stored, with its time, in the history ring; an entry
//!   stands for the same instant as the IMU queue entry pushed with it;
//! - **every correction** ([`OutputPredictor::correct`]), with the
//!   delayed state of a horizon time: the history entry of that time is
//!   compared with it. Attitude: the error `2 imag(q_state q_out^-1)`
//!   (canonical), times `0.5 dt_avg / delay`, is the correction applied on
//!   each following sample (`delay` is current time less horizon, at least
//!   `dt_avg`). Velocity and position: gains `dt_c / clamp(tau, dt_c, 10)`
//!   with `TAU_VEL`, `TAU_POS`, plus a tenth of the gain squared times the
//!   running sum of the errors; the correction is added to every history
//!   entry and to the current output. `dt_c` is the correction interval
//!   averaged with `0.8 / 0.2` (starting at 10 ms). The three errors are
//!   EKF2's `output_tracking_error`;
//! - **alignment** and **resets** shift the history and the current
//!   output by the same delta, so that the output follows a reset at once.
//!
//! Not carried over: EKF2's separate vertical-derivative filter (its
//! `z_deriv` output), the unaided yaw and the IMU offset velocity; no
//! consumer reads them yet.

use super::buffer::{BUFFER_LEN, Ring, Stamped};
use super::covariance::GRAVITY_MPS2;
use super::imu::ImuInput;
use core_math::{QuatExt, Vec3Ext};
use core_types::{Quat, Vec3};

/// One entry of the output history: the predicted state at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputSample {
    /// Time, us.
    pub t_us: u64,
    /// Attitude, body to NED.
    pub q: Quat,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: Vec3,
    /// Position, local NED, m.
    pub pos_ned_m: Vec3,
}

impl OutputSample {
    /// At rest, level, at the origin, at time zero.
    pub const ZERO: Self = Self {
        t_us: 0,
        q: Quat::IDENTITY,
        vel_ned_mps: Vec3::ZERO,
        pos_ned_m: Vec3::ZERO,
    };
}

impl Stamped for OutputSample {
    fn t_us(&self) -> u64 {
        self.t_us
    }
}

/// The delayed state a correction carries to the output predictor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DelayedState {
    /// Horizon time, us.
    pub t_us: u64,
    /// Attitude, body to NED.
    pub q: Quat,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: Vec3,
    /// Position, local NED, m.
    pub pos_ned_m: Vec3,
    /// Gyro bias, body, rad/s.
    pub gyro_bias_rps: Vec3,
    /// Accelerometer bias, body, m/s^2.
    pub accel_bias_mps2: Vec3,
}

impl DelayedState {
    /// Zero state at time zero.
    pub const ZERO: Self = Self {
        t_us: 0,
        q: Quat::IDENTITY,
        vel_ned_mps: Vec3::ZERO,
        pos_ned_m: Vec3::ZERO,
        gyro_bias_rps: Vec3::ZERO,
        accel_bias_mps2: Vec3::ZERO,
    };
}

/// The output predictor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputPredictor {
    /// History of the output, one entry per filter period, back past the
    /// fusion horizon.
    pub ring: Ring<OutputSample, BUFFER_LEN>,
    /// The output at the current time.
    pub current: OutputSample,
    /// Attitude correction per sample, NED frame, rad.
    pub delta_angle_corr_ned_rad: Vec3,
    /// Running sum of the velocity errors, m/s.
    pub vel_err_sum_mps: Vec3,
    /// Running sum of the position errors, m.
    pub pos_err_sum_m: Vec3,
    /// EKF2's `output_tracking_error`: attitude (rad), velocity (m/s),
    /// position (m).
    pub tracking_error: [f32; 3],
    /// Gyro bias of the last correction, rad/s.
    pub gyro_bias_rps: Vec3,
    /// Accelerometer bias of the last correction, m/s^2.
    pub accel_bias_mps2: Vec3,
    /// Average IMU sample period, s.
    pub dt_update_avg_s: f32,
    /// Average interval between corrections, s.
    pub dt_correct_avg_s: f32,
    /// Time of the last sample, us (0: none).
    time_last_update_us: u64,
    /// Horizon time of the last correction, us (0: none).
    time_last_correct_us: u64,
}

impl OutputPredictor {
    /// Empty, EKF2's starting averages.
    pub const EMPTY: Self = Self {
        ring: Ring::new(OutputSample::ZERO, BUFFER_LEN),
        current: OutputSample::ZERO,
        delta_angle_corr_ned_rad: Vec3::ZERO,
        vel_err_sum_mps: Vec3::ZERO,
        pos_err_sum_m: Vec3::ZERO,
        tracking_error: [0.0; 3],
        gyro_bias_rps: Vec3::ZERO,
        accel_bias_mps2: Vec3::ZERO,
        dt_update_avg_s: 0.005,
        dt_correct_avg_s: 0.010,
        time_last_update_us: 0,
        time_last_correct_us: 0,
    };

    /// One IMU sample.
    #[allow(clippy::cast_precision_loss, reason = "sample intervals are small")]
    pub fn update(&mut self, s: &ImuInput) {
        if self.time_last_update_us != 0 && s.t_us > self.time_last_update_us {
            let dt = ((s.t_us - self.time_last_update_us) as f32 * 1e-6).clamp(1e-4, 0.03);
            self.dt_update_avg_s = 0.8 * self.dt_update_avg_s + 0.2 * dt;
        }
        self.time_last_update_us = s.t_us;
        let o = &mut self.current;
        let corr_body = o.q.rotate_inv(self.delta_angle_corr_ned_rad);
        let dang = s.delta_angle_rad() - self.gyro_bias_rps * s.dt_s + corr_body;
        let dvel = s.delta_vel_mps() - self.accel_bias_mps2 * s.dt_s;
        o.q = o.q.compose(Quat::from_rotvec(dang)).normalize();
        let mut dv_ned = o.q.rotate(dvel);
        dv_ned.z += GRAVITY_MPS2 * s.dt_s;
        let v_last = o.vel_ned_mps;
        o.vel_ned_mps += dv_ned;
        o.pos_ned_m += (o.vel_ned_mps + v_last) * (0.5 * s.dt_s);
        o.t_us = s.t_us;
    }

    /// Stores the current output in the history (end of a filter period).
    pub fn push_period(&mut self) {
        self.ring.push(self.current);
    }

    /// The history entry of time `t_us`, or the oldest one.
    fn horizon_entry(&self, t_us: u64) -> Option<usize> {
        let mut found = None;
        for k in 0..self.ring.len() {
            if self.ring.get(k).is_some_and(|e| e.t_us == t_us) {
                found = Some(k);
            }
        }
        found.or(if self.ring.is_empty() { None } else { Some(0) })
    }

    fn for_all(&mut self, mut f: impl FnMut(&mut OutputSample)) {
        self.ring.for_each_mut(&mut f);
        f(&mut self.current);
    }

    /// EKF2's alignment: the history and the output are moved so that the
    /// entry at the horizon equals the delayed state.
    pub fn align(&mut self, x: &DelayedState) {
        let o = self
            .horizon_entry(x.t_us)
            .and_then(|k| self.ring.get(k).copied())
            .unwrap_or(self.current);
        let q_delta = x.q.compose(o.q.conjugate()).normalize();
        let dv = x.vel_ned_mps - o.vel_ned_mps;
        let dp = x.pos_ned_m - o.pos_ned_m;
        self.for_all(|e| {
            e.q = q_delta.compose(e.q).normalize();
            e.vel_ned_mps += dv;
            e.pos_ned_m += dp;
        });
        self.delta_angle_corr_ned_rad = q_delta.rotate(self.delta_angle_corr_ned_rad);
        self.gyro_bias_rps = x.gyro_bias_rps;
        self.accel_bias_mps2 = x.accel_bias_mps2;
    }

    /// A vertical velocity reset of the delayed state by `delta_mps`.
    pub fn reset_vel_d(&mut self, delta_mps: f32) {
        self.for_all(|e| e.vel_ned_mps.z += delta_mps);
    }

    /// A height reset of the delayed state: the down position moved by
    /// `delta_m`.
    pub fn reset_pos_d(&mut self, delta_m: f32) {
        self.for_all(|e| e.pos_ned_m.z += delta_m);
    }

    /// A horizontal velocity reset by `delta_mps` (north, east).
    pub fn reset_vel_ne(&mut self, delta_mps: [f32; 2]) {
        self.for_all(|e| {
            e.vel_ned_mps.x += delta_mps[0];
            e.vel_ned_mps.y += delta_mps[1];
        });
    }

    /// A horizontal position reset by `delta_m` (north, east).
    pub fn reset_pos_ne(&mut self, delta_m: [f32; 2]) {
        self.for_all(|e| {
            e.pos_ned_m.x += delta_m[0];
            e.pos_ned_m.y += delta_m[1];
        });
    }

    /// An attitude reset by the NED-frame rotation `q_change` (EKF2's
    /// `resetQuaternion`): the history, the output and the attitude
    /// correction turn with it.
    pub fn reset_quat(&mut self, q_change: Quat) {
        self.for_all(|e| e.q = q_change.compose(e.q).normalize());
        self.delta_angle_corr_ned_rad = q_change.rotate(self.delta_angle_corr_ned_rad);
    }

    /// EKF2's correction with the delayed state `x`.
    #[allow(clippy::cast_precision_loss, reason = "time differences are small")]
    pub fn correct(&mut self, x: &DelayedState, tau_vel_s: f32, tau_pos_s: f32) {
        if self.time_last_correct_us != 0 && x.t_us > self.time_last_correct_us {
            let dt = ((x.t_us - self.time_last_correct_us) as f32 * 1e-6).clamp(1e-4, 0.03);
            self.dt_correct_avg_s = 0.8 * self.dt_correct_avg_s + 0.2 * dt;
        }
        self.time_last_correct_us = x.t_us;
        self.gyro_bias_rps = x.gyro_bias_rps;
        self.accel_bias_mps2 = x.accel_bias_mps2;
        let Some(o) = self
            .horizon_entry(x.t_us)
            .and_then(|k| self.ring.get(k).copied())
        else {
            return;
        };
        // Attitude.
        let mut qe = x.q.compose(o.q.conjugate());
        if qe.w < 0.0 {
            qe = Quat::new(-qe.w, -qe.x, -qe.y, -qe.z);
        }
        let qe = qe.normalize();
        let dang_err = Vec3::new(2.0 * qe.x, 2.0 * qe.y, 2.0 * qe.z);
        let delay_s = (self.time_last_update_us.saturating_sub(x.t_us) as f32 * 1e-6)
            .max(self.dt_update_avg_s);
        let att_gain = 0.5 * self.dt_update_avg_s / delay_s;
        self.delta_angle_corr_ned_rad = dang_err * att_gain;
        // Velocity and position.
        let dtc = self.dt_correct_avg_s;
        let vel_gain = dtc / tau_vel_s.clamp(dtc, 10.0);
        let pos_gain = dtc / tau_pos_s.clamp(dtc, 10.0);
        let vel_err = x.vel_ned_mps - o.vel_ned_mps;
        let pos_err = x.pos_ned_m - o.pos_ned_m;
        self.tracking_error = [dang_err.norm(), vel_err.norm(), pos_err.norm()];
        self.vel_err_sum_mps += vel_err;
        self.pos_err_sum_m += pos_err;
        let vc = vel_err * vel_gain + self.vel_err_sum_mps * (vel_gain * vel_gain * 0.1);
        let pc = pos_err * pos_gain + self.pos_err_sum_m * (pos_gain * pos_gain * 0.1);
        self.for_all(|e| {
            e.vel_ned_mps += vc;
            e.pos_ned_m += pc;
        });
    }
}
