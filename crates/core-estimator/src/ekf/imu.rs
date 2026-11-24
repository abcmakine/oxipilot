// SPDX-License-Identifier: BSD-3-Clause
//! IMU handling (ADR-0041 part 2, "IMU"; package E2): one sample's
//! increments, the down-sampling to the filter period as EKF2 does it,
//! and the accelerometer clipping flags.
//!
//! **Down-sampling** (EKF2's IMU down-sampler, read 2026-11-24):
//!
//! - the delta angle is accumulated as a quaternion, `q <- q dq(dtheta)`,
//!   normalised each sample: the rotation from the start of the period to
//!   its end, which carries the coning motion exactly instead of summing
//!   rotation vectors;
//! - the accumulated delta velocity is rotated into the newest frame each
//!   sample, `dv <- R(dq)^T dv`, and the new sample is added at the mean
//!   of the old and the new frame, `dv += (dv_k + R(dq)^T dv_k) / 2`: the
//!   sculling term, to first order, as EKF2 does it;
//! - a period is complete when at least `round(target / dt_avg)` samples
//!   are in and their time exceeds the smaller of `dt_avg (n - 1)` and
//!   `dt_avg / 2`, or as soon as the time exceeds the target; `dt_avg` is
//!   the samples' period filtered with `0.9 / 0.1` (starting at 5 ms),
//!   and the target is the filter period constrained to 1..100 ms;
//! - the clipping flags of a period are the OR of its samples';
//! - a completed period's times are constrained to half and twice the
//!   filter period before the entry is queued.
//!
//! Gyro clipping is not used (ADR-0041 part 8: EKF2 has no such rule).

use super::buffer::Stamped;
use super::covariance::ImuDelta;
use core_math::QuatExt;
use core_types::{ImuSample, Quat, Timestamp, Vec3};

/// One IMU sample as the filter takes it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuInput {
    /// Time of the sample, us.
    pub t_us: u64,
    /// Time since the previous sample, s.
    pub dt_s: f32,
    /// Angular rate, body, rad/s.
    pub gyro_rps: Vec3,
    /// Specific force, body, m/s^2.
    pub accel_mps2: Vec3,
    /// Accelerometer axes that read their full scale.
    pub accel_clip: [bool; 3],
}

impl ImuInput {
    /// The input from a core sample and the previous sample's time;
    /// `None` without a previous time, for a time that does not advance,
    /// or for a sample that is not finite.
    #[must_use]
    pub fn from_sample(s: &ImuSample, prev: Option<Timestamp>) -> Option<Self> {
        let prev = prev?;
        let dt_us = s.t.as_micros().checked_sub(prev.as_micros())?;
        if dt_us == 0 || !s.gyro_rps.is_finite() || !s.accel_mps2.is_finite() {
            return None;
        }
        #[allow(clippy::cast_precision_loss, reason = "a sample period is small")]
        let dt_s = dt_us as f32 * 1e-6;
        Some(Self {
            t_us: s.t.as_micros(),
            dt_s,
            gyro_rps: s.gyro_rps,
            accel_mps2: s.accel_mps2,
            accel_clip: clipped_axes(s.accel_mps2, s.accel_clipped),
        })
    }

    /// Delta angle, rad.
    #[must_use]
    pub fn delta_angle_rad(&self) -> Vec3 {
        self.gyro_rps * self.dt_s
    }

    /// Delta velocity, m/s.
    #[must_use]
    pub fn delta_vel_mps(&self) -> Vec3 {
        self.accel_mps2 * self.dt_s
    }
}

/// The clipped axes of a sample whose driver reports one flag for the
/// whole accelerometer (`ImuSample::accel_clipped`, HL2): an axis that
/// clipped reads its full scale, which no unclipped axis can exceed, so
/// the clipped axes are those whose magnitude equals the largest one
/// (within 0.1 %). EKF2 takes one flag per axis from its driver; this is
/// the same information where the driver gives only one flag (DL110).
#[must_use]
pub fn clipped_axes(accel_mps2: Vec3, clipped: bool) -> [bool; 3] {
    if !clipped {
        return [false; 3];
    }
    let a = accel_mps2.abs().to_array();
    let m = a[0].max(a[1]).max(a[2]);
    [a[0] >= 0.999 * m, a[1] >= 0.999 * m, a[2] >= 0.999 * m]
}

/// One filter period's down-sampled IMU data: an entry of the IMU queue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuEntry {
    /// Time of the period's last sample, us.
    pub t_us: u64,
    /// The period's increments.
    pub d: ImuDelta,
    /// Accelerometer axes that clipped in any sample of the period.
    pub clip: [bool; 3],
}

impl ImuEntry {
    /// An empty entry (storage filler).
    pub const ZERO: Self = Self {
        t_us: 0,
        d: ImuDelta {
            dtheta_rad: Vec3::ZERO,
            dvel_mps: Vec3::ZERO,
            dt_s: 0.0,
        },
        clip: [false; 3],
    };
}

impl Stamped for ImuEntry {
    fn t_us(&self) -> u64 {
        self.t_us
    }
}

/// EKF2's IMU down-sampler (module documentation).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DownSampler {
    /// The filter period, us (`EKF2_PREDICT_US`).
    target_dt_us: u32,
    /// Filtered sample period, s.
    dt_avg_s: f32,
    /// Samples a period needs.
    required: u32,
    /// The period's target length, s.
    target_dt_s: f32,
    /// Shortest period accepted with enough samples, s.
    min_dt_s: f32,
    /// Accumulated rotation over the period.
    q_acc: Quat,
    /// Accumulated delta velocity, newest frame, m/s.
    dvel: Vec3,
    /// Accumulated time, s.
    dt_s: f32,
    /// Clipping in the period.
    clip: [bool; 3],
    /// Samples in the period.
    n: u32,
}

impl DownSampler {
    /// A down-sampler to `predict_us` (EKF2's starting sample period of
    /// 5 ms).
    #[must_use]
    pub fn new(predict_us: u32) -> Self {
        let mut d = Self {
            target_dt_us: predict_us,
            dt_avg_s: 0.005,
            required: 1,
            target_dt_s: 0.01,
            min_dt_s: 0.005,
            q_acc: Quat::IDENTITY,
            dvel: Vec3::ZERO,
            dt_s: 0.0,
            clip: [false; 3],
            n: 0,
        };
        d.reset();
        d
    }

    /// Starts a new period, with the sample count from the filtered
    /// sample period.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        reason = "small positive counts"
    )]
    fn reset(&mut self) {
        self.q_acc = Quat::IDENTITY;
        self.dvel = Vec3::ZERO;
        self.dt_s = 0.0;
        self.clip = [false; 3];
        self.n = 0;
        let target = self.target_dt_us.clamp(1_000, 100_000) as f32 * 1e-6;
        let avg = if self.dt_avg_s > 0.0 {
            self.dt_avg_s
        } else {
            0.005
        };
        self.required = (libm::roundf(target / avg) as u32).max(1);
        self.target_dt_s = self.required as f32 * avg;
        self.min_dt_s = (avg * (self.required as f32 - 1.0)).max(avg * 0.5);
    }

    /// Adds one sample; returns the period's entry when it is complete
    /// (times constrained to `[T/2, 2T]` of the filter period `T`).
    #[allow(clippy::cast_precision_loss, reason = "the period is small")]
    pub fn update(&mut self, s: &ImuInput) -> Option<ImuEntry> {
        self.dt_avg_s = 0.9 * self.dt_avg_s + 0.1 * s.dt_s;
        self.dt_s += s.dt_s;
        for (c, &k) in self.clip.iter_mut().zip(s.accel_clip.iter()) {
            *c |= k;
        }
        let dq = Quat::from_rotvec(s.delta_angle_rad());
        self.q_acc = self.q_acc.compose(dq).normalize();
        // R(dq)^T v: the previous frame's vector in the new frame.
        let dv = s.delta_vel_mps();
        self.dvel = dq.rotate_inv(self.dvel);
        let dv_new = dq.rotate_inv(dv);
        self.dvel = Vec3::new(
            self.dvel.x + 0.5 * (dv.x + dv_new.x),
            self.dvel.y + 0.5 * (dv.y + dv_new.y),
            self.dvel.z + 0.5 * (dv.z + dv_new.z),
        );
        self.n += 1;
        let done =
            (self.n >= self.required && self.dt_s > self.min_dt_s) || self.dt_s > self.target_dt_s;
        if !done {
            return None;
        }
        let period = self.target_dt_us as f32 * 1e-6;
        let e = ImuEntry {
            t_us: s.t_us,
            d: ImuDelta {
                dtheta_rad: self.q_acc.to_rotvec(),
                dvel_mps: self.dvel,
                dt_s: self.dt_s.clamp(0.5 * period, 2.0 * period),
            },
            clip: self.clip,
        };
        self.reset();
        Some(e)
    }
}
