// SPDX-License-Identifier: BSD-3-Clause
//! The output predictor's state (ADR-0041 part 2, "Fusion time horizon and
//! output predictor"; part 6, the current half). E1 holds only its data,
//! to size it; its step and correction arrive with E2.

use core_types::{Quat, Timestamp, Vec3};

/// Capacity of the filter's buffers, fixed at build time (ADR-0041
/// part 4: 32 entries; `EKF2_DELAY_MAX / EKF2_PREDICT_US` above it is
/// refused when set). EKF2's defaults need 20.
pub const BUFFER_LEN: usize = 32;

/// One entry of the output buffer: the predicted state at one IMU sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputSample {
    /// Time of the IMU sample.
    pub t: Timestamp,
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
        t: Timestamp::ZERO,
        q: Quat::IDENTITY,
        vel_ned_mps: Vec3::ZERO,
        pos_ned_m: Vec3::ZERO,
    };
}

/// The output predictor: the state at the current time, carried from the
/// delayed horizon on every IMU sample and pulled towards the delayed
/// solution with `EKF2_TAU_VEL` and `EKF2_TAU_POS`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutputPredictor {
    /// Ring of past outputs, back to the fusion horizon.
    pub ring: [OutputSample; BUFFER_LEN],
    /// Index of the newest entry.
    pub head: u8,
    /// Number of valid entries.
    pub len: u8,
    /// The output at the current time.
    pub current: OutputSample,
    /// Attitude correction applied per sample, rad (rotation vector).
    pub delta_angle_corr_rad: Vec3,
    /// Integral of the velocity tracking error, m.
    pub vel_err_integ_m: Vec3,
    /// Integral of the position tracking error, m s.
    pub pos_err_integ_ms: Vec3,
    /// Tracking errors reported as EKF2's `output_tracking_error`:
    /// attitude (rad), velocity (m/s), position (m).
    pub tracking_error: [f32; 3],
}

impl OutputPredictor {
    /// Empty.
    pub const EMPTY: Self = Self {
        ring: [OutputSample::ZERO; BUFFER_LEN],
        head: 0,
        len: 0,
        current: OutputSample::ZERO,
        delta_angle_corr_rad: Vec3::ZERO,
        vel_err_integ_m: Vec3::ZERO,
        pos_err_integ_ms: Vec3::ZERO,
        tracking_error: [0.0; 3],
    };
}
