// SPDX-License-Identifier: BSD-3-Clause
//! The bias of a height source against the filter's height (ADR-0041
//! package E3b), EKF2's height bias estimator (read 2026-11-25).
//!
//! One scalar state per source: the source's reading less the filter's
//! height. It is estimated only while the source fuses and is not the
//! height reference; the reference's bias is held, so the height follows
//! the reference and every other source is moved onto it.
//!
//! - **Prediction**, every filter period: the variance grows by
//!   `NSD^2 dt` (0.13 m/s/sqrt(Hz), EKF2's fixed value for the barometer
//!   and GNSS), a thousand times faster while an offset is detected,
//!   within `[1e-8, max]`; `max` is the source's observation variance
//!   (at least `0.01^2`), set at each fusion.
//! - **Fusion**, each sample: innovation the reading less the filter's
//!   height less the bias, its variance the bias's plus
//!   `max(0.01^2, R + P_dd)`, gate 3 SD; within the gate the bias takes
//!   the Kalman update.
//! - **Offset detection**: the signed test ratio, clipped to one,
//!   low-passed with 10 s; an offset is detected when its magnitude is
//!   above 0.2 or the innovation kept its sign for 10 s (counted in filter
//!   periods per fusion, as EKF2 does).
//!
//! **Frame.** EKF2 keeps the altitude as its state and the bias as the
//! reading less that altitude. This filter keeps the local down position:
//! the bias here is the reading less the local height `-pos_d`, which is
//! EKF2's bias plus the origin's height. EKF2's zero bias is therefore
//! the origin's height ([`HeightBias::reset`]), and a reset that only
//! moves the origin leaves the biases here unchanged.

/// Process noise of a height bias, m/s/sqrt(Hz) (EKF2's `baro_bias_nsd`
/// and `gps_hgt_bias_nsd`, not parameters in PX4).
pub const HGT_BIAS_NSD: f32 = 0.13;
/// Gate of the bias fusion, SD (EKF2's default of the estimator).
pub const BIAS_GATE_SD: f32 = 3.0;
/// Time constant of the innovation sequence monitor, s.
pub const BIAS_MONITOR_TAU_S: f32 = 10.0;
/// Variance growth while an offset is detected (EKF2's boost gain).
pub const BIAS_VAR_BOOST: f32 = 1.0e3;

/// One height source's bias estimator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeightBias {
    /// The bias, m (the reading less the local height).
    pub bias_m: f32,
    /// Its variance, m^2.
    pub var_m2: f32,
    /// The variance's ceiling, m^2.
    pub var_max_m2: f32,
    /// The source fuses (EKF2's `setFusionActive`).
    pub active: bool,
    /// Low-passed signed test ratio.
    pub signed_ratio_lpf: f32,
    /// Time since the last positive innovation, s.
    pub since_pos_s: f32,
    /// Time since the last negative innovation, s.
    pub since_neg_s: f32,
    /// The filter period of the last prediction, s.
    pub dt_s: f32,
    /// The last innovation, m.
    pub innovation_m: f32,
    /// The last test ratio.
    pub test_ratio: f32,
}

impl Default for HeightBias {
    fn default() -> Self {
        Self::new()
    }
}

impl HeightBias {
    /// Zero bias and variance, inactive (EKF2's `HeightBiasEstimator(0, 0)`).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bias_m: 0.0,
            var_m2: 0.0,
            var_max_m2: 2.0,
            active: false,
            signed_ratio_lpf: 0.0,
            since_pos_s: 0.0,
            since_neg_s: 0.0,
            dt_s: 0.01,
            innovation_m: 0.0,
            test_ratio: 0.0,
        }
    }

    /// EKF2's `reset`: zero bias in EKF2's frame, which is `origin_m` here
    /// (module documentation), zero variance, the monitor cleared.
    pub fn reset(&mut self, origin_m: f32) {
        self.bias_m = origin_m;
        self.var_m2 = 0.0;
        self.signed_ratio_lpf = 0.0;
        self.since_pos_s = 0.0;
        self.since_neg_s = 0.0;
    }

    /// An offset is in the estimate (module documentation).
    #[must_use]
    pub fn offset_detected(&self) -> bool {
        self.signed_ratio_lpf.abs() > 0.2
            || self.since_pos_s > BIAS_MONITOR_TAU_S
            || self.since_neg_s > BIAS_MONITOR_TAU_S
    }

    fn constrain_var(&mut self) {
        self.var_m2 = self.var_m2.clamp(1e-8, self.var_max_m2.max(1e-8));
    }

    /// The prediction over one filter period of `dt_s`, unless the source
    /// is the reference or does not fuse.
    pub fn predict(&mut self, dt_s: f32, is_ref: bool) {
        if is_ref || !self.active {
            return;
        }
        let mut d = HGT_BIAS_NSD * HGT_BIAS_NSD * dt_s;
        if self.offset_detected() {
            d *= BIAS_VAR_BOOST;
        }
        self.var_m2 += d;
        self.constrain_var();
        if dt_s > f32::EPSILON {
            self.dt_s = dt_s;
        }
    }

    /// One fusion: `bias_meas_m` is the reading less the local height,
    /// `var_m2` the reading's variance plus the height's; `max_var_m2` the
    /// reading's variance (the ceiling). Nothing for the reference or an
    /// inactive source.
    pub fn fuse(&mut self, bias_meas_m: f32, var_m2: f32, max_var_m2: f32, is_ref: bool) {
        if is_ref || !self.active {
            return;
        }
        self.var_max_m2 = max_var_m2.max(1e-4);
        let innov_var = self.var_m2 + var_m2.max(1e-4);
        let innov = bias_meas_m - self.bias_m;
        let ratio = innov * innov / (BIAS_GATE_SD * BIAS_GATE_SD * innov_var);
        if ratio < 1.0 {
            let k = self.var_m2 / innov_var;
            self.bias_m += k * innov;
            self.var_m2 -= k * self.var_m2;
            self.constrain_var();
        }
        // The innovation sequence monitor.
        let signed = if innov > 0.0 {
            ratio
        } else if innov < 0.0 {
            -ratio
        } else {
            0.0
        };
        let signed = if signed.is_finite() {
            signed.clamp(-1.0, 1.0)
        } else {
            0.0
        };
        let alpha = self.dt_s / (BIAS_MONITOR_TAU_S + self.dt_s);
        self.signed_ratio_lpf += alpha * (signed - self.signed_ratio_lpf);
        if innov > 0.0 {
            self.since_pos_s = 0.0;
            self.since_neg_s += self.dt_s;
        } else {
            self.since_neg_s = 0.0;
            self.since_pos_s += self.dt_s;
        }
        self.innovation_m = innov;
        self.test_ratio = ratio;
    }
}
