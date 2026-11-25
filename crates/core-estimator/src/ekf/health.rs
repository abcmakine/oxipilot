// SPDX-License-Identifier: BSD-3-Clause
//! Health of the delayed half (ADR-0041 part 2, "Resets and faults"):
//! the variance limits, the numerical-fault reset, the state limits, the
//! bias-learning inhibition and the bad-accelerometer checks, as EKF2 does
//! them (read 2026-11-24). Time slip is counted by the schedule
//! (`filter.rs`).
//!
//! **Variance limits** after every prediction and every applied update
//! (EKF2's `constrainStateVariances`): attitude 1e-9..1, velocity and
//! position 1e-6..1e6, each bias group 1e-9..1 with the smallest at least
//! the largest over 1e6, terrain 0..1e4; the magnetic and wind groups only
//! while they are fused (not in E2). A variance below its floor is raised
//! to it; one above its ceiling is reduced by fusing a zero innovation
//! with an observation variance of ten times the variance (about 10 %), so
//! that the correlations stay consistent. While the heading is not
//! observable the yaw row is uncorrelated and its variance kept at most
//! `HEAD_NOISE^2`.
//!
//! **Numerical faults.** E1's fusion refuses an update whose innovation
//! variance is below the observation variance, or that would make a
//! variance negative (ADR-0041 part 2's reading of EKF2's safeguards).
//! The refused update is skipped and the affected rows and columns are
//! reset: the state named by a negative variance, or every state of the
//! Jacobian row for a bad innovation variance, is uncorrelated and set to
//! its initial variance; the event is counted.
//!
//! **State limits** after every applied update: velocity within
//! +-1000 m/s, gyro bias within `GYR_B_LIM`, accelerometer bias within
//! `ABL_LIM` per axis; after every prediction the velocity within
//! `VEL_LIM`.
//!
//! **Bias inhibition** per period: the corrected rate and specific force
//! magnitudes are peak-held with a decay of `1 - dt / ABL_TAU`; above
//! `ABL_GYRLIM` or `ABL_ACCLIM` the manoeuvre level is high and every
//! accelerometer axis is inhibited, as with `bad_acc_vertical` or the
//! accelerometer-bias value (2) of `IMU_CTRL` clear; an axis that clipped
//! in the period is inhibited alone. A gyro axis is inhibited only by the
//! gyro-bias value (1) of `IMU_CTRL` clear.
//! An inhibited bias keeps its value and covariance: its gain is zeroed.
//!
//! **Bad accelerometer.** A per-axis counter rises on a clipped period
//! and falls otherwise, limited to `1 / dt_ekf_avg` (one second): half of
//! it is a warning, all of it critical; `bad_acc_clipping` is every axis
//! warning or any axis critical. The vertical innovation of each height
//! source is a test: above 3 SD it fails, above 1 SD it is at minimum;
//! one source failing makes a falling inertial solution medium likely, a
//! second source of another kind at minimum makes it high. Bad vertical
//! acceleration is high likelihood, or medium with the z axis warning or
//! `bad_acc_clipping`; once set it holds until 3 s pass without it. While
//! it holds, every accelerometer axis gets a process noise of 4.9 m/s^2
//! and a rejected height innovation is clipped to the gate instead of
//! rejected.

// Plain index loops over the matrix, as ADR-0026 asks of per-step code.
#![allow(clippy::needless_range_loop)]

use super::covariance::Cov;
use super::filter::{Config, DelayedHalf};
use super::fuse::{Fault, Fusion, SparseRow, fuse_scalar};
use super::imu::ImuEntry;
use super::init::initial_variance;
use super::state::{ACCEL_BIAS, GYRO_BIAS, Nominal, POS, VEL};
use super::{Delayed, all_states};
use core_math::Vec3Ext;

/// Process noise of a bad accelerometer axis, m/s^2 (EKF2's
/// `BADACC_BIAS_PNOISE`).
pub const BADACC_BIAS_PNOISE_MPS2: f32 = 4.9;
/// How long bad vertical acceleration must be absent to clear, us (EKF2's
/// `BADACC_PROBATION`).
pub const BADACC_PROBATION_US: u64 = 3_000_000;
/// Continuous bad vertical acceleration that resets the height, us
/// (EKF2's `bad_acc_reset_delay_us`).
pub const BAD_ACC_RESET_DELAY_US: u64 = 500_000;
/// Vertical innovation, SD, above which a source fails (EKF2's
/// `vert_innov_test_lim`).
pub const VERT_INNOV_TEST_LIM: f32 = 3.0;
/// Vertical innovation, SD, above which a source is at minimum (EKF2's
/// `vert_innov_test_min`).
pub const VERT_INNOV_TEST_MIN: f32 = 1.0;
/// Velocity limit after an update, m/s (EKF2's `fuse`).
pub const VEL_UPDATE_LIM_MPS: f32 = 1000.0;

/// Numerical faults caught.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FilterFaults {
    /// Updates refused for a bad innovation variance.
    pub innovation_variance: u32,
    /// Updates refused for a negative variance.
    pub negative_variance: u32,
    /// The state of the last negative variance.
    pub last_state: Option<u8>,
}

/// Kinds of vertical reference, for the falling-likelihood check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RefKind {
    /// Pressure (barometer).
    Pressure,
    /// GNSS.
    Gnss,
    /// The ground (range finder, vision).
    Ground,
}

/// The bad-accelerometer and inhibition state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Health {
    /// Per-axis clipping counters.
    pub clip_counter: [u16; 3],
    /// EKF2's `bad_acc_vertical`.
    pub bad_acc_vertical: bool,
    /// EKF2's `bad_acc_clipping`.
    pub bad_acc_clipping: bool,
    /// Horizon time of the last bad vertical acceleration, us.
    pub time_bad_vert_accel_us: u64,
    /// Horizon time of the last good vertical acceleration, us.
    pub time_good_vert_accel_us: u64,
    /// Peak-held corrected rate magnitude, rad/s.
    pub ang_rate_filt_rps: f32,
    /// Peak-held corrected specific force magnitude, m/s^2.
    pub accel_filt_mps2: f32,
    /// Gyro bias learning inhibited, per axis.
    pub gyro_bias_inhibit: [bool; 3],
    /// Accelerometer bias learning inhibited, per axis.
    pub accel_bias_inhibit: [bool; 3],
    /// Numerical faults.
    pub faults: FilterFaults,
}

impl Default for Health {
    fn default() -> Self {
        Self::new()
    }
}

impl Health {
    /// Nothing seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            clip_counter: [0; 3],
            bad_acc_vertical: false,
            bad_acc_clipping: false,
            time_bad_vert_accel_us: 0,
            time_good_vert_accel_us: 0,
            ang_rate_filt_rps: 0.0,
            accel_filt_mps2: 0.0,
            gyro_bias_inhibit: [false; 3],
            accel_bias_inhibit: [false; 3],
            faults: FilterFaults {
                innovation_variance: 0,
                negative_variance: 0,
                last_state: None,
            },
        }
    }
}

/// Zeroes row and column `i` and sets the variance (EKF2's
/// `uncorrelateCovarianceSetVariance`).
pub fn uncorrelate<const N: usize>(p: &mut Cov<N>, i: usize, var: f32) {
    if i >= N {
        return;
    }
    for k in 0..N {
        p[i][k] = 0.0;
        p[k][i] = 0.0;
    }
    p[i][i] = var;
}

/// The group (first index, size) error state `i` belongs to.
#[must_use]
pub fn group_of<const N: usize>(i: usize) -> (usize, usize) {
    let l = Nominal::<N>::LAYOUT;
    if i < 15 {
        return (i - i % 3, 3);
    }
    if let Some(m) = l.mag
        && (m..m + 6).contains(&i)
    {
        return (if i < m + 3 { m } else { m + 3 }, 3);
    }
    if let Some(w) = l.wind
        && (w..w + 2).contains(&i)
    {
        return (w, 2);
    }
    (i, 1)
}

/// Resets the group of state `i` to its initial variances, uncorrelated.
pub fn reset_group<const N: usize>(cfg: &Config, p: &mut Cov<N>, i: usize) {
    let l = Nominal::<N>::LAYOUT;
    let (g, n) = group_of::<N>(i);
    for k in g..(g + n).min(N) {
        uncorrelate(p, k, initial_variance(cfg, &l, k));
    }
}

/// A unit row on state `i`.
fn unit_row(i: usize) -> SparseRow {
    SparseRow::new(&[(i, 1.0)])
}

impl<const N: usize> DelayedHalf<N> {
    /// The gain mask of this period: held states (EKF2's
    /// `clearInhibitedStateKalmanGains`): yaw while the heading is not
    /// observable, the inhibited bias axes, the magnetic states while the
    /// magnetometer is not fused (always in E2).
    #[must_use]
    pub fn gain_mask(&self) -> u32 {
        let mut m = all_states(N);
        if !self.heading_observable {
            m &= !(1 << 2);
        }
        for k in 0..3 {
            if self.health.gyro_bias_inhibit[k] {
                m &= !(1 << (GYRO_BIAS + k));
            }
            if self.health.accel_bias_inhibit[k] {
                m &= !(1 << (ACCEL_BIAS + k));
            }
        }
        if let Some(g) = Nominal::<N>::LAYOUT.mag {
            for k in g..g + 6 {
                m &= !(1 << k);
            }
        }
        m
    }

    /// One fusion with EKF2's safeguards: an applied update is followed by
    /// the state and variance limits; a numerical fault resets the
    /// affected rows (module documentation).
    pub fn fuse_checked(
        &mut self,
        cfg: &Config,
        h: &SparseRow,
        innovation: f32,
        obs_var: f32,
        gate_sd: f32,
    ) -> Fusion<N> {
        let mask = self.gain_mask();
        let r = self.d.fuse(h, innovation, obs_var, gate_sd, mask);
        match r {
            Fusion::Applied { .. } => {
                limit_states(&mut self.d, cfg);
                self.constrain_variances(cfg);
            }
            Fusion::Fault(Fault::NegativeVariance(i)) => {
                reset_group(cfg, &mut self.d.p, i);
                let f = &mut self.health.faults;
                f.negative_variance = f.negative_variance.saturating_add(1);
                f.last_state = u8::try_from(i).ok();
            }
            Fusion::Fault(Fault::InnovationVariance) => {
                for k in 0..h.len.min(h.idx.len()) {
                    reset_group(cfg, &mut self.d.p, h.idx[k]);
                }
                let f = &mut self.health.faults;
                f.innovation_variance = f.innovation_variance.saturating_add(1);
            }
            Fusion::Fault(Fault::BadIndex) | Fusion::Rejected { .. } => {}
        }
        r
    }

    /// EKF2's variance limits (module documentation).
    pub fn constrain_variances(&mut self, cfg: &Config) {
        self.constrain(0, 3, 1e-9, 1.0);
        if !self.heading_observable {
            let v = self.d.p[2][2].min(cfg.head_noise_rad * cfg.head_noise_rad);
            uncorrelate(&mut self.d.p, 2, v);
        }
        self.constrain(VEL, 3, 1e-6, 1e6);
        self.constrain(POS, 3, 1e-6, 1e6);
        self.constrain_ratio(GYRO_BIAS, 3, 1e-9, 1.0, 1e6);
        self.constrain_ratio(ACCEL_BIAS, 3, 1e-9, 1.0, 1e6);
        let t = Nominal::<N>::LAYOUT.terrain;
        self.constrain_ratio(t, 1, 0.0, 1e4, 1e6);
    }

    fn constrain(&mut self, i0: usize, n: usize, min: f32, max: f32) {
        for i in i0..(i0 + n).min(N) {
            let v = self.d.p[i][i];
            if v.is_nan() || v < min {
                self.d.p[i][i] = min;
            } else if v > max {
                // A zero innovation with ten times the variance: about 10 %.
                let mask = self.gain_mask();
                let _ = fuse_scalar(
                    &mut self.d.p,
                    &unit_row(i),
                    0.0,
                    10.0 * v,
                    f32::INFINITY,
                    mask,
                );
            }
        }
    }

    fn constrain_ratio(&mut self, i0: usize, n: usize, min: f32, max: f32, ratio: f32) {
        let mut vmax = 0.0f32;
        for i in i0..(i0 + n).min(N) {
            vmax = vmax.max(self.d.p[i][i]);
        }
        let hi = vmax.clamp(min, max);
        let lo = (hi / ratio).clamp(min, max);
        self.constrain(i0, n, lo, hi);
    }

    /// EKF2's `updateIMUBiasInhibit` (module documentation).
    pub fn update_bias_inhibit(&mut self, cfg: &Config, e: &ImuEntry) {
        let dt = e.d.dt_s;
        if dt <= 0.0 {
            return;
        }
        let x = &self.d.x;
        let w = e.d.dtheta_rad / dt - x.gyro_bias_rps();
        let a = e.d.dvel_mps / dt - x.accel_bias_mps2();
        let h = &mut self.health;
        let beta_w = 1.0 - (dt / cfg.abl_tau_s).clamp(0.0, 1.0);
        h.ang_rate_filt_rps = w.norm().max(beta_w * h.ang_rate_filt_rps);
        let beta_a = 1.0 - (dt / cfg.abl_tau_s).clamp(0.0, 1.0);
        h.accel_filt_mps2 = a.norm().max(beta_a * h.accel_filt_mps2);
        let high =
            h.ang_rate_filt_rps > cfg.abl_gyrlim_rps || h.accel_filt_mps2 > cfg.abl_acclim_mps2;
        let no_gyro = cfg.imu_ctrl & 1 == 0;
        let no_accel = cfg.imu_ctrl & 2 == 0 || high || h.bad_acc_vertical;
        for k in 0..3 {
            h.gyro_bias_inhibit[k] = no_gyro;
            // E2 has no fake position, fake height or gravity fusion, so
            // every axis is observable (EKF2's `is_bias_observable`).
            h.accel_bias_inhibit[k] = no_accel || e.clip[k];
        }
    }

    /// EKF2's `checkVerticalAccelerationHealth` with the barometer, the
    /// GNSS height and the GNSS down velocity (E3b).
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "one second of periods fits"
    )]
    pub fn check_vertical_accel_health(&mut self, e: &ImuEntry) {
        // Falling likelihood from the vertical sources.
        let sources = [
            (
                RefKind::Pressure,
                self.baro.fusing,
                self.baro.aid.innovation,
                self.baro.aid.innov_var,
            ),
            (
                RefKind::Gnss,
                self.gnss_hgt.fusing,
                self.gnss_hgt.aid.innovation,
                self.gnss_hgt.aid.innov_var,
            ),
            (
                RefKind::Gnss,
                self.gnss.fusing_vel,
                self.gnss.vel.innovation[2],
                self.gnss.vel.innov_var[2],
            ),
        ];
        let mut checks: [(Option<RefKind>, bool, bool); 3] = [(None, false, false); 3];
        for (c, (kind, used, innov, innov_var)) in checks.iter_mut().zip(sources) {
            if used && innov_var > f32::EPSILON {
                let ratio = innov / libm::sqrtf(innov_var);
                *c = (
                    Some(kind),
                    ratio > VERT_INNOV_TEST_MIN,
                    ratio > VERT_INNOV_TEST_LIM,
                );
            }
        }
        let mut medium = false;
        let mut high = false;
        for (ki, _, lim_i) in checks {
            if lim_i {
                medium = true;
                for (kj, min_j, _) in checks {
                    if ki != kj && min_j {
                        high = true;
                    }
                }
            }
        }
        let h = &mut self.health;
        let limit = (1.0 / self.dt_ekf_avg_s.max(1e-3)) as u16;
        let mut warn = [false; 3];
        let mut crit = [false; 3];
        for k in 0..3 {
            if e.clip[k] && h.clip_counter[k] < limit {
                h.clip_counter[k] += 1;
            } else if h.clip_counter[k] > 0 {
                h.clip_counter[k] -= 1;
            }
            warn[k] = h.clip_counter[k] >= limit / 2;
            crit[k] = h.clip_counter[k] >= limit;
        }
        h.bad_acc_clipping = (warn[0] && warn[1] && warn[2]) || crit.iter().any(|&c| c);
        let frequent = warn[2] || h.bad_acc_clipping;
        let bad = (frequent && medium) || high;
        if bad {
            h.time_bad_vert_accel_us = e.t_us;
        } else {
            h.time_good_vert_accel_us = e.t_us;
        }
        if h.bad_acc_vertical {
            let t = h.time_bad_vert_accel_us;
            h.bad_acc_vertical = t != 0 && t + BADACC_PROBATION_US > self.time_delayed_us;
        } else {
            h.bad_acc_vertical = bad;
        }
    }

    /// EKF2's `isHeightResetRequired`: bad vertical acceleration for
    /// 0.5 s, or no height fusion for the height timeout.
    #[must_use]
    pub fn height_reset_required(&self, timeout_us: u64) -> bool {
        self.timed_out(self.health.time_good_vert_accel_us, BAD_ACC_RESET_DELAY_US)
            || self.timed_out(self.time_last_hgt_fuse_us, timeout_us)
    }
}

/// The velocity within `lim` per axis.
pub fn limit_velocity<const N: usize>(d: &mut Delayed<N>, lim: f32) {
    let v = d.x.vel_ned_mps().clamp_symmetric(lim);
    d.x.set_v3(VEL, v);
}

/// The state limits after an update: velocity within
/// [`VEL_UPDATE_LIM_MPS`], each bias within its limit per axis.
pub fn limit_states<const N: usize>(d: &mut Delayed<N>, cfg: &Config) {
    limit_velocity(d, VEL_UPDATE_LIM_MPS);
    let x = &mut d.x;
    x.set_v3(
        GYRO_BIAS,
        x.gyro_bias_rps().clamp_symmetric(cfg.gyr_b_lim_rps),
    );
    x.set_v3(
        ACCEL_BIAS,
        x.accel_bias_mps2().clamp_symmetric(cfg.abl_lim_mps2),
    );
}
