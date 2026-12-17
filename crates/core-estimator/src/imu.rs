// SPDX-License-Identifier: BSD-3-Clause
//! Prediction from the IMU: the propagation of each sample, the
//! covariance prediction, the held yaw, a clipped gyro, and the IMU's
//! age and silence.

use crate::*;

impl Estimator {
    // ------------------------------------------------------------- prediction

    pub(crate) fn on_imu(&mut self, t: Timestamp, s: &ImuSample, fusing: bool) {
        if s.t > t {
            // Stamped after the step that brings it: refused. Taken, it
            // would be the newest stamp and every sample after it would
            // count as old until time caught up with it. Counted, so a
            // caller that stamps wrongly can see why its IMU is silent.
            self.imu_future_stamps = self.imu_future_stamps.saturating_add(1);
            return;
        }
        if !s.is_plausible() || s.gyro_clipped {
            self.on_gyro_saturation(t, s);
            return;
        }
        let a = s.accel_mps2 - self.accel_offset;
        let calibrated = ImuSample {
            accel_mps2: Vec3::new(
                a.x * self.accel_scale.x,
                a.y * self.accel_scale.y,
                a.z * self.accel_scale.z,
            ),
            ..*s
        };
        let s = &calibrated;
        let dt_us = match self.last_imu_t {
            Some(prev) if s.t <= prev => return,
            Some(prev) => s.t.duration_since(prev).as_micros(),
            None => i64::MAX,
        };
        self.last_imu_t = Some(s.t);
        self.imu_seen_t = Some(t);
        self.gyro_raw = s.gyro_rps;
        let rate_before = self.last_rate_rps;
        self.last_rate_rps = s.gyro_rps - self.nav.bg;
        // A clipped accelerometer sample (HL2) is not still, whatever it
        // reads: the sensor saw more than its range.
        let still = !s.accel_clipped
            && (s.gyro_rps - self.nav.bg).norm() < 0.05
            && (s.accel_mps2.norm() - self.cfg.gravity_mps2).abs() < 0.3;
        if still {
            self.still_since.get_or_insert(s.t);
        } else {
            self.still_since = None;
        }
        if !self.running {
            self.accumulate_init(s);
            return;
        }
        if dt_us > self.cfg.max_imu_gap_us {
            // Too long to integrate sample by sample: the rotation in the
            // gap was not measured. The attitude is turned by the mean of
            // the rates at its two ends, the sample is the new start, and
            // the attitude says what that may miss, no more: a short gap
            // at rest or in a steady turn keeps it valid, a long one, or
            // one across which the rate changed, does not.
            // Past 10 s the bound is far beyond any limit; the cap keeps
            // the numbers finite.
            #[allow(clippy::cast_precision_loss, reason = "capped at 10 s")]
            let gap_s = dt_us.min(10_000_000) as f32 * 1e-6;
            // The velocity and position follow on this sample's specific
            // force, taken at the gap's middle attitude.
            let (w0, w1) = (rate_before, self.last_rate_rps);
            let turn = (w0 + w1) * (0.5 * gap_s);
            if turn.is_finite() {
                let mid = self
                    .nav
                    .q
                    .compose(Quat::from_rotvec(turn * 0.5))
                    .normalize();
                let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
                let a_ned = mid.rotate(s.accel_mps2 - self.nav.ba) + g;
                let n = &mut self.nav;
                n.p = n.p + n.v * gap_s + a_ned * (0.5 * gap_s * gap_s);
                n.v += a_ned * gap_s;
                n.q = n.q.compose(Quat::from_rotvec(turn)).normalize();
            }
            let sd = gap_s * (0.5 * (w1 - w0).norm() + GAP_RATE_MARGIN_RPS);
            self.attitude_unknown(sd);
            return;
        }
        #[allow(clippy::cast_precision_loss, reason = "dt_us ≤ max_imu_gap_us")]
        let dt = dt_us as f32 * 1e-6;
        self.mag_frozen.on_gyro(s.gyro_rps, dt);
        if s.accel_clipped {
            // HL2, PX4's EKF2 on an accelerometer clip: the sample still
            // propagates (it is the best there is), but its velocity
            // increment is trusted no better than [`ACCEL_CLIP_SD_MPS2`],
            // and it is no measurement (PX4 skips its gravity fusion; here
            // the drag fusion's sum and the still detector leave it out).
            let sd = ACCEL_CLIP_SD_MPS2 * dt;
            self.clip_vel_var += sd * sd;
        } else {
            self.acc_xy_sum[0] += s.accel_mps2.x;
            self.acc_xy_sum[1] += s.accel_mps2.y;
            self.acc_n = self.acc_n.saturating_add(1);
        }
        let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
        if self.cov_n == 0 {
            self.cov_from = self.nav;
        }
        self.rest_on_imu(t, s.gyro_rps, s.accel_mps2, dt);
        self.nav = nav::propagate(&self.nav, s.gyro_rps, s.accel_mps2, g, dt);
        self.cov_dt += dt;
        self.cov_n = self.cov_n.saturating_add(1);
        let k = self.cfg.cov_every_n_imu;
        if self.cov_n >= k && (!fusing || self.cov_n >= k.saturating_mul(2)) {
            self.flush_cov();
        }
    }

    /// Covariance prediction over the samples since the last one (ADR-0012):
    /// Φ and Q over the whole interval, linearised at the state at its start.
    /// The right-invariant Φ depends on the state, not on the IMU readings,
    /// so one first-order step stands for the interval.
    pub(crate) fn flush_cov(&mut self) {
        if self.cov_n == 0 {
            return;
        }
        let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
        let dt = self.cov_dt;
        let from = self.cov_from;
        let phi = nav::transition_blocks(&from, g, dt);
        // Block-sparse Φ·P·Φᵀ + Q: the same result as the dense product,
        // a third of the work.
        self.cov = nav::propagate_cov(&self.cov, &phi);
        let c = &self.cfg;
        nav::add_process_noise(
            &mut self.cov,
            &from,
            c.gyro_noise_density * c.gyro_noise_density,
            c.accel_noise_density * c.accel_noise_density,
            c.gyro_bias_walk * c.gyro_bias_walk,
            c.accel_bias_walk * c.accel_bias_walk,
            dt,
        );
        let clip = core::mem::take(&mut self.clip_vel_var);
        if clip > 0.0 && clip.is_finite() {
            for i in IV..IV + 3 {
                self.cov.m[i][i] += clip;
            }
        }
        self.cov.symmetrize();
        if self.yaw_held {
            self.hold_unaligned_yaw();
        }
        self.cov_n = 0;
        self.cov_dt = 0.0;
    }

    /// The held yaw (not aligned, not observable) is kept out of the other
    /// states (PX4's EKF2 while the heading is not observable): its
    /// correlations are cut and its variance limited to
    /// [`UNALIGNED_YAW_VAR`]. With [`Self::fuse_scalar`] ignoring it, no
    /// measurement then moves it and it follows the gyro alone.
    fn hold_unaligned_yaw(&mut self) {
        let v = self.cov.get(IR + 2, IR + 2).unwrap_or(UNALIGNED_YAW_VAR);
        for j in 0..N {
            let _ = self.cov.set(IR + 2, j, 0.0);
            let _ = self.cov.set(j, IR + 2, 0.0);
        }
        let _ = self.cov.set(IR + 2, IR + 2, v.min(UNALIGNED_YAW_VAR));
    }

    /// A gyro sample the sensor clipped (`ImuSample::gyro_clipped`, set by
    /// its driver), or a finite one beyond any gyro's range: the current
    /// rotation is unknown.
    ///
    /// The sample is not integrated (its value is wrong), but the attitude uncertainty is
    /// honestly increased: otherwise the filter would stay "valid" without knowing the rotation it missed.
    /// The attitude flag drops and the core goes to failsafe;
    /// GNSS/pseudo-measurements make the attitude converge again. (x-io Fusion restarts the
    /// algorithm in the same situation; the idea is from its README.)
    fn on_gyro_saturation(&mut self, t: Timestamp, s: &ImuSample) {
        let g = s.gyro_rps;
        // Clipped, as the driver says (only it knows the range it set), or
        // finite beyond the range of any gyro.
        let saturated = s.gyro_clipped || (g.is_finite() && g.max_abs() >= GYRO_PLAUSIBLE_RPS);
        if !saturated {
            return;
        }
        if s.is_plausible() {
            // Clipped as its driver says, within what a gyro can read: the
            // sensor answers. Beyond any gyro's range it is not a reading.
            self.imu_seen_t = Some(t);
        }
        if !self.running {
            return;
        }
        self.attitude_unknown(self.cfg.gyro_saturation_att_sd_rad);
        // The timestamp advances: after a saturated interval it is not integrated.
        self.last_imu_t = Some(s.t);
    }

    /// A rotation the filter did not measure, of `sd` rad (1σ, each axis):
    /// a saturated gyro ([`EstimatorConfig::gyro_saturation_att_sd_rad`]),
    /// a gap in the samples longer than it integrates across
    /// ([`GAP_RATE_MARGIN_RPS`]). The attitude's variance is raised by it
    /// and its relation to the other states is cut.
    fn attitude_unknown(&mut self, sd: f32) {
        self.flush_cov();
        // The missed rotation is a new error independent of the old error: the attitude's
        // relation to the other states is cut and its variance is increased. (Increasing only the
        // diagonal spoils the conditioning in f32 and makes Cholesky fail.)
        for i in IR..IR + 3 {
            let v = self.cov.get(i, i).unwrap_or(0.0);
            for j in 0..N {
                if !(IR..IR + 3).contains(&j) {
                    let _ = self.cov.set(i, j, 0.0);
                    let _ = self.cov.set(j, i, 0.0);
                }
            }
            // Tilt σ ≤ ~29°, yaw σ ≤ 1 rad: the attitude is clearly invalid but stays
            // below the `healthy()` limit (sum of tilt variances < 1);
            // otherwise the filter would be deemed diverged and start from scratch.
            // A yaw not aligned keeps its own limit.
            let cap = match (i == IR + 2, self.yaw_aligned) {
                (true, true) => 1.0,
                (true, false) => UNALIGNED_YAW_VAR,
                (false, _) => 0.25,
            };
            let _ = self.cov.set(i, i, (v + sd * sd).min(cap));
        }
        if self.yaw_held {
            self.hold_unaligned_yaw();
        }
    }

    // ------------------------------------------------------------- health

    /// How long ago the IMU last gave a usable sample, µs, at the step time
    /// `t`: `i64::MAX` if it never did, 0 for a `t` before it (no step
    /// runs with one: the core refuses a time that goes back). A sample
    /// counts when the filter took it, or when its driver marked it clipped
    /// and its values are plausible (the sensor answers); a non-finite one,
    /// one beyond any gyro's range, one stamped after the step that brings
    /// it, and one whose stamp does not advance do not.
    #[must_use]
    pub fn imu_age_us(&self, t: Timestamp) -> i64 {
        match self.imu_seen_t {
            Some(l) if t >= l => t.duration_since(l).as_micros(),
            Some(_) => 0,
            None => i64::MAX,
        }
    }

    /// Whether the IMU is silent at `t`: no usable sample for longer than
    /// [`EstimatorConfig::max_imu_gap_us`], the longest interval the filter
    /// integrates sample by sample. Past it the rate the last sample read
    /// is not the vehicle's any more, and the sample that ends the gap
    /// adds what the gap may hide to the attitude's uncertainty
    /// ([`GAP_RATE_MARGIN_RPS`]). The attitude itself stays valid through a
    /// silence of up to `sensor_timeout_us` (1 s, the time after which PX4's
    /// commander calls a stale attitude invalid, DL267).
    #[must_use]
    pub fn imu_silent(&self, t: Timestamp) -> bool {
        self.imu_age_us(t) > self.cfg.max_imu_gap_us
    }
}
