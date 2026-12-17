// SPDX-License-Identifier: BSD-3-Clause
//! The current half's calls (ADR-0041 part 6): the IMU sample, the
//! observations pushed into the queues, the correction applied, the
//! output and the status.

use super::*;

impl<const N: usize> Ekf<N> {
    // ---- current half ----

    /// One IMU sample (current half): the output predictor, and the IMU
    /// queue when a filter period is complete.
    pub fn on_imu(&mut self, s: &ImuInput) {
        self.apply_correction();
        let c = &mut self.current;
        let q = &mut self.queues;
        c.started = true;
        q.time_latest_us = s.t_us;
        c.out.update(s);
        if let Some(e) = c.down.update(s) {
            c.out.push_period();
            if q.imu.len() == q.imu.len_max() {
                q.imu_dropped = q.imu_dropped.saturating_add(1);
            }
            q.imu.push(e);
            let horizon = self.cfg.imu_buffer_len();
            // EKF2: the oldest entry the horizon will take is `horizon - 1`
            // periods back; observations must be at least the queue's span
            // over its length apart.
            let back = q.imu.len().min(horizon);
            let oldest = q.imu.get(q.imu.len() - back).map_or(s.t_us, |o| o.t_us);
            let obs_len = q.baro.len_max().max(2) as u64;
            c.min_obs_interval_us = s.t_us.saturating_sub(oldest) / (obs_len - 1);
        }
    }

    /// A barometer sample (current half): its height, delayed by
    /// `BARO_DELAY` and half a filter period as EKF2 does, enters the
    /// queue when it is at least the minimum interval after the newest.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "delays in us are small and positive"
    )]
    pub fn push_baro(&mut self, t_us: u64, pressure_pa: f32) {
        if !self.current.started {
            return;
        }
        let Some(hgt_m) = pressure_height_m(pressure_pa) else {
            return;
        };
        let shift = (self.cfg.baro_delay_ms.max(0.0) * 1000.0
            + self.correction.dt_ekf_avg_s.max(0.0) * 5e5) as u64;
        let t = t_us.saturating_sub(shift);
        let q = &mut self.queues;
        let newest = q.baro.newest().map_or(0, |b| b.t_us);
        if q.baro.is_empty() || t >= newest + self.current.min_obs_interval_us {
            q.baro.push(BaroEntry { t_us: t, hgt_m });
            q.baro_last_push_us = q.time_latest_us;
        }
    }

    /// System flags from the land detector (current half), spaced as the
    /// observations are; not at rest.
    pub fn push_flags(&mut self, t_us: u64, in_air: bool, gnd_effect: bool) {
        self.push_system_flags(t_us, in_air, gnd_effect, false);
    }

    /// System flags from the land detector with its at-rest state (current
    /// half), spaced as the observations are.
    pub fn push_system_flags(&mut self, t_us: u64, in_air: bool, gnd_effect: bool, at_rest: bool) {
        if !self.current.started {
            return;
        }
        let q = &mut self.queues;
        let newest = q.flags.newest().map_or(0, |b| b.t_us);
        if q.flags.is_empty() || t_us >= newest + self.current.min_obs_interval_us {
            q.flags.push(FlagsEntry {
                t_us,
                in_air,
                gnd_effect,
                at_rest,
            });
        }
    }

    /// A GNSS sample (current half): PX4's quality checks run on it
    /// (`checks.rs`); then, once the filter has started, it enters the
    /// queue with the result, its time less the receiver delay and half
    /// the average filter period, if it is at least the minimum interval
    /// after the newest. Returns the checks' result.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "delays in us are small and positive"
    )]
    pub fn push_gnss(&mut self, g: &GnssInput, ctx: CheckContext) -> bool {
        let cc = self.cfg.gnss_checks;
        let usable = self.current.gnss_checks.run(&cc, g, ctx);
        if !self.current.started {
            return usable;
        }
        let sacc_passes_strict = cc.enabled() & CHECK_SACC == 0 || g.sacc_mps <= cc.req_sacc_mps;
        let shift = (self.cfg.gnss_delay_ms.max(0.0) * 1000.0
            + self.correction.dt_ekf_avg_s.max(0.0) * 5e5) as u64;
        let t = g.t_us.saturating_sub(shift);
        let q = &mut self.queues;
        let newest = q.gnss.newest().map_or(0, |b| b.t_us);
        if q.gnss.is_empty() || t >= newest + self.current.min_obs_interval_us {
            q.gnss.push(GnssEntry {
                t_us: t,
                lat_1e7: g.lat_1e7,
                lon_1e7: g.lon_1e7,
                alt_mm: g.alt_mm,
                vel_ned_mps: g.vel_ned_mps,
                hacc_m: g.hacc_m,
                vacc_m: g.vacc_m,
                sacc_mps: g.sacc_mps,
                usable,
                sacc_passes_strict,
            });
            q.gnss_last_push_us = q.time_latest_us;
        }
        usable
    }

    /// A heading for the filter (current half): the yaw, rad, and its
    /// variance, rad^2, taken at the next period (EKF2's
    /// `resetQuatStateYaw`; it sets `yaw_align`). Until the magnetometer
    /// package (E5) this is how the yaw is aligned (DL146).
    pub fn align_yaw(&mut self, yaw_rad: f32, var_rad2: f32) {
        if yaw_rad.is_finite() {
            self.queues.yaw_request = Some((yaw_rad, var_rad2));
        }
    }

    /// Applies a new correction to the output predictor (current half).
    fn apply_correction(&mut self) {
        let k = self.correction;
        let c = &mut self.current;
        if k.seq == c.applied_seq {
            return;
        }
        c.applied_seq = k.seq;
        if k.align_seq != c.applied_align_seq {
            c.applied_align_seq = k.align_seq;
            c.out.align(&k.x);
            c.applied_pos_d_sum_m = k.resets.pos_d_sum_m;
            c.applied_vel_d_sum_mps = k.resets.vel_d_sum_mps;
            c.applied_pos_ne_sum_m = k.resets.pos_ne_sum_m;
            c.applied_vel_ne_sum_mps = k.resets.vel_ne_sum_mps;
            c.applied_yaw_sum_rad = k.resets.yaw_sum_rad;
        }
        let dyaw = k.resets.yaw_sum_rad - c.applied_yaw_sum_rad;
        if dyaw != 0.0 {
            c.out
                .reset_quat(Quat::from_rotvec(Vec3::new(0.0, 0.0, dyaw)));
            c.applied_yaw_sum_rad = k.resets.yaw_sum_rad;
        }
        let dn = k.resets.pos_ne_sum_m[0] - c.applied_pos_ne_sum_m[0];
        let de = k.resets.pos_ne_sum_m[1] - c.applied_pos_ne_sum_m[1];
        if dn != 0.0 || de != 0.0 {
            c.out.reset_pos_ne([dn, de]);
            c.applied_pos_ne_sum_m = k.resets.pos_ne_sum_m;
        }
        let dvn = k.resets.vel_ne_sum_mps[0] - c.applied_vel_ne_sum_mps[0];
        let dve = k.resets.vel_ne_sum_mps[1] - c.applied_vel_ne_sum_mps[1];
        if dvn != 0.0 || dve != 0.0 {
            c.out.reset_vel_ne([dvn, dve]);
            c.applied_vel_ne_sum_mps = k.resets.vel_ne_sum_mps;
        }
        let dz = k.resets.pos_d_sum_m - c.applied_pos_d_sum_m;
        if dz != 0.0 {
            c.out.reset_pos_d(dz);
            c.applied_pos_d_sum_m = k.resets.pos_d_sum_m;
        }
        let dvz = k.resets.vel_d_sum_mps - c.applied_vel_d_sum_mps;
        if dvz != 0.0 {
            c.out.reset_vel_d(dvz);
            c.applied_vel_d_sum_mps = k.resets.vel_d_sum_mps;
        }
        c.out.correct(&k.x, self.cfg.tau_vel_s, self.cfg.tau_pos_s);
    }

    /// The output at the current time (current half).
    pub fn output(&mut self) -> Output {
        self.apply_correction();
        let o: OutputSample = self.current.out.current;
        Output {
            t_us: o.t_us,
            q: o.q,
            vel_ned_mps: o.vel_ned_mps,
            pos_ned_m: o.pos_ned_m,
            gyro_bias_rps: self.current.out.gyro_bias_rps,
            accel_bias_mps2: self.current.out.accel_bias_mps2,
        }
    }

    /// The status (current half: the correction's copy of the delayed
    /// half's status, and the output predictor's).
    #[must_use]
    pub fn status(&self) -> Status {
        Status {
            delayed: self.correction.status,
            resets: self.correction.resets,
            tracking_error: self.current.out.tracking_error,
            imu_dropped: self.queues.imu_dropped,
            gnss_check_fail_flags: self
                .current
                .gnss_checks
                .strict_failures(&self.cfg.gnss_checks),
            gnss_checks_passed: self.current.gnss_checks.passed,
        }
    }
}
