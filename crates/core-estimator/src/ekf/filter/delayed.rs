// SPDX-License-Identifier: BSD-3-Clause
//! The delayed half's units (ADR-0041 part 6): the prediction, the
//! control and height stages, the queued fusions, the end of a period and
//! the correction it writes.

use super::*;

impl<const N: usize> DelayedHalf<N> {
    /// EKF2's `update` up to the prediction; `false` ends the period
    /// without a correction (zero data, or not aligned yet).
    pub(crate) fn unit_predict(&mut self, cfg: &Config, e: &ImuEntry) -> bool {
        if e.d.dt_s < 1e-4 {
            return false;
        }
        let period = cfg.period_s();
        let input = e.d.dt_s.clamp(0.5 * period, 2.0 * period);
        if self.seen_imu {
            self.dt_ekf_avg_s = 0.99 * self.dt_ekf_avg_s + 0.01 * input;
        } else {
            self.dt_ekf_avg_s = input;
            self.seen_imu = true;
        }
        self.align.update(e);
        if !self.status.initialised {
            let Some(q) = self.align.tilt() else {
                return false;
            };
            self.initialise(cfg, q);
        }
        self.update_bias_inhibit(cfg, e);
        self.predict(cfg, e);
        true
    }

    /// EKF2's `predictCovariance` and `predictState`: the accelerometer
    /// noise of a clipped axis, or of every axis with bad vertical
    /// acceleration, is `BADACC_BIAS_PNOISE`; the terrain grows with
    /// `TERR_NOISE` and `TERR_GRAD`; the velocity is limited to `VEL_LIM`;
    /// the variance limits follow.
    fn predict(&mut self, cfg: &Config, e: &ImuEntry) {
        let mut noise = cfg.noise;
        let a = cfg.noise.acc_mps2.to_array();
        let mut acc = [0.0; 3];
        for k in 0..3 {
            acc[k] = if self.health.bad_acc_vertical || e.clip[k] {
                BADACC_BIAS_PNOISE_MPS2
            } else {
                a[k]
            };
        }
        noise.acc_mps2 = Vec3::from_array(acc);
        self.noise = noise;
        let v = self.d.x.vel_ned_mps();
        self.d.predict(&e.d, &noise, Inhibit::default());
        let t = Nominal::<N>::LAYOUT.terrain;
        let dt = e.d.dt_s;
        let sq = |x: f32| x * x;
        self.d.p[t][t] +=
            sq(dt * cfg.terr_noise_mps) + sq(dt * cfg.terr_grad) * (sq(v.x) + sq(v.y));
        limit_velocity(&mut self.d, cfg.vel_lim_mps);
        self.constrain_variances(cfg);
    }

    /// Tilt alignment done: state and covariance start (EKF2's
    /// `initialiseFilter`).
    fn initialise(&mut self, cfg: &Config, q: Quat) {
        self.d.x = crate::ekf::init::initial_state::<N>(q);
        self.d.p = crate::ekf::init::initial_covariance::<N>(cfg);
        self.status.initialised = true;
        self.align_seq = self.align_seq.wrapping_add(1);
    }

    /// The control unit: system flags, tilt monitor, the heading request,
    /// the GNSS control.
    pub(crate) fn unit_control(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
        if let Some(f) = q.flags.pop_first_older_than(e.t_us) {
            self.status.in_air = f.in_air;
            self.at_rest = f.at_rest;
            if f.gnd_effect {
                self.status.gnd_effect = true;
                self.time_last_gnd_effect_on_us = self.time_delayed_us;
            }
        }
        if !self.status.tilt_align {
            let tilt_var = self.d.p[0][0] + self.d.p[1][1];
            if tilt_var < crate::ekf::init::TILT_ALIGN_VAR_RAD2 {
                self.status.tilt_align = true;
            }
        }
        if let Some((yaw, var)) = q.yaw_request.take() {
            self.reset_yaw(yaw, var);
            self.status.yaw_align = true;
        }
        self.control_gnss(cfg, q, e);
    }

    /// The height unit: vertical accelerometer health, ground effect,
    /// barometer, GNSS height (its scalar queued), the reference fallback.
    pub(crate) fn unit_height(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
        self.check_vertical_accel_health(e);
        self.update_ground_effect();
        self.control_baro(cfg, q, e);
        self.control_gnss_hgt(cfg, q);
        self.height_ref_fallback(cfg);
    }

    /// Runs queued operations in order, at most `budget` scalar fusions
    /// (resets do not count).
    pub(crate) fn run_ops(&mut self, cfg: &Config, budget: u8) {
        let mut budget = budget;
        while let Some(op) = self.ops.peek() {
            if op.is_fusion() {
                if budget == 0 {
                    break;
                }
                budget -= 1;
            }
            let _ = self.ops.pop();
            self.run_gnss_op(cfg, op);
        }
    }

    /// The end of a period: the dead-reckoning status and validity, the
    /// heading observability for the next period.
    pub(crate) fn finish_period(&mut self, cfg: &Config) {
        self.update_dead_reckoning(cfg);
        self.update_vertical_dead_reckoning(cfg);
        // North-east aiding constrains the heading only when not at rest
        // (EKF2's `heading_observable`; yaw aiding is E5's).
        self.heading_observable = self.horizontal_aiding_active() && !self.at_rest;
        self.yaw_align_prev = self.status.yaw_align;
    }

    /// The correction after a period's last unit.
    pub(crate) fn correction(&mut self, seq: u32) -> Correction {
        let g = self.gnss;
        self.status.heading_observable = self.heading_observable;
        self.status.gnss_pos = g.fusing_pos;
        self.status.gnss_vel = g.fusing_vel;
        self.status.gnss_fault = g.fault;
        self.status.gnss_usable = g.usable;
        self.status.fake_pos = self.fake.fake_pos;
        self.status.valid_fake_pos = self.fake.valid_fake_pos;
        self.status.gnss_vel_innov_mps = g.vel.innovation;
        self.status.gnss_vel_test_ratio = g.vel.test_ratio;
        self.status.gnss_pos_innov_m = g.pos.innovation;
        self.status.gnss_pos_test_ratio = g.pos.test_ratio;
        self.status.origin = self.origin;
        let h0 = self.hgt_origin_m.unwrap_or(0.0);
        self.status.gnss_hgt = self.gnss_hgt.fusing;
        self.status.gnss_hgt_fault = self.gnss_hgt.fault;
        self.status.height_ref = self.height_ref;
        self.status.hgt_origin_m = self.hgt_origin_m;
        self.status.baro_bias_m = self.baro_bias.bias_m - h0;
        self.status.gnss_hgt_bias_m = self.gnss_hgt.bias.bias_m - h0;
        self.status.gnss_hgt_innov_m = self.gnss_hgt.aid.innovation;
        self.status.gnss_hgt_test_ratio = self.gnss_hgt.aid.test_ratio;
        self.status.vertical_dr_exceeded = self.vertical_dr_exceeded;
        let x = &self.d.x;
        self.status.accel_bias_inhibit = self.health.accel_bias_inhibit;
        self.status.bad_acc_vertical = self.health.bad_acc_vertical;
        self.status.bad_acc_clipping = self.health.bad_acc_clipping;
        self.status.faults = self.health.faults;
        self.status.pos_d_var_m2 = self.d.p[crate::ekf::state::POS + 2][crate::ekf::state::POS + 2];
        self.status.vel_d_var_m2s2 =
            self.d.p[crate::ekf::state::VEL + 2][crate::ekf::state::VEL + 2];
        Correction {
            seq,
            align_seq: self.align_seq,
            x: DelayedState {
                t_us: self.time_delayed_us,
                q: x.q,
                vel_ned_mps: x.vel_ned_mps(),
                pos_ned_m: x.pos_ned_m(),
                gyro_bias_rps: x.gyro_bias_rps(),
                accel_bias_mps2: x.accel_bias_mps2(),
            },
            dt_ekf_avg_s: self.dt_ekf_avg_s,
            resets: self.resets,
            status: self.status,
        }
    }

    /// `isTimedOut`: never set, or older than `timeout_us` at the horizon.
    #[must_use]
    pub fn timed_out(&self, t_us: u64, timeout_us: u64) -> bool {
        t_us == 0 || t_us + timeout_us < self.time_delayed_us
    }

    /// `isRecent`: set and newer than `interval_us` at the horizon.
    #[must_use]
    pub fn recent(&self, t_us: u64, interval_us: u64) -> bool {
        t_us != 0 && t_us + interval_us > self.time_delayed_us
    }
}
