// SPDX-License-Identifier: BSD-3-Clause
//! Barometer height fusion at the delayed horizon (ADR-0041 part 2,
//! "barometer"; part 8, decision 6), as EKF2 does it with the barometer as
//! the height reference (`EKF2_HGT_REF` 1, read 2026-11-24).
//!
//! **Queue.** A sample's height (ISA) enters the queue with its time less
//! `BARO_DELAY` and half the average filter period, if it is at least the
//! minimum observation interval after the newest entry (`filter.rs`). At
//! each period the newest entry at or before the horizon, and less than
//! 100 ms before it, is taken; older ones are dropped.
//!
//! **Each sample taken:** a low-pass of the height (0.09 s, as the
//! alignment filters) and a counter. The observation in the down axis is
//! `-(h - h0)` with `h0` the local origin's height (fixed when barometer
//! fusion first starts), variance `BARO_NOISE^2`; the innovation is the
//! predicted down position less the observation, its variance `P_dd + R`,
//! the gate `max(BARO_GATE, 1)` SD. With bad vertical acceleration a
//! rejected innovation is clipped to the gate and fused. **Ground
//! effect** (decision 6, EKF2's rule as it is): while the flag is set and
//! `GND_EFF_DZ` > 0, a negative innovation (the barometer reads low:
//! rotor wash raises the static pressure) is moved towards zero by `GND_EFF_DZ`: between 0 and
//! `-GND_EFF_DZ` it becomes 0, below it it is shifted up by `GND_EFF_DZ`.
//! The gate is decided before the dead zone. As the reference sensor the
//! barometer has no bias state (EKF2's bias estimator is inactive for the
//! reference).
//!
//! **Start:** with `BARO_CTRL` set, after more samples than the
//! observation queue's length, and with a push within 0.4 s
//! (`2 BARO_MAX_INTERVAL`): the height is reset to the measurement.
//! **Running:** fused every sample; if the height reset rule holds
//! (`health.rs`: bad vertical acceleration for 0.5 s or no height fusion
//! for 5 s) the height is reset to the filtered measurement and the
//! vertical velocity to zero (variance 10); otherwise after 5 s without a
//! fusion the barometer stops. No sample for 0.4 s also stops it.
//!
//! **Ground effect flag:** set by the land detector through the system
//! flags at the horizon; cleared on the ground, and 10 s after it was
//! last set (`GNDEFFECT_TIMEOUT`); the height-above-ground route of EKF2
//! needs a terrain estimate (a range finder), which E2 does not have.

use super::buffer::Stamped;
use super::filter::{Config, DelayedHalf, Queues};
use super::fuse::{Fusion, SparseRow};
use super::health::uncorrelate;
use super::imu::ImuEntry;
use super::init::{SENSOR_LPF_DT_S, SENSOR_LPF_TAU_S};
use super::state::{POS, VEL};

/// Longest expected interval between barometer samples, us (EKF2's
/// `BARO_MAX_INTERVAL`).
pub const BARO_MAX_INTERVAL_US: u64 = 200_000;
/// Time a height source may fail to fuse before a reset or a stop, us
/// (EKF2's `hgt_fusion_timeout_max`).
pub const HGT_FUSION_TIMEOUT_US: u64 = 5_000_000;
/// Longest the ground-effect flag stays without being set again, us
/// (EKF2's `GNDEFFECT_TIMEOUT`).
pub const GNDEFFECT_TIMEOUT_US: u64 = 10_000_000;

/// Barometric height (ISA, standard sea level), m; `None` for a pressure
/// that is not positive and finite. The same atmosphere as today's filter
/// and the simulator.
#[must_use]
pub fn pressure_height_m(pressure_pa: f32) -> Option<f32> {
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return None;
    }
    let h = (1.0 - libm::powf(pressure_pa / 101_325.0, 1.0 / 5.255_88)) / 2.255_77e-5;
    h.is_finite().then_some(h)
}

/// EKF2's ground-effect dead zone on a height innovation (module
/// documentation).
#[must_use]
pub fn ground_effect_dead_zone(innovation_m: f32, dead_zone_m: f32) -> f32 {
    if dead_zone_m <= 0.0 || innovation_m >= 0.0 {
        innovation_m
    } else if innovation_m <= -dead_zone_m {
        innovation_m + dead_zone_m
    } else {
        0.0
    }
}

/// One barometer height in the queue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BaroEntry {
    /// Time (delay applied), us.
    pub t_us: u64,
    /// Height above the ISA sea level, m.
    pub hgt_m: f32,
}

impl BaroEntry {
    /// Storage filler.
    pub const ZERO: Self = Self {
        t_us: 0,
        hgt_m: 0.0,
    };
}

impl Stamped for BaroEntry {
    fn t_us(&self) -> u64 {
        self.t_us
    }
}

/// The last innovation (EKF2's aid-source status).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AidStatus {
    /// Innovation, m (dead zone applied).
    pub innovation: f32,
    /// Innovation variance, m^2.
    pub innov_var: f32,
    /// Test ratio (before the dead zone).
    pub test_ratio: f32,
    /// Outside the gate.
    pub rejected: bool,
    /// Horizon time of the last fusion, us.
    pub time_last_fuse_us: u64,
}

/// Barometer control.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BaroControl {
    /// Samples taken since the start (0: the next one restarts the
    /// filter).
    pub counter: u32,
    /// Low-passed height, m.
    pub lpf_m: f32,
    /// Fused (EKF2's `baro_hgt`).
    pub fusing: bool,
    /// Declared faulty.
    pub fault: bool,
    /// The local origin's height, m (fixed at the first start).
    pub origin_hgt_m: Option<f32>,
    /// The last innovation.
    pub aid: AidStatus,
}

impl BaroControl {
    /// Nothing seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            counter: 0,
            lpf_m: 0.0,
            fusing: false,
            fault: false,
            origin_hgt_m: None,
            aid: AidStatus {
                innovation: 0.0,
                innov_var: 0.0,
                test_ratio: 0.0,
                rejected: false,
                time_last_fuse_us: 0,
            },
        }
    }
}

impl<const N: usize> DelayedHalf<N> {
    /// EKF2's `updateGroundEffect` without a terrain estimate.
    pub fn update_ground_effect(&mut self) {
        if self.status.in_air {
            if self.status.gnd_effect
                && self.timed_out(self.time_last_gnd_effect_on_us, GNDEFFECT_TIMEOUT_US)
            {
                self.status.gnd_effect = false;
            }
        } else {
            self.status.gnd_effect = false;
        }
    }

    /// Sets the down position to `pos_d_m` with variance `var` (EKF2's
    /// `resetAltitudeTo`), recording the delta.
    pub fn reset_pos_d(&mut self, pos_d_m: f32, var: f32) {
        let i = POS + 2;
        let old = self.d.x.x[i];
        self.d.x.x[i] = pos_d_m;
        uncorrelate(&mut self.d.p, i, var.max(1e-4));
        let r = &mut self.resets;
        r.pos_d_count = r.pos_d_count.wrapping_add(1);
        r.pos_d_last_m = pos_d_m - old;
        r.pos_d_sum_m += pos_d_m - old;
    }

    /// Sets the down velocity to `vel_d_mps` with variance `var` (EKF2's
    /// `resetVerticalVelocityTo`): the height is uncorrelated too.
    pub fn reset_vel_d(&mut self, vel_d_mps: f32, var: f32) {
        let i = VEL + 2;
        let old = self.d.x.x[i];
        self.d.x.x[i] = vel_d_mps;
        uncorrelate(&mut self.d.p, i, var.max(1e-4));
        let pz = self.d.p[POS + 2][POS + 2];
        uncorrelate(&mut self.d.p, POS + 2, pz);
        let r = &mut self.resets;
        r.vel_d_count = r.vel_d_count.wrapping_add(1);
        r.vel_d_last_mps = vel_d_mps - old;
        r.vel_d_sum_mps += vel_d_mps - old;
    }

    fn stop_baro(&mut self) {
        self.baro.fusing = false;
        self.status.baro_hgt = false;
    }

    /// EKF2's `controlBaroHeightFusion` (module documentation).
    pub fn control_baro(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
        let sample_recent = q.baro_last_push_us != 0
            && q.baro_last_push_us + 2 * BARO_MAX_INTERVAL_US > q.time_latest_us;
        let Some(s) = q.baro.pop_first_older_than(e.t_us) else {
            if self.baro.fusing && !sample_recent {
                self.stop_baro();
            }
            return;
        };
        let meas = s.hgt_m;
        let var = cfg.baro_noise_m * cfg.baro_noise_m;
        let valid = meas.is_finite() && var.is_finite();
        let b = &mut self.baro;
        if valid {
            if b.counter == 0 {
                b.lpf_m = meas;
                b.counter = 1;
                b.fault = false;
            } else {
                let k = SENSOR_LPF_DT_S / (SENSOR_LPF_TAU_S + SENSOR_LPF_DT_S);
                b.lpf_m += k * (meas - b.lpf_m);
                b.counter = b.counter.saturating_add(1);
            }
        }
        // Innovation in the down axis (EKF2's sign: predicted less
        // observed).
        let h0 = b.origin_hgt_m.unwrap_or(meas);
        let obs = -(meas - h0);
        let pz = self.d.p[POS + 2][POS + 2];
        let mut innov = self.d.x.x[POS + 2] - obs;
        let innov_var = pz + var;
        let gate = cfg.baro_gate_sd.max(1.0);
        let test_ratio = innov * innov / (gate * gate * innov_var);
        let mut rejected = test_ratio.is_nan() || test_ratio > 1.0;
        if self.health.bad_acc_vertical && rejected {
            let lim = gate * libm::sqrtf(innov_var);
            innov = innov.clamp(-lim, lim);
            rejected = false;
        }
        if self.status.gnd_effect {
            innov = ground_effect_dead_zone(innov, cfg.gnd_eff_dz_m);
        }
        let b = &mut self.baro;
        b.aid.innovation = innov;
        b.aid.innov_var = innov_var;
        b.aid.test_ratio = test_ratio;
        b.aid.rejected = rejected;
        self.status.baro_innov_m = innov;
        self.status.baro_innov_var_m2 = innov_var;
        self.status.baro_test_ratio = test_ratio;

        let obs_len = u32::try_from(q.baro.len_max()).unwrap_or(u32::MAX);
        let continuing = cfg.baro_ctrl && valid && b.counter > obs_len && !b.fault;
        let starting = continuing && sample_recent;
        if self.baro.fusing {
            if !continuing {
                self.stop_baro();
                return;
            }
            if !rejected {
                let h = SparseRow::new(&[(POS + 2, 1.0)]);
                if let Fusion::Applied { .. } =
                    self.fuse_checked(cfg, &h, innov, var, f32::INFINITY)
                {
                    self.baro.aid.time_last_fuse_us = self.time_delayed_us;
                    self.time_last_hgt_fuse_us = self.time_delayed_us;
                }
            }
            let failing = self.timed_out(self.baro.aid.time_last_fuse_us, HGT_FUSION_TIMEOUT_US);
            if self.height_reset_required(HGT_FUSION_TIMEOUT_US) {
                let h0 = self.baro.origin_hgt_m.unwrap_or(self.baro.lpf_m);
                self.reset_pos_d(-(self.baro.lpf_m - h0), var);
                // No other vertical velocity source in E2.
                self.reset_vel_d(0.0, 10.0);
                self.baro.aid.innovation = 0.0;
                self.baro.aid.time_last_fuse_us = self.time_delayed_us;
            } else if failing {
                self.stop_baro();
                // Another height source still fusing would make the
                // barometer faulty; E2 has none.
                if self.recent(self.time_last_hgt_fuse_us, HGT_FUSION_TIMEOUT_US) {
                    self.baro.fault = true;
                    self.status.baro_fault = true;
                }
            }
        } else if starting {
            // Height reference: reset the height to the measurement.
            let h0 = *self.baro.origin_hgt_m.get_or_insert(meas);
            self.reset_pos_d(-(meas - h0), var);
            self.baro.aid.innovation = 0.0;
            self.baro.aid.time_last_fuse_us = self.time_delayed_us;
            self.baro.fusing = true;
            self.status.baro_hgt = true;
        }
    }
}
