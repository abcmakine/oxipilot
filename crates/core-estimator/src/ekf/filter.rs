// SPDX-License-Identifier: BSD-3-Clause
//! The filter assembled behind the boundary of ADR-0041 part 6: the
//! current half ([`Current`]: down-sampler, output predictor), the delayed
//! half ([`DelayedHalf`]: state, covariance, control), and the only three
//! things that cross between them: the IMU queue and the observation
//! queues ([`Queues`], current to delayed) and the [`Correction`]
//! (delayed to current). Neither half reads the other's fields; [`Ekf`]
//! owns all four and makes the calls.
//!
//! **Calls** (part 6): [`Ekf::on_imu`] every IMU sample;
//! [`Ekf::push_baro`] and [`Ekf::push_flags`] when a sample arrives;
//! [`Ekf::run_delayed_unit`] at most once per step; [`Ekf::output`] and
//! [`Ekf::status`] every step.
//!
//! **Schedule.** The delayed half starts a period when the IMU queue
//! holds the horizon's length of entries (`max(2, ceil(DELAY_MAX /
//! PREDICT_US))`, 20 at the defaults): the oldest entry is taken, and its
//! time is the fusion horizon. A period is a fixed list of units in EKF2's
//! order, one unit per call: in E2 [`Unit::Predict`] (alignment, bias
//! inhibition, the state and covariance prediction) and [`Unit::Control`]
//! (system flags, the tilt-alignment monitor, the height: vertical
//! accelerometer health, ground effect, barometer). After the last unit
//! the correction is written. When the units of a period run late, the
//! queue grows past the horizon; the excess at a period's start is the
//! time slip (EKF2's `time_slip`, here in queue entries times the period).

use super::Delayed;
use super::baro::{BaroControl, BaroEntry, pressure_height_m};
use super::buffer::{BUFFER_LEN, Ring, Stamped};
use super::covariance::Inhibit;
use super::covariance::Noise;
use super::health::{BADACC_BIAS_PNOISE_MPS2, FilterFaults, Health, limit_velocity};
use super::imu::{DownSampler, ImuEntry, ImuInput};
use super::init::Alignment;
use super::output::{DelayedState, OutputPredictor, OutputSample};
use super::state::Nominal;
use core_types::{Quat, Vec3};

/// Which sensor is the height reference (`EKF2_HGT_REF`). E2 implements
/// the barometer, EKF2's default.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeightRef {
    /// Barometer (`EKF2_HGT_REF` 1).
    Baro,
}

/// The filter's settings, EKF2's names in the field documentation and
/// EKF2's defaults in [`Config::EKF2`] (DL69). Parameters arrive in E7.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Config {
    /// `EKF2_PREDICT_US`, us.
    pub predict_us: u32,
    /// `EKF2_DELAY_MAX`, ms.
    pub delay_max_ms: f32,
    /// `EKF2_TAU_VEL`, s.
    pub tau_vel_s: f32,
    /// `EKF2_TAU_POS`, s.
    pub tau_pos_s: f32,
    /// `EKF2_VEL_LIM`, m/s.
    pub vel_lim_mps: f32,
    /// `EKF2_ANGERR_INIT`, rad.
    pub angerr_init_rad: f32,
    /// `EKF2_GBIAS_INIT`, rad/s.
    pub gbias_init_rps: f32,
    /// `EKF2_ABIAS_INIT`, m/s^2.
    pub abias_init_mps2: f32,
    /// `EKF2_GYR_B_LIM`, rad/s.
    pub gyr_b_lim_rps: f32,
    /// `EKF2_ABL_LIM`, m/s^2.
    pub abl_lim_mps2: f32,
    /// `EKF2_ABL_ACCLIM`, m/s^2.
    pub abl_acclim_mps2: f32,
    /// `EKF2_ABL_GYRLIM`, rad/s.
    pub abl_gyrlim_rps: f32,
    /// `EKF2_ABL_TAU`, s.
    pub abl_tau_s: f32,
    /// `EKF2_IMU_CTRL` bits: 1 gyro bias, 2 accelerometer bias, 4 gravity
    /// vector.
    pub imu_ctrl: u8,
    /// `EKF2_BARO_CTRL`.
    pub baro_ctrl: bool,
    /// `EKF2_BARO_NOISE`, m.
    pub baro_noise_m: f32,
    /// `EKF2_BARO_GATE`, SD.
    pub baro_gate_sd: f32,
    /// `EKF2_BARO_DELAY`, ms.
    pub baro_delay_ms: f32,
    /// `EKF2_GND_EFF_DZ`, m.
    pub gnd_eff_dz_m: f32,
    /// `EKF2_GND_MAX_HGT`, m.
    pub gnd_max_hgt_m: f32,
    /// `EKF2_HGT_REF`.
    pub hgt_ref: HeightRef,
    /// `EKF2_GPS_P_NOISE`, m (initial horizontal position variance).
    pub gps_p_noise_m: f32,
    /// `EKF2_GPS_V_NOISE`, m/s (initial velocity variance).
    pub gps_v_noise_mps: f32,
    /// `EKF2_MAG_NOISE`, gauss (initial field variances, their cap).
    pub mag_noise_gauss: f32,
    /// `EKF2_HEAD_NOISE`, rad (largest yaw variance while the heading is
    /// not observable).
    pub head_noise_rad: f32,
    /// `EKF2_MIN_RNG`, m (initial terrain variance).
    pub min_rng_m: f32,
    /// `EKF2_TERR_NOISE`, m/s.
    pub terr_noise_mps: f32,
    /// `EKF2_TERR_GRAD`, m/m.
    pub terr_grad: f32,
    /// The IMU and bias process noise.
    pub noise: Noise,
}

impl Config {
    /// EKF2's defaults.
    pub const EKF2: Self = Self {
        predict_us: 10_000,
        delay_max_ms: 200.0,
        tau_vel_s: 0.25,
        tau_pos_s: 0.25,
        vel_lim_mps: 100.0,
        angerr_init_rad: 0.1,
        gbias_init_rps: 0.1,
        abias_init_mps2: 0.2,
        gyr_b_lim_rps: 0.15,
        abl_lim_mps2: 0.4,
        abl_acclim_mps2: 25.0,
        abl_gyrlim_rps: 3.0,
        abl_tau_s: 0.5,
        imu_ctrl: 7,
        baro_ctrl: true,
        baro_noise_m: 3.5,
        baro_gate_sd: 5.0,
        baro_delay_ms: 0.0,
        gnd_eff_dz_m: 4.0,
        gnd_max_hgt_m: 0.5,
        hgt_ref: HeightRef::Baro,
        gps_p_noise_m: 0.5,
        gps_v_noise_mps: 0.3,
        mag_noise_gauss: 0.05,
        head_noise_rad: 0.3,
        min_rng_m: 0.01,
        terr_noise_mps: 5.0,
        terr_grad: 0.5,
        noise: Noise::EKF2,
    };

    /// The filter period, s.
    #[must_use]
    #[allow(clippy::cast_precision_loss, reason = "a period in us fits")]
    pub fn period_s(&self) -> f32 {
        self.predict_us as f32 * 1e-6
    }

    /// The IMU queue length, the fusion horizon in periods: EKF2's
    /// `max(2, ceil(DELAY_MAX / period))`, at most the storage.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a small positive count"
    )]
    pub fn imu_buffer_len(&self) -> usize {
        let period_ms = self.period_s() * 1e3;
        let n = if period_ms > 0.0 {
            libm::ceilf(self.delay_max_ms / period_ms) as usize
        } else {
            2
        };
        n.clamp(2, BUFFER_LEN)
    }

    /// The observation queue length: EKF2's `round(1.5 DELAY_MAX /
    /// period)`, no longer than the IMU queue.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a small positive count"
    )]
    pub fn obs_buffer_len(&self) -> usize {
        let period_ms = self.period_s() * 1e3;
        let n = if period_ms > 0.0 {
            libm::roundf(1.5 * self.delay_max_ms / period_ms) as usize
        } else {
            2
        };
        n.clamp(2, self.imu_buffer_len())
    }
}

/// System flags at a time (EKF2's `systemFlagUpdate`, the part E2 uses):
/// an observation queue entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlagsEntry {
    /// Time, us.
    pub t_us: u64,
    /// The land detector says airborne.
    pub in_air: bool,
    /// The land detector says the vehicle is in ground effect.
    pub gnd_effect: bool,
}

impl FlagsEntry {
    /// Storage filler.
    pub const ZERO: Self = Self {
        t_us: 0,
        in_air: false,
        gnd_effect: false,
    };
}

impl Stamped for FlagsEntry {
    fn t_us(&self) -> u64 {
        self.t_us
    }
}

/// Current half to delayed half: the IMU queue and the observation
/// queues, with the push times the delayed half's start conditions read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Queues {
    /// Down-sampled IMU periods.
    pub imu: Ring<ImuEntry, BUFFER_LEN>,
    /// Barometer heights.
    pub baro: Ring<BaroEntry, BUFFER_LEN>,
    /// System flags.
    pub flags: Ring<FlagsEntry, BUFFER_LEN>,
    /// Time of the newest IMU sample, us.
    pub time_latest_us: u64,
    /// Current time of the last barometer push, us (0: none).
    pub baro_last_push_us: u64,
    /// IMU periods lost because the queue was full.
    pub imu_dropped: u32,
}

/// Reset counters and the summed deltas, as EKF2 reports them (part 8,
/// decision 4): the output predictor follows a reset by the delta.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Resets {
    /// Height (down position) resets.
    pub pos_d_count: u32,
    /// Sum of every height reset's delta, m.
    pub pos_d_sum_m: f32,
    /// Delta of the last height reset, m.
    pub pos_d_last_m: f32,
    /// Vertical velocity resets.
    pub vel_d_count: u32,
    /// Sum of every vertical velocity reset's delta, m/s.
    pub vel_d_sum_mps: f32,
    /// Delta of the last vertical velocity reset, m/s.
    pub vel_d_last_mps: f32,
}

/// What the delayed half reports (the status layer's delayed part).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DelayedStatus {
    /// The filter has aligned its tilt and runs.
    pub initialised: bool,
    /// EKF2's `tilt_align`: tilt variance below (3 deg)^2.
    pub tilt_align: bool,
    /// Barometer height is fused.
    pub baro_hgt: bool,
    /// The barometer is declared faulty.
    pub baro_fault: bool,
    /// Ground-effect dead zone active.
    pub gnd_effect: bool,
    /// Airborne (from the system flags).
    pub in_air: bool,
    /// EKF2's `bad_acc_vertical`.
    pub bad_acc_vertical: bool,
    /// EKF2's `bad_acc_clipping`.
    pub bad_acc_clipping: bool,
    /// Accelerometer bias learning inhibited, per body axis.
    pub accel_bias_inhibit: [bool; 3],
    /// Barometer innovation, m (after the dead zone).
    pub baro_innov_m: f32,
    /// Barometer innovation variance, m^2.
    pub baro_innov_var_m2: f32,
    /// Barometer test ratio.
    pub baro_test_ratio: f32,
    /// Numerical faults caught (EKF2's `filter_fault_flags` events).
    pub faults: FilterFaults,
    /// Time slip, us: queue entries past the horizon at the last start.
    pub time_slip_us: u64,
    /// Periods that started late.
    pub slipped_periods: u32,
    /// Variance of the height, m^2.
    pub pos_d_var_m2: f32,
    /// Variance of the vertical velocity, (m/s)^2.
    pub vel_d_var_m2s2: f32,
}

/// Delayed half to current half: the delayed state of the last completed
/// period, written after its last unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Correction {
    /// Incremented on every write (0: none yet).
    pub seq: u32,
    /// Incremented when the filter aligned.
    pub align_seq: u32,
    /// The delayed state and its horizon time.
    pub x: DelayedState,
    /// EKF2's average filter period, s.
    pub dt_ekf_avg_s: f32,
    /// Reset counters and deltas.
    pub resets: Resets,
    /// The delayed half's status.
    pub status: DelayedStatus,
}

/// The current half.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Current {
    /// The down-sampler.
    pub down: DownSampler,
    /// The output predictor.
    pub out: OutputPredictor,
    /// Minimum interval between observations, us (EKF2's
    /// `_min_obs_interval_us`).
    pub min_obs_interval_us: u64,
    /// The last correction applied.
    applied_seq: u32,
    applied_align_seq: u32,
    applied_pos_d_sum_m: f32,
    applied_vel_d_sum_mps: f32,
    /// An IMU sample has arrived (EKF2's interface initialisation).
    started: bool,
}

/// The units of a period, in EKF2's order (part 6); later packages insert
/// their sources at their places.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// Nothing to do: no period is due.
    Idle,
    /// Alignment, bias inhibition, state and covariance prediction.
    Predict,
    /// System flags, the tilt monitor, the height sources.
    Control,
}

/// The delayed half.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DelayedHalf<const N: usize> {
    /// State and covariance at the horizon.
    pub d: Delayed<N>,
    /// The alignment filters.
    pub align: Alignment,
    /// Barometer control.
    pub baro: BaroControl,
    /// Health checks and bias inhibition.
    pub health: Health,
    /// Process noise of the current period (accelerometer axes inflated).
    pub noise: Noise,
    /// The status reported.
    pub status: DelayedStatus,
    /// Reset counters.
    pub resets: Resets,
    /// The period in progress and the next unit's index.
    period: Option<(ImuEntry, u8)>,
    /// The first period has been seen.
    seen_imu: bool,
    /// EKF2's `_dt_ekf_avg`, s.
    pub dt_ekf_avg_s: f32,
    /// The horizon time, us.
    pub time_delayed_us: u64,
    /// Time the last height source fused, us (0: never).
    pub time_last_hgt_fuse_us: u64,
    /// Time ground effect was last reported, us.
    pub time_last_gnd_effect_on_us: u64,
    /// EKF2's `heading_observable` (false until yaw aiding exists, E5).
    pub heading_observable: bool,
    /// Incremented when the filter aligned.
    align_seq: u32,
}

/// The output at the current time (the filtered layer's source).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Output {
    /// Time of the output (current), us.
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

/// The status layer (the part E2 has).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Status {
    /// The delayed half's status of the last correction.
    pub delayed: DelayedStatus,
    /// Reset counters and deltas of the last correction.
    pub resets: Resets,
    /// The output predictor's tracking errors: attitude (rad), velocity
    /// (m/s), position (m).
    pub tracking_error: [f32; 3],
    /// IMU periods lost because the queue was full.
    pub imu_dropped: u32,
}

/// The filter: both halves, the queues and the correction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ekf<const N: usize> {
    /// The settings.
    pub cfg: Config,
    /// The current half.
    pub current: Current,
    /// The queues.
    pub queues: Queues,
    /// The delayed half.
    pub delayed: DelayedHalf<N>,
    /// The correction.
    pub correction: Correction,
}

impl<const N: usize> Ekf<N> {
    /// A filter with the settings `cfg`, not aligned.
    #[must_use]
    pub fn new(cfg: Config) -> Self {
        let obs_len = cfg.obs_buffer_len();
        Self {
            cfg,
            current: Current {
                down: DownSampler::new(cfg.predict_us),
                out: OutputPredictor::EMPTY,
                min_obs_interval_us: 0,
                applied_seq: 0,
                applied_align_seq: 0,
                applied_pos_d_sum_m: 0.0,
                applied_vel_d_sum_mps: 0.0,
                started: false,
            },
            queues: Queues {
                // The horizon plus room for periods that start late.
                imu: Ring::new(ImuEntry::ZERO, BUFFER_LEN),
                baro: Ring::new(BaroEntry::ZERO, obs_len),
                flags: Ring::new(FlagsEntry::ZERO, obs_len),
                time_latest_us: 0,
                baro_last_push_us: 0,
                imu_dropped: 0,
            },
            delayed: DelayedHalf {
                d: Delayed::zero(),
                align: Alignment::new(),
                baro: BaroControl::new(),
                health: Health::new(),
                noise: cfg.noise,
                status: DelayedStatus::default(),
                resets: Resets::default(),
                period: None,
                seen_imu: false,
                dt_ekf_avg_s: 0.010,
                time_delayed_us: 0,
                time_last_hgt_fuse_us: 0,
                time_last_gnd_effect_on_us: 0,
                heading_observable: false,
                align_seq: 0,
            },
            correction: Correction {
                seq: 0,
                align_seq: 0,
                x: DelayedState::ZERO,
                dt_ekf_avg_s: 0.010,
                resets: Resets::default(),
                status: DelayedStatus::default(),
            },
        }
    }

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
    /// observations are.
    pub fn push_flags(&mut self, t_us: u64, in_air: bool, gnd_effect: bool) {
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
            });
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
        }
    }

    // ---- delayed half ----

    /// Runs one unit of the delayed half (at most once per step).
    pub fn run_delayed_unit(&mut self) -> Unit {
        let cfg = self.cfg;
        let dh = &mut self.delayed;
        let q = &mut self.queues;
        let (entry, unit) = match dh.period {
            Some(p) => p,
            None => {
                let horizon = cfg.imu_buffer_len();
                if q.imu.len() < horizon {
                    return Unit::Idle;
                }
                let excess = (q.imu.len() - horizon) as u64;
                dh.status.time_slip_us = excess * u64::from(cfg.predict_us);
                if excess > 0 {
                    dh.status.slipped_periods = dh.status.slipped_periods.saturating_add(1);
                }
                let Some(e) = q.imu.pop_oldest() else {
                    return Unit::Idle;
                };
                (e, 0)
            }
        };
        match unit {
            0 => {
                dh.time_delayed_us = entry.t_us;
                if dh.unit_predict(&cfg, &entry) {
                    dh.period = Some((entry, 1));
                } else {
                    dh.period = None;
                }
                Unit::Predict
            }
            _ => {
                dh.unit_control(&cfg, q, &entry);
                dh.period = None;
                self.correction = dh.correction(self.correction.seq.wrapping_add(1));
                Unit::Control
            }
        }
    }
}

impl<const N: usize> DelayedHalf<N> {
    /// EKF2's `update` up to the prediction; `false` ends the period
    /// without a correction (zero data, or not aligned yet).
    fn unit_predict(&mut self, cfg: &Config, e: &ImuEntry) -> bool {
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
        self.d.x = super::init::initial_state::<N>(q);
        self.d.p = super::init::initial_covariance::<N>(cfg);
        self.status.initialised = true;
        self.align_seq = self.align_seq.wrapping_add(1);
    }

    /// The control unit: system flags, tilt monitor, height.
    fn unit_control(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
        if let Some(f) = q.flags.pop_first_older_than(e.t_us) {
            self.status.in_air = f.in_air;
            if f.gnd_effect {
                self.status.gnd_effect = true;
                self.time_last_gnd_effect_on_us = self.time_delayed_us;
            }
        }
        if !self.status.tilt_align {
            let tilt_var = self.d.p[0][0] + self.d.p[1][1];
            if tilt_var < super::init::TILT_ALIGN_VAR_RAD2 {
                self.status.tilt_align = true;
            }
        }
        self.check_vertical_accel_health(e);
        self.update_ground_effect();
        self.control_baro(cfg, q, e);
        self.heading_observable = false;
    }

    /// The correction after a period's last unit.
    fn correction(&mut self, seq: u32) -> Correction {
        let x = &self.d.x;
        self.status.accel_bias_inhibit = self.health.accel_bias_inhibit;
        self.status.bad_acc_vertical = self.health.bad_acc_vertical;
        self.status.bad_acc_clipping = self.health.bad_acc_clipping;
        self.status.faults = self.health.faults;
        self.status.pos_d_var_m2 = self.d.p[super::state::POS + 2][super::state::POS + 2];
        self.status.vel_d_var_m2s2 = self.d.p[super::state::VEL + 2][super::state::VEL + 2];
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
