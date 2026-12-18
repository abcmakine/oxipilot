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
//! [`Ekf::push_baro`], [`Ekf::push_gnss`] and [`Ekf::push_flags`] (or
//! [`Ekf::push_system_flags`]) when a sample arrives;
//! [`Ekf::run_delayed_unit`] at most once per step; [`Ekf::output`] and
//! [`Ekf::status`] every step.
//!
//! **Schedule.** The delayed half starts a period when the IMU queue
//! holds the horizon's length of entries (`max(2, ceil(DELAY_MAX /
//! PREDICT_US))`, 20 at the defaults): the oldest entry is taken, and its
//! time is the fusion horizon. A period is a list of units in EKF2's
//! order, one unit per call: [`Unit::Predict`] (alignment, bias
//! inhibition, the state and covariance prediction), [`Unit::Control`]
//! (system flags, the tilt-alignment monitor, the heading request, the
//! GNSS control, E3) and [`Unit::Height`] (vertical accelerometer health,
//! ground effect, barometer, then fake position). A stage that queues
//! scalar fusions runs at most [`Config::fusions_per_unit`] of them in its
//! own unit and the rest in [`Unit::Fuse`] units before the next stage
//! (ADR-0041, E3 notes). After the last unit the correction is written.
//! When the units of a period run late, the queue grows past the horizon;
//! the excess at a period's start is the time slip (EKF2's `time_slip`,
//! here in queue entries times the period).
//!
//! **GNSS** ([`Ekf::push_gnss`]): PX4's quality checks run on the sample
//! in the current half, which queues it with the result (`checks.rs`,
//! `gnss.rs`). [`Ekf::align_yaw`] gives the heading until E5.

use super::Delayed;
use super::aiding::{AccuracyTest, FakePos};
use super::baro::{BaroControl, BaroEntry, pressure_height_m};
use super::buffer::{BUFFER_LEN, Ring, Stamped};
use super::checks::{CHECK_SACC, CheckConfig, CheckContext, GnssChecks, GnssInput};
use super::covariance::Inhibit;
use super::covariance::Noise;
use super::gnss::{GnssControl, GnssEntry, GnssMode, Ops};
use super::gnss_hgt::GnssHgtControl;
use super::health::{BADACC_BIAS_PNOISE_MPS2, FilterFaults, Health, limit_velocity};
use super::hgt_bias::HeightBias;
use super::imu::{DownSampler, ImuEntry, ImuInput};
use super::init::Alignment;
use super::output::{DelayedState, OutputPredictor, OutputSample};
use super::state::Nominal;
use core_math::QuatExt;
use core_types::geo::LocalOrigin;
use core_types::{Quat, Vec3};

mod config;
mod current;
mod delayed;

pub use config::{Config, HeightRef};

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
    /// The land detector says the vehicle is at rest.
    pub at_rest: bool,
}

impl FlagsEntry {
    /// Storage filler.
    pub const ZERO: Self = Self {
        t_us: 0,
        in_air: false,
        gnd_effect: false,
        at_rest: false,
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
    /// GNSS samples.
    pub gnss: Ring<GnssEntry, BUFFER_LEN>,
    /// Current time of the last GNSS push, us (0: none).
    pub gnss_last_push_us: u64,
    /// A heading for the filter to take (yaw, rad, and its variance), until
    /// the magnetometer's yaw alignment exists (E5, DL146).
    pub yaw_request: Option<(f32, f32)>,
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
    /// Horizontal position resets.
    pub pos_ne_count: u32,
    /// Sum of every horizontal position reset's delta, north and east, m.
    pub pos_ne_sum_m: [f32; 2],
    /// Delta of the last horizontal position reset, m.
    pub pos_ne_last_m: [f32; 2],
    /// Horizontal velocity resets.
    pub vel_ne_count: u32,
    /// Sum of every horizontal velocity reset's delta, m/s.
    pub vel_ne_sum_mps: [f32; 2],
    /// Delta of the last horizontal velocity reset, m/s.
    pub vel_ne_last_mps: [f32; 2],
    /// Yaw resets.
    pub yaw_count: u32,
    /// Sum of every yaw reset's delta, rad.
    pub yaw_sum_rad: f32,
    /// Delta of the last yaw reset, rad.
    pub yaw_last_rad: f32,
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
    /// EKF2's `yaw_align`.
    pub yaw_align: bool,
    /// EKF2's `heading_observable`.
    pub heading_observable: bool,
    /// EKF2's `gnss_pos`: GNSS horizontal position fused.
    pub gnss_pos: bool,
    /// EKF2's `gnss_vel`: GNSS velocity fused.
    pub gnss_vel: bool,
    /// EKF2's `gnss_fault`.
    pub gnss_fault: bool,
    /// The last GNSS sample taken passed the quality checks.
    pub gnss_usable: bool,
    /// EKF2's `fake_pos`.
    pub fake_pos: bool,
    /// EKF2's `valid_fake_pos`.
    pub valid_fake_pos: bool,
    /// EKF2's `inertial_dead_reckoning`.
    pub inertial_dead_reckoning: bool,
    /// The dead-reckoning time (`NOAID_TOUT`) is exceeded.
    pub dead_reckoning_exceeded: bool,
    /// The horizontal position is valid (aiding, `NOAID_TOUT`, the
    /// accuracy test).
    pub horizontal_position_valid: bool,
    /// The horizontal velocity is valid (likewise).
    pub horizontal_velocity_valid: bool,
    /// The horizontal position is valid and the origin is set.
    pub global_position_valid: bool,
    /// Horizontal position accuracy, m (EKF2's `eph`).
    pub eph_m: f32,
    /// Horizontal velocity accuracy, m/s (EKF2's `evh`).
    pub evh_mps: f32,
    /// GNSS velocity innovations, m/s.
    pub gnss_vel_innov_mps: [f32; 3],
    /// GNSS velocity test ratios.
    pub gnss_vel_test_ratio: [f32; 3],
    /// GNSS position innovations, m.
    pub gnss_pos_innov_m: [f32; 2],
    /// GNSS position test ratios.
    pub gnss_pos_test_ratio: [f32; 2],
    /// The local origin (fixed by the first GNSS position reset).
    pub origin: Option<LocalOrigin>,
    /// GNSS height is fused (EKF2's `gps_hgt`).
    pub gnss_hgt: bool,
    /// GNSS height was refused for the height timeout and may not be
    /// reset to (EKF2's `gnss_hgt_fault`).
    pub gnss_hgt_fault: bool,
    /// The height reference in use (`None`: none fuses).
    pub height_ref: Option<HeightRef>,
    /// The height origin's altitude in the reference's scale, m (EKF2's
    /// `_local_origin_alt`; `None` until a reference initialised it).
    pub hgt_origin_m: Option<f32>,
    /// The barometer's bias in EKF2's frame (its reading less the
    /// altitude), m.
    pub baro_bias_m: f32,
    /// The GNSS height bias in EKF2's frame, m.
    pub gnss_hgt_bias_m: f32,
    /// GNSS height innovation, m.
    pub gnss_hgt_innov_m: f32,
    /// GNSS height test ratio.
    pub gnss_hgt_test_ratio: f32,
    /// EKF2's `_vertical_position_deadreckon_time_exceeded`.
    pub vertical_dr_exceeded: bool,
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
    applied_pos_ne_sum_m: [f32; 2],
    applied_vel_ne_sum_mps: [f32; 2],
    applied_yaw_sum_rad: f32,
    /// An IMU sample has arrived (EKF2's interface initialisation).
    started: bool,
    /// The GNSS quality checks (PX4 runs them before EKF2).
    pub gnss_checks: GnssChecks,
}

/// The units of a period, in EKF2's order (part 6); later packages insert
/// their sources at their places.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    /// Nothing to do: no period is due.
    Idle,
    /// Alignment, bias inhibition, state and covariance prediction.
    Predict,
    /// System flags, the tilt monitor, the heading request, the GNSS
    /// control (and the first queued scalars).
    Control,
    /// Queued scalar fusions and resets (GNSS, fake position).
    Fuse,
    /// The height sources (vertical accelerometer health, ground effect,
    /// barometer), then fake position and, when nothing is left queued,
    /// the dead-reckoning status and the correction.
    Height,
}

/// Stages of a period (the units of [`Unit`] in EKF2's order).
const STAGE_PREDICT: u8 = 0;
const STAGE_CONTROL: u8 = 1;
const STAGE_HEIGHT: u8 = 2;
const STAGE_END: u8 = 3;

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
    /// EKF2's `heading_observable`: north-east aiding while not at rest
    /// (yaw aiding arrives with E5).
    pub heading_observable: bool,
    /// Incremented when the filter aligned.
    align_seq: u32,
    /// GNSS control.
    pub gnss: GnssControl,
    /// Fake position.
    pub fake: FakePos,
    /// Operations queued for the period's units.
    pub ops: Ops,
    /// The local origin.
    pub origin: Option<LocalOrigin>,
    /// Horizon time of the last horizontal velocity fusion or reset, us.
    pub time_last_hor_vel_fuse_us: u64,
    /// Horizon time of the last horizontal position fusion or reset, us.
    pub time_last_hor_pos_fuse_us: u64,
    /// EKF2's `_time_last_horizontal_aiding`, us.
    pub time_last_horizontal_aiding_us: u64,
    /// Horizon time of the last heading reset, us.
    pub time_last_heading_fuse_us: u64,
    /// EKF2's `_horizontal_deadreckon_time_exceeded`.
    pub dr_exceeded: bool,
    /// `yaw_align` at the end of the previous period.
    pub yaw_align_prev: bool,
    /// At rest (from the system flags).
    pub at_rest: bool,
    /// The horizontal position accuracy test.
    pub pos_accuracy: AccuracyTest,
    /// The horizontal velocity accuracy test.
    pub vel_accuracy: AccuracyTest,
    /// GNSS height control.
    pub gnss_hgt: GnssHgtControl,
    /// The barometer's bias.
    pub baro_bias: HeightBias,
    /// The height reference in use (EKF2's `_height_sensor_ref`; `None`
    /// is EKF2's `UNKNOWN`).
    pub height_ref: Option<HeightRef>,
    /// EKF2's `_local_origin_alt`, m (module `gnss_hgt.rs`).
    pub hgt_origin_m: Option<f32>,
    /// EKF2's `_time_last_v_pos_aiding`, us.
    pub time_last_v_pos_aiding_us: u64,
    /// EKF2's `_vertical_position_deadreckon_time_exceeded`.
    pub vertical_dr_exceeded: bool,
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
    /// Enabled strict GNSS checks that failed on the last sample.
    pub gnss_check_fail_flags: u16,
    /// The last GNSS sample passed the checks.
    pub gnss_checks_passed: bool,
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
                applied_pos_ne_sum_m: [0.0; 2],
                applied_vel_ne_sum_mps: [0.0; 2],
                applied_yaw_sum_rad: 0.0,
                started: false,
                gnss_checks: GnssChecks::new(),
            },
            queues: Queues {
                // The horizon plus room for periods that start late.
                imu: Ring::new(ImuEntry::ZERO, BUFFER_LEN),
                baro: Ring::new(BaroEntry::ZERO, obs_len),
                flags: Ring::new(FlagsEntry::ZERO, obs_len),
                gnss: Ring::new(GnssEntry::ZERO, obs_len),
                gnss_last_push_us: 0,
                yaw_request: None,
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
                gnss: GnssControl::new(),
                fake: FakePos::new(),
                ops: Ops::new(),
                origin: None,
                time_last_hor_vel_fuse_us: 0,
                time_last_hor_pos_fuse_us: 0,
                time_last_horizontal_aiding_us: 0,
                time_last_heading_fuse_us: 0,
                dr_exceeded: true,
                yaw_align_prev: false,
                at_rest: false,
                pos_accuracy: AccuracyTest {
                    valid: false,
                    time_last_fail_us: 0,
                },
                vel_accuracy: AccuracyTest {
                    valid: false,
                    time_last_fail_us: 0,
                },
                gnss_hgt: GnssHgtControl::new(),
                baro_bias: HeightBias::new(),
                height_ref: None,
                hgt_origin_m: None,
                time_last_v_pos_aiding_us: 0,
                vertical_dr_exceeded: true,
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
                (e, STAGE_PREDICT)
            }
        };
        // Operations queued by an earlier stage run before the next stage.
        if !dh.ops.is_empty() {
            dh.run_ops(&cfg, cfg.fusions_per_unit.max(1));
            if dh.ops.is_empty() && unit == STAGE_END {
                dh.period = None;
                dh.finish_period(&cfg);
                self.correction = dh.correction(self.correction.seq.wrapping_add(1));
            }
            return Unit::Fuse;
        }
        match unit {
            STAGE_PREDICT => {
                dh.time_delayed_us = entry.t_us;
                if dh.unit_predict(&cfg, &entry) {
                    dh.period = Some((entry, STAGE_CONTROL));
                } else {
                    dh.period = None;
                }
                Unit::Predict
            }
            STAGE_CONTROL => {
                dh.unit_control(&cfg, q, &entry);
                dh.period = Some((entry, STAGE_HEIGHT));
                dh.run_ops(&cfg, cfg.fusions_per_unit.max(1));
                Unit::Control
            }
            _ => {
                // The barometer's scalar counts against the unit's budget.
                dh.unit_height(&cfg, q, &entry);
                dh.control_fake_pos(&cfg);
                dh.run_ops(&cfg, cfg.fusions_per_unit.saturating_sub(1));
                if dh.ops.is_empty() {
                    dh.period = None;
                    dh.finish_period(&cfg);
                    self.correction = dh.correction(self.correction.seq.wrapping_add(1));
                } else {
                    dh.period = Some((entry, STAGE_END));
                }
                Unit::Height
            }
        }
    }
}
