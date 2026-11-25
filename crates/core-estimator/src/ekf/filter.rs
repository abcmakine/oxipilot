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

/// A height source, and the choice of the height reference
/// (`EKF2_HGT_REF`; EKF2's range finder (2) and vision (3) do not exist
/// here). The height follows the reference; every other source fuses
/// through its bias (`hgt_bias.rs`). When the reference stops, the first
/// source still fusing in the fallback order takes over: GNSS then
/// barometer for a GNSS reference, the other way round for a barometer
/// reference (`gnss_hgt.rs`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeightRef {
    /// Barometer (`EKF2_HGT_REF` 0).
    Baro,
    /// GNSS (`EKF2_HGT_REF` 1, EKF2's default).
    Gnss,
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
    /// `EKF2_HGT_REF`: the configured height reference (default GNSS).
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
    /// `EKF2_GPS_CTRL` bit values: 1 horizontal position, 2 height (E3b), 4
    /// velocity.
    pub gps_ctrl: u8,
    /// `EKF2_GPS_MODE`.
    pub gps_mode: GnssMode,
    /// `EKF2_GPS_P_GATE`, SD.
    pub gps_p_gate_sd: f32,
    /// `EKF2_GPS_V_GATE`, SD.
    pub gps_v_gate_sd: f32,
    /// The receiver's measurement delay (PX4's `SENS_GNSS0_DELAY`), ms.
    pub gnss_delay_ms: f32,
    /// `EKF2_NOAID_TOUT`, us.
    pub noaid_tout_us: u64,
    /// `EKF2_NOAID_NOISE`, m.
    pub noaid_noise_m: f32,
    /// The GNSS quality checks (`GNSS_CHECK`, `GNSS_REQ_*`).
    pub gnss_checks: CheckConfig,
    /// Horizontal position accuracy for the valid flag, m (PX4's
    /// `COM_POS_FS_EPH`, 5 m; ADR-0037's 3 m until DL180).
    pub eph_valid_m: f32,
    /// Horizontal velocity accuracy for the valid flag, m/s (PX4's
    /// `COM_VEL_FS_EVH`).
    pub evh_valid_mps: f32,
    /// Scalar fusions a delayed unit may run (the schedule of ADR-0041
    /// part 6 and the E3 notes; not an EKF2 setting).
    pub fusions_per_unit: u8,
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
        hgt_ref: HeightRef::Gnss,
        gps_p_noise_m: 0.5,
        gps_v_noise_mps: 0.3,
        mag_noise_gauss: 0.05,
        head_noise_rad: 0.3,
        min_rng_m: 0.01,
        terr_noise_mps: 5.0,
        terr_grad: 0.5,
        noise: Noise::EKF2,
        gps_ctrl: 7,
        gps_mode: GnssMode::Auto,
        gps_p_gate_sd: 5.0,
        gps_v_gate_sd: 5.0,
        gnss_delay_ms: 110.0,
        noaid_tout_us: 5_000_000,
        noaid_noise_m: 10.0,
        gnss_checks: CheckConfig::PX4,
        eph_valid_m: 5.0,
        evh_valid_mps: 1.0,
        fusions_per_unit: 1,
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

    /// The control unit: system flags, tilt monitor, the heading request,
    /// the GNSS control.
    fn unit_control(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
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
            if tilt_var < super::init::TILT_ALIGN_VAR_RAD2 {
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
    fn unit_height(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
        self.check_vertical_accel_health(e);
        self.update_ground_effect();
        self.control_baro(cfg, q, e);
        self.control_gnss_hgt(cfg, q);
        self.height_ref_fallback(cfg);
    }

    /// Runs queued operations in order, at most `budget` scalar fusions
    /// (resets do not count).
    fn run_ops(&mut self, cfg: &Config, budget: u8) {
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
    fn finish_period(&mut self, cfg: &Config) {
        self.update_dead_reckoning(cfg);
        self.update_vertical_dead_reckoning(cfg);
        // North-east aiding constrains the heading only when not at rest
        // (EKF2's `heading_observable`; yaw aiding is E5's).
        self.heading_observable = self.horizontal_aiding_active() && !self.at_rest;
        self.yaw_align_prev = self.status.yaw_align;
    }

    /// The correction after a period's last unit.
    fn correction(&mut self, seq: u32) -> Correction {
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
