// SPDX-License-Identifier: BSD-3-Clause
//! The estimator's configuration: noise densities, gates, timeouts and
//! the defaults per vehicle class.

/// Estimator configuration.
///
/// Noise densities are in continuous-time units; they are independent of the sampling
/// rate. The defaults are about 2 times the datasheet values of a typical MEMS IMU (ICM-42688
/// class): this leaves a margin for model error.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EstimatorConfig {
    /// Gravity, m/s².
    pub gravity_mps2: f32,
    /// Gyro white-noise density, rad/s/√Hz.
    pub gyro_noise_density: f32,
    /// Accelerometer white-noise density, m/s²/√Hz.
    pub accel_noise_density: f32,
    /// Gyro bias random walk, rad/s/√s.
    pub gyro_bias_walk: f32,
    /// Accelerometer bias random walk, m/s²/√s.
    pub accel_bias_walk: f32,
    /// Barometer height noise (1σ), m.
    pub baro_noise_m: f32,
    /// Magnetometer heading noise (1σ), rad.
    pub mag_heading_noise_rad: f32,
    /// Magnetic declination, rad, positive towards east. In Phase 1 it
    /// will come from the parameter table.
    pub mag_declination_rad: f32,
    /// Lower bound of the GNSS position noise, m (used if the accuracy
    /// reported by the receiver is smaller than this).
    pub gnss_pos_noise_min_m: f32,
    /// Lower bound of the GNSS velocity noise, m/s.
    pub gnss_vel_noise_min_mps: f32,
    /// Innovation gate, in σ.
    pub gate_sigma: f32,
    /// Still time required for initialization, µs.
    pub init_duration_us: i64,
    /// An IMU gap longer than this is not integrated, µs: the sample after
    /// it is a new start and the attitude's variance is raised by what the
    /// gap may hide ([`GAP_RATE_MARGIN_RPS`](crate::GAP_RATE_MARGIN_RPS)). The same time without any
    /// usable sample makes the IMU silent ([`Estimator::imu_silent`](crate::Estimator::imu_silent)): 50 ms
    /// is 50 missed samples at the 1 kHz step, and at 2000 °/s a tenth of a
    /// second would already be more than half a turn.
    pub max_imu_gap_us: i64,
    /// If a measurement does not arrive for this long, the relevant flag drops, µs.
    /// For the horizontal flags it is the time after which a source no
    /// longer counts as aiding (PX4 `no_aid_timeout_max`, 1 s).
    pub sensor_timeout_us: i64,
    /// If no GNSS position has been fused for this long and the gate refuses the one that
    /// arrives, the position is reset to it, µs (ADR-0037: PX4 `reset_timeout_max`, 7 s,
    /// counted from the last fused one: after a longer outage at once).
    pub gnss_reset_after_us: i64,
    /// How long the horizontal position and velocity stay valid on inertial
    /// dead reckoning, with neither a GNSS position nor a GNSS velocity
    /// fused, µs (ADR-0037: PX4 `EKF2_NOAID_TOUT`, 5 s). A GNSS velocity
    /// that is still fused keeps them valid while the position is refused.
    pub noaid_timeout_us: i64,
    /// Noise (1σ), m, of the fixed-position pseudo-measurement applied to the last position
    /// in flight when there is no aiding measurement (no GNSS position/velocity). It is kept large:
    /// the aim is not to know the position, but to prevent unbounded drift of velocity and keep
    /// tilt observable.
    pub no_aid_pos_noise_m: f32,
    /// Noise (1σ), m/s, of the zero-velocity pseudo-measurement on the ground and still when
    /// there is no aiding measurement.
    pub zupt_vel_noise_mps: f32,
    /// Period at which the pseudo-measurements are applied, µs. If applied at every step, the
    /// effective uncertainty would be much smaller than configured.
    pub pseudo_period_us: i64,
    /// The IMU must stay still for this long to count as still, µs.
    pub still_confirm_us: i64,
    /// Multicopter drag coefficient / mass, 1/s (0: drag fusion
    /// off). The core fills it from the vehicle plugin.
    pub drag_coeff_per_s: f32,
    /// Noise (1σ, including model error), m/s², of the averaged horizontal specific force
    /// in drag fusion.
    pub drag_noise_mps2: f32,
    /// A magnetometer rejected continuously for at least this long may reset
    /// the heading, µs: only when its refused samples were consistent over
    /// the window and the vehicle is slow ([`mag_check`](crate::mag_check)).
    pub mag_reset_after_us: i64,
    /// Barometer dead zone while ground effect is expected
    /// ([`Estimator::set_ground_effect`](crate::Estimator::set_ground_effect)), m: a barometer height up to this
    /// far below the estimate is not believed (PX4 `EKF2_GND_EFF_DZ`,
    /// ArduPilot `EK3_GND_EFF_DZ`, both 4 m). 0 off.
    pub gnd_effect_dead_zone_m: f32,
    /// Added to the attitude variance for every saturated gyro sample, rad
    /// (1σ). (A gap in the samples adds what it may hide instead:
    /// [`GAP_RATE_MARGIN_RPS`](crate::GAP_RATE_MARGIN_RPS).)
    pub gyro_saturation_att_sd_rad: f32,
    /// Covariance prediction every this many IMU samples (ADR-0012); the
    /// state itself is propagated on every sample. 1 = every sample. A
    /// fusion uses the covariance as last predicted (at most this many
    /// samples old), and a step with a fusion postpones the prediction to
    /// the next step, so the two costs never add up in one step.
    pub cov_every_n_imu: u8,
    /// The vehicle is a fixed wing: in the air without aiding, the fixed
    /// position is taken where the vehicle is, not where it was (a plane
    /// does not stay where it was; it then bounds the variance only, DL-new).
    pub fixed_wing: bool,
}

impl EstimatorConfig {
    /// Multicopter default.
    #[must_use]
    pub const fn multirotor_default() -> Self {
        Self {
            gravity_mps2: 9.806_65,
            gyro_noise_density: 2e-4,
            accel_noise_density: 2e-3,
            gyro_bias_walk: 2e-4,
            accel_bias_walk: 2e-3,
            baro_noise_m: 0.5,
            mag_heading_noise_rad: 0.05,
            mag_declination_rad: 0.0,
            gnss_pos_noise_min_m: 0.3,
            gnss_vel_noise_min_mps: 0.05,
            gate_sigma: 5.0,
            init_duration_us: 200_000,
            max_imu_gap_us: 50_000,
            sensor_timeout_us: 1_000_000,
            gnss_reset_after_us: 7_000_000,
            noaid_timeout_us: 5_000_000,
            no_aid_pos_noise_m: 10.0,
            zupt_vel_noise_mps: 0.2,
            pseudo_period_us: 100_000,
            still_confirm_us: 500_000,
            drag_coeff_per_s: 0.0,
            drag_noise_mps2: 0.02,
            mag_reset_after_us: 5_000_000,
            gnd_effect_dead_zone_m: 4.0,
            gyro_saturation_att_sd_rad: 0.3,
            cov_every_n_imu: 4,
            fixed_wing: false,
        }
    }
}

impl Default for EstimatorConfig {
    fn default() -> Self {
        Self::multirotor_default()
    }
}
