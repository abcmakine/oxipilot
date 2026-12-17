// SPDX-License-Identifier: BSD-3-Clause
//! The filter's configuration (EKF2's parameters) and the choice of the
//! height reference.

use super::*;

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
