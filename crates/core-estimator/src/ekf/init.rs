// SPDX-License-Identifier: BSD-3-Clause
//! The start: tilt alignment and the initial variances (ADR-0041 part 8,
//! "Adjusted under the standing instruction": EKF2's alignment replaces
//! today's still-window average).
//!
//! As EKF2 does it (read 2026-11-24):
//!
//! - the specific force and the angular rate of every filter period are
//!   low-passed with a time constant of 0.09 s (`alpha = T / (0.09 + T)`
//!   with EKF2's starting period `T` = 10 ms: 0.1); the first period
//!   resets the filters to its value;
//! - the tilt is aligned in the first period whose filtered specific
//!   force lies within 0.8..1.2 g and whose filtered rate is below
//!   15 deg/s: the attitude is the shortest rotation that takes the
//!   specific force onto the up axis `(0, 0, -1)` (yaw follows from it,
//!   near zero);
//! - the covariance starts diagonal (every block uncorrelated), with the
//!   variances of [`initial_variance`].

use super::covariance::{Cov, GRAVITY_MPS2};
use super::filter::Config;
use super::imu::ImuEntry;
use super::state::{ACCEL_BIAS, GYRO_BIAS, Layout, Nominal, POS, VEL};
use core_math::Vec3Ext;
use core_types::{Quat, Vec3};

/// Time constant of the alignment filters, s (EKF2's sensor low-pass).
pub const SENSOR_LPF_TAU_S: f32 = 0.09;
/// The sample period EKF2 builds its alignment filters with, s (its
/// starting filter period).
pub const SENSOR_LPF_DT_S: f32 = 0.010;
/// Largest filtered rate at which the tilt is aligned, rad/s (15 deg/s).
pub const ALIGN_GYRO_MAX_RPS: f32 = 15.0 * core::f32::consts::PI / 180.0;
/// Tilt variance (sum of the two tilt axes) below which the tilt
/// alignment is declared complete, rad^2 ((3 deg)^2, EKF2).
pub const TILT_ALIGN_VAR_RAD2: f32 =
    (3.0 * core::f32::consts::PI / 180.0) * (3.0 * core::f32::consts::PI / 180.0);
/// Initial wind uncertainty, m/s (EKF2's `initial_wind_uncertainty`).
pub const WIND_INIT_MPS: f32 = 1.0;

/// The alignment filters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Alignment {
    /// Filtered specific force, body, m/s^2.
    pub accel_lpf_mps2: Vec3,
    /// Filtered angular rate, body, rad/s.
    pub gyro_lpf_rps: Vec3,
    /// No period seen yet.
    first: bool,
}

impl Default for Alignment {
    fn default() -> Self {
        Self::new()
    }
}

impl Alignment {
    /// No period seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            accel_lpf_mps2: Vec3::ZERO,
            gyro_lpf_rps: Vec3::ZERO,
            first: true,
        }
    }

    /// Adds one period (its times must be positive).
    pub fn update(&mut self, e: &ImuEntry) {
        let dt = e.d.dt_s;
        if dt <= 0.0 {
            return;
        }
        let a = e.d.dvel_mps / dt;
        let w = e.d.dtheta_rad / dt;
        if self.first {
            self.accel_lpf_mps2 = a;
            self.gyro_lpf_rps = w;
            self.first = false;
            return;
        }
        let k = SENSOR_LPF_DT_S / (SENSOR_LPF_TAU_S + SENSOR_LPF_DT_S);
        self.accel_lpf_mps2 += (a - self.accel_lpf_mps2) * k;
        self.gyro_lpf_rps += (w - self.gyro_lpf_rps) * k;
    }

    /// The aligned attitude, or `None` while the vehicle is not still
    /// enough (EKF2's limits).
    #[must_use]
    pub fn tilt(&self) -> Option<Quat> {
        if self.first {
            return None;
        }
        let an = self.accel_lpf_mps2.norm();
        let wn = self.gyro_lpf_rps.norm();
        if !(0.8 * GRAVITY_MPS2..=1.2 * GRAVITY_MPS2).contains(&an) || wn > ALIGN_GYRO_MAX_RPS {
            return None;
        }
        tilt_from_accel(self.accel_lpf_mps2)
    }
}

/// The shortest rotation (body to NED) that takes the specific force
/// `accel_mps2` onto the up axis `(0, 0, -1)`; `None` for a zero or
/// non-finite vector.
#[must_use]
pub fn tilt_from_accel(accel_mps2: Vec3) -> Option<Quat> {
    let u = accel_mps2.try_normalize()?;
    let v = Vec3::new(0.0, 0.0, -1.0);
    let c = u.dot(v);
    if c < -0.999_999 {
        // Upside down: half a turn about the body x axis.
        return Some(Quat::new(0.0, 1.0, 0.0, 0.0));
    }
    let x = u.cross(v);
    let q = Quat::new(1.0 + c, x.x, x.y, x.z);
    let n = libm::sqrtf(q.norm_squared());
    (n > 0.0 && n.is_finite()).then(|| Quat::new(q.w / n, q.x / n, q.y / n, q.z / n))
}

/// The variance a state starts with and is reset to (EKF2's
/// `initialiseCovariance` and its per-group resets), for error state `i`
/// of a set with layout `l`:
///
/// | States | Variance | From |
/// |---|---|---|
/// | tilt (0, 1) | `max(ANGERR_INIT, 0.01)^2` | `resetQuatCov(0)` |
/// | yaw (2) | 0 (raised to the floor of 1e-9 by the variance limits) | `resetQuatCov(0)`: yaw noise 0 |
/// | velocity N, E | `max(GPS_V_NOISE, 0.01)^2` | EKF2 built with GNSS |
/// | velocity D | `1.5^2` times that | |
/// | position N, E | `max(GPS_P_NOISE, 0.01)^2` | |
/// | position D | `max(BARO_NOISE, 0.01)^2` | height reference: barometer |
/// | gyro bias | `GBIAS_INIT^2` | |
/// | accelerometer bias | `ABIAS_INIT^2` | |
/// | Earth field, body field bias | `MAG_NOISE^2` | |
/// | wind | `1^2` | `initial_wind_uncertainty` |
/// | terrain | `MIN_RNG^2` | the ground clearance |
#[must_use]
pub fn initial_variance(cfg: &Config, l: &Layout, i: usize) -> f32 {
    let sq = |x: f32| x * x;
    let v_xy = sq(cfg.gps_v_noise_mps.max(0.01));
    match i {
        0 | 1 => sq(cfg.angerr_init_rad.max(0.01)),
        2 => 0.0,
        _ if i == VEL || i == VEL + 1 => v_xy,
        _ if i == VEL + 2 => sq(1.5) * v_xy,
        _ if i == POS || i == POS + 1 => sq(cfg.gps_p_noise_m.max(0.01)),
        _ if i == POS + 2 => sq(cfg.baro_noise_m.max(0.01)),
        _ if (GYRO_BIAS..GYRO_BIAS + 3).contains(&i) => sq(cfg.gbias_init_rps),
        _ if (ACCEL_BIAS..ACCEL_BIAS + 3).contains(&i) => sq(cfg.abias_init_mps2),
        _ if l.mag.is_some_and(|m| (m..m + 6).contains(&i)) => sq(cfg.mag_noise_gauss),
        _ if l.wind.is_some_and(|w| (w..w + 2).contains(&i)) => sq(WIND_INIT_MPS),
        _ if i == l.terrain => sq(cfg.min_rng_m),
        _ => 0.0,
    }
}

/// The covariance the filter starts with: diagonal, [`initial_variance`].
#[must_use]
pub fn initial_covariance<const N: usize>(cfg: &Config) -> Cov<N> {
    let l = Nominal::<N>::LAYOUT;
    let mut p = [[0.0; N]; N];
    for (i, row) in p.iter_mut().enumerate() {
        row[i] = initial_variance(cfg, &l, i);
    }
    p
}

/// The state the filter starts with: the aligned attitude, everything
/// else zero.
#[must_use]
pub fn initial_state<const N: usize>(q: Quat) -> Nominal<N> {
    let mut x = Nominal::<N>::zero();
    x.q = q;
    x
}
