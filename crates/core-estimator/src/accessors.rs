// SPDX-License-Identifier: BSD-3-Clause
//! Read-only access to the estimator: configuration, initialisation and
//! alignment, compass trust, covariance, counters, the baro bias.

use crate::*;

impl Estimator {
    /// Configuration.
    #[must_use]
    pub const fn config(&self) -> &EstimatorConfig {
        &self.cfg
    }

    /// Whether initialization is complete.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.running
    }

    /// Whether a heading source has aligned the yaw (PX4's `yaw_align`).
    /// Only the compass does today (PX4 also has GNSS yaw, vision yaw and
    /// its yaw estimator from GNSS velocity, none of which is here); without
    /// one the yaw started at zero and follows the gyro alone.
    #[must_use]
    pub const fn yaw_aligned(&self) -> bool {
        self.running && self.yaw_aligned
    }

    /// The compass was shown inconsistent (its refused readings wandered
    /// as the vehicle turned, or its strength is no Earth field) and may
    /// neither reset nor move the heading (PX4's `mag_fault`: it is not
    /// fused) until a turn it follows clears it.
    #[must_use]
    pub const fn mag_distrusted(&self) -> bool {
        self.mag_distrusted
    }

    /// The compass repeats one reading while the vehicle turns
    /// ([`mag_frozen`]): it is not fused until its readings change again.
    #[must_use]
    pub const fn mag_frozen(&self) -> bool {
        self.mag_frozen.frozen()
    }

    /// Covariance (internal representation; for tests and diagnostics).
    #[must_use]
    pub const fn covariance(&self) -> &Cov {
        &self.cov
    }

    /// How many IMU samples were refused for a stamp after the step that
    /// brought them (since the filter was made; a restart keeps it). They
    /// are not usable: a driver that stamps every sample so goes silent.
    #[must_use]
    pub const fn imu_future_stamps(&self) -> u32 {
        self.imu_future_stamps
    }

    /// The barometer's bias against the GNSS height, m ([`height_aid`]):
    /// its height less the filter's.
    #[must_use]
    pub const fn baro_bias_m(&self) -> f32 {
        self.height.baro_bias_m()
    }

    /// Health-check restarts since power-up (each also reported once in
    /// [`Report::restart`]).
    #[must_use]
    pub const fn restarts(&self) -> u32 {
        self.restarts
    }
}
