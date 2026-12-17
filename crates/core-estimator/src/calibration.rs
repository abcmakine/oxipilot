// SPDX-License-Identifier: BSD-3-Clause
//! The stored sensor calibrations and a measured gyro bias, handed to
//! the estimator.

use crate::*;

impl Estimator {
    /// Sets the accelerometer calibration (`ACC_OFF_*`, `ACC_SCALE_*`):
    /// every sample is used as `(raw - offset) * scale`. Values that are
    /// not finite, or a scale that is not positive, leave it unchanged.
    pub fn set_accel_cal(&mut self, offset_mps2: Vec3, scale: Vec3) {
        if offset_mps2.is_finite()
            && scale.is_finite()
            && scale.x > 0.0
            && scale.y > 0.0
            && scale.z > 0.0
        {
            self.accel_offset = offset_mps2;
            self.accel_scale = scale;
        }
    }

    /// Sets the compass calibration (`MAG_OFF_*`, `MAG_SCALE_*`): every
    /// sample is used as `(raw - offset) * scale`. Values that are not
    /// finite, or a scale that is not positive, leave it unchanged.
    pub fn set_mag_cal(&mut self, offset_gauss: Vec3, scale: Vec3) {
        if offset_gauss.is_finite()
            && scale.is_finite()
            && scale.x > 0.0
            && scale.y > 0.0
            && scale.z > 0.0
        {
            self.mag_offset = offset_gauss;
            self.mag_scale = scale;
        }
    }

    /// Takes a freshly measured gyro bias (the mean of a still window),
    /// as the start-up does. Limited like every bias correction; a value
    /// that is not finite changes nothing.
    pub fn set_gyro_bias(&mut self, bias_rps: Vec3) {
        if bias_rps.is_finite() {
            self.nav.bg = bias_rps.clamp_symmetric(rest::GYRO_BIAS_LIMIT_RPS);
        }
    }
}
