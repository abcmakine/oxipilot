// SPDX-License-Identifier: BSD-3-Clause
//! The gyro's own settings in the core: the still-window bias calibration
//! and the RPM notch configuration from the parameters.

use crate::*;

/// A gyro calibration in progress: the still window's sum and extremes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct GyroCal {
    pub(crate) start: Timestamp,
    sum: Vec3,
    lo: Vec3,
    hi: Vec3,
    n: u32,
}

impl GyroCal {
    pub(crate) fn new(start: Timestamp) -> Self {
        Self {
            start,
            sum: Vec3::ZERO,
            lo: Vec3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY),
            hi: Vec3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY),
            n: 0,
        }
    }

    pub(crate) fn add(&mut self, g: Vec3) {
        self.sum += g;
        self.lo = Vec3::new(self.lo.x.min(g.x), self.lo.y.min(g.y), self.lo.z.min(g.z));
        self.hi = Vec3::new(self.hi.x.max(g.x), self.hi.y.max(g.y), self.hi.z.max(g.z));
        self.n = self.n.saturating_add(1);
    }

    /// The bias when the vehicle stayed still over the window.
    pub(crate) fn bias(&self) -> Option<Vec3> {
        if self.n < GYRO_CAL_MIN_SAMPLES {
            return None;
        }
        let d = self.hi - self.lo;
        let still =
            d.x < GYRO_CAL_SPREAD_RPS && d.y < GYRO_CAL_SPREAD_RPS && d.z < GYRO_CAL_SPREAD_RPS;
        #[allow(clippy::cast_precision_loss, reason = "a few thousand samples")]
        let mean = self.sum * (1.0 / self.n as f32);
        (still && mean.is_finite() && mean.norm_squared() < GYRO_CAL_MAX_RPS * GYRO_CAL_MAX_RPS)
            .then_some(mean)
    }
}

impl Autopilot {
    /// The gyro's RPM notch settings from the parameters (`GYRO_RPM_*`,
    /// `MOT_POLES`).
    pub(crate) fn rpm_notch_config(&self) -> core_control::RpmNotchConfig {
        let r = &self.params.rate;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)] // clamped first
        core_control::RpmNotchConfig {
            enabled: r.rpm_en == 1,
            harmonics: r.rpm_hmc.clamp(1, 3) as u8,
            min_hz: r.rpm_min_hz,
            poles: self.params.outputs.mot_poles.clamp(2, 48) as u8,
        }
    }
}
