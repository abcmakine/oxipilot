// SPDX-License-Identifier: BSD-3-Clause
//! The step's time: kept times pulled back when the caller's clock
//! re-anchors.

use crate::*;

impl Estimator {
    /// Pulls every kept time after `t` back to `t`: the caller's step
    /// clock was re-anchored after a jump, and the durations measured from
    /// them restart rather than wait for the clock to catch up (an IMU
    /// that goes quiet just then is seen as quiet, and later samples are
    /// not refused as older than the last one).
    pub fn reanchor(&mut self, t: Timestamp) {
        for s in [
            &mut self.init.start,
            &mut self.last_imu_t,
            &mut self.imu_seen_t,
            &mut self.t_mag,
            &mut self.t_vert,
            &mut self.t_gnss_pos,
            &mut self.t_gnss_vel,
            &mut self.gnss_reject_since,
            &mut self.gnss_vel_reject_since,
            &mut self.gnd_effect_t,
            &mut self.still_since,
            &mut self.t_pseudo,
        ] {
            if let Some(v) = s.as_mut() {
                *v = (*v).min(t);
            }
        }
        self.height.reanchor(t);
    }
}
