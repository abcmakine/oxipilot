// SPDX-License-Identifier: BSD-3-Clause
//! The height to the ground from a downward range sensor (lidar, sonar),
//! for the landing's crawl band (DL-new-crawl, PX4's `MPC_LAND_ALT3`
//! "if a valid distance sensor measurement to the ground is available").
//! Read here, not fused: the estimator has no terrain state.

use crate::*;
use core_types::RangeSample;

/// A range height is used this long after its sample, then dropped: a
/// sensor that stops is no ground under the vehicle.
const RANGE_STALE: Duration = Duration::from_millis(200);
/// A sample whose ray is more than this far from the vertical is not a
/// height (a 30 deg tilt), as the cosine of the angle.
const RANGE_MIN_VERTICAL: f32 = 0.866;

impl Autopilot {
    /// Keeps the last valid downward range sample as a height above the
    /// ground (`ground_range`): a quality above zero, a finite positive
    /// distance, the ray within 30 deg of the vertical (the attitude
    /// estimate turns it to the world frame). None after [`RANGE_STALE`]
    /// without one.
    pub(crate) fn update_ground_range(&mut self, t: Timestamp, samples: &[RangeSample]) {
        let att = self.estimator.state(t).att;
        for s in samples {
            let down = att.rotate(s.direction_body).z;
            if s.quality > 0
                && s.distance_m.is_finite()
                && s.distance_m > 0.0
                && down >= RANGE_MIN_VERTICAL
            {
                self.ground_range = Some((s.t, s.distance_m * down));
            }
        }
        if let Some((at, _)) = self.ground_range
            && (t < at || t.duration_since(at) > RANGE_STALE)
        {
            self.ground_range = None;
        }
    }

    /// The height above the ground from the range sensor, m, while a
    /// valid sample is fresh.
    pub(crate) fn ground_range_m(&self) -> Option<f32> {
        self.ground_range.map(|(_, h)| h)
    }
}
