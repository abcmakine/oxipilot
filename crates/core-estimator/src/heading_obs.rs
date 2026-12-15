// SPDX-License-Identifier: BSD-3-Clause
//! Whether the GNSS velocity carries heading information (DL-new-hover).
//!
//! A heading error shows in the GNSS velocity only while the vehicle
//! accelerates horizontally: then the specific force, turned by a wrong
//! yaw, predicts a velocity the receiver does not see. In a hover or at a
//! steady speed it does not, and GNSS aiding cannot correct the heading
//! (PX4's EKF2 judges the yaw's observability by a horizontal
//! acceleration limit too, `EKF2_MAG_ACCLIM`; the gate here is this
//! project's).
//!
//! The estimate's horizontal acceleration is taken from its velocity over
//! [`SPAN_US`] (no work on the IMU's sample rate); the last time it was
//! above [`ACCEL_GATE_MPS2`] is kept.

use core_types::{Timestamp, Vec3};

/// Velocity differences are taken over this span, µs.
pub const SPAN_US: i64 = 500_000;
/// Above this horizontal acceleration the heading is observable, m/s².
pub const ACCEL_GATE_MPS2: f32 = 0.5;

/// When the heading was last observable through the GNSS velocity.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct HeadingObs {
    /// The velocity at the start of the current span.
    from: Option<(Timestamp, Vec3)>,
    /// The end of the last span whose acceleration was above the gate.
    seen: Option<Timestamp>,
}

impl HeadingObs {
    /// Nothing seen.
    pub const EMPTY: Self = Self {
        from: None,
        seen: None,
    };

    /// The velocity estimate, NED, m/s, at `t`.
    pub fn on_velocity(&mut self, t: Timestamp, v_ned: Vec3) {
        let Some((t0, v0)) = self.from else {
            self.from = Some((t, v_ned));
            return;
        };
        if t < t0 {
            self.from = Some((t, v_ned));
            return;
        }
        let dt_us = t.duration_since(t0).as_micros();
        if dt_us < SPAN_US {
            return;
        }
        #[allow(clippy::cast_precision_loss, reason = "a span of seconds")]
        let dt = dt_us as f32 * 1e-6;
        let (ax, ay) = ((v_ned.x - v0.x) / dt, (v_ned.y - v0.y) / dt);
        // A non-finite velocity counts as observable: it proves nothing.
        let a = libm::sqrtf(ax * ax + ay * ay);
        if !a.is_finite() || a > ACCEL_GATE_MPS2 {
            self.seen = Some(t);
        }
        self.from = Some((t, v_ned));
    }

    /// Whether the heading has not been observable since `t0`: no span
    /// ending at or after it accelerated above the gate.
    #[must_use]
    pub fn unobserved_since(&self, t0: Timestamp) -> bool {
        self.seen.is_none_or(|s| s < t0)
    }
}
