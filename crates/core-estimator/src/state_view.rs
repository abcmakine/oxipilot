// SPDX-License-Identifier: BSD-3-Clause
//! The state as the outside sees it: the interpreted [`State`], its
//! validity flags and what they rest on.

use crate::*;

impl Estimator {
    /// North plus east position variance, m² (the square of PX4's `eph`).
    pub(crate) fn horizontal_pos_var(&self) -> f32 {
        self.cov.quadratic_form(&pos_row(&self.nav, 0))
            + self.cov.quadratic_form(&pos_row(&self.nav, 1))
    }

    /// Whether the horizontal estimate is still aided or within its dead
    /// reckoning time (ADR-0037, PX4's `isLocalHorizontalPositionValid`):
    /// a GNSS position has been fused since the start, and a GNSS position
    /// or velocity was fused within [`EstimatorConfig::noaid_timeout_us`].
    /// The barometer, the compass and the pseudo-measurements do not count
    /// (they do not bound the horizontal drift); neither does the drag
    /// fusion (PX4 counts it only together with airspeed on a fixed wing).
    ///
    /// A receiver that keeps reporting while the gate refuses both its
    /// position and its velocity is not silence: the estimate contradicts
    /// it (a wrong heading flies the vehicle one way while the estimate
    /// goes the other). That ends the dead reckoning after
    /// [`EstimatorConfig::sensor_timeout_us`] of refused velocity, as
    /// ArduPilot's EKF failsafe acts on a second of failing innovations
    /// and PX4 resets its yaw after the same second; dead reckoning on
    /// the IMU alone is for a receiver that went silent.
    pub(crate) fn horizontal_aided(&self, t: Timestamp) -> bool {
        let last = match (self.t_gnss_pos, self.t_gnss_vel) {
            (Some(p), Some(v)) => p.max(v),
            (Some(p), None) => p,
            (None, _) => return false,
        };
        let contradicted = !self.recent(self.t_gnss_pos, t)
            && self.gnss_vel_reject_since.is_some_and(|s| {
                t >= s && t.duration_since(s).as_micros() >= self.cfg.sensor_timeout_us
            });
        !contradicted
            && t >= last
            && t.duration_since(last).as_micros() <= self.cfg.noaid_timeout_us
    }

    /// Interpreted state exposed to the outside.
    #[must_use]
    pub fn state(&self, t: Timestamp) -> State {
        let mut s = State {
            t,
            ..State::default()
        };
        if !self.running {
            return s;
        }
        let n = &self.nav;
        s.pos_ned_m = n.p;
        s.vel_ned_mps = n.v;
        s.att = n.q;
        s.gyro_rps = self.gyro_raw - n.bg;
        s.gyro_bias_rps = n.bg;
        s.accel_bias_mps2 = n.ba;
        if let Some(o) = self.origin {
            s.origin_lat_1e7 = o.lat_1e7;
            s.origin_lon_1e7 = o.lon_1e7;
            s.origin_alt_mm = o.alt_mm;
        }
        s.flags = self.flags(t);
        s
    }

    /// The IMU has been still for `still_confirm_us` (PX4's
    /// `vehicle_at_rest`).
    pub(crate) fn at_rest(&self, t: Timestamp) -> bool {
        self.still_since
            .is_some_and(|s| t >= s && t.duration_since(s).as_micros() >= self.cfg.still_confirm_us)
    }

    pub(crate) fn recent(&self, last: Option<Timestamp>, t: Timestamp) -> bool {
        last.is_some_and(|l| {
            t >= l && t.duration_since(l).as_micros() <= self.cfg.sensor_timeout_us
        })
    }

    fn flags(&self, t: Timestamp) -> StateFlags {
        let d = self.cov.diagonal();
        let pos_var = |i: usize| self.cov.quadratic_form(&pos_row(&self.nav, i));
        let vel_var = |i: usize| self.cov.quadratic_form(&vel_row(&self.nav, i));
        // ADR-0037 (PX4): the horizontal position and velocity stay valid
        // while a GNSS position or velocity was fused within the dead
        // reckoning time; a position the gate refuses while its velocity
        // still fuses is followed on that velocity, and the uncertainty
        // that grows meanwhile is checked against its limit.
        let aided = self.horizontal_aided(t);
        // The uncertainty only moves when a sample arrives, so a silent IMU
        // is checked by time too: an attitude no sample has refreshed for
        // `sensor_timeout_us` is not the vehicle's (PX4: stale after 1 s).
        let fresh = self.imu_age_us(t) <= self.cfg.sensor_timeout_us;
        StateFlags {
            initialized: true,
            // Tilt 1σ < ~3°; the yaw aligned by a heading source and its
            // 1σ < ~9°.
            attitude_valid: fresh && d[IR] + d[IR + 1] < 0.05 * 0.05,
            heading_valid: self.yaw_aligned && d[IR + 2] < 0.15 * 0.15,
            horizontal_velocity_valid: aided && vel_var(0) + vel_var(1) < 1.0,
            horizontal_position_valid: aided && self.h_pos_ok,
            vertical_valid: self.recent(self.t_vert, t) && pos_var(2) < 4.0,
        }
    }
}
