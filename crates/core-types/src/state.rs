// SPDX-License-Identifier: GPL-3.0-or-later
//! Estimated vehicle state.
//!
//! This struct is the **interpreted** state the InEKF exposes: the filter's internal
//! representation (Lie group element and covariance) stays inside `core-estimator`.
//! The control layer sees the fields here, not the filter math.
//!
//! Domain independence is concrete here: the same struct is used for multicopter, fixed-wing,
//! rover and surface vessel. Depending on the vehicle type some fields
//! are meaningless (for a rover `pos_ned_m.z` is the ground level, not a controlled
//! quantity) and [`crate::vehicle_spec::DofSpec`] determines this.

use crate::time::Timestamp;
use crate::vec::{Quat, Vec3};

/// Flags that say which components of the state are trustworthy.
///
/// The control layer must check the relevant flag before using a quantity.
/// This makes the class of bugs like "trying to hold position without GNSS"
/// visible at the type level.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct StateFlags {
    /// Attitude estimate has converged.
    pub attitude_valid: bool,
    /// Horizontal velocity estimate is valid.
    pub horizontal_velocity_valid: bool,
    /// Horizontal position estimate is valid.
    pub horizontal_position_valid: bool,
    /// Vertical (height) estimate is valid.
    pub vertical_valid: bool,
    /// Magnetic heading estimate is valid.
    pub heading_valid: bool,
    /// Filter initialization is complete.
    pub initialized: bool,
}

impl StateFlags {
    /// Whether it is sufficient for attitude control.
    #[must_use]
    pub fn supports_attitude_control(self) -> bool {
        self.initialized && self.attitude_valid
    }

    /// Whether it is sufficient for position hold.
    #[must_use]
    pub fn supports_position_control(self) -> bool {
        // Heading too: a velocity command is turned into a tilt in the
        // body frame, so with an unknown heading the vehicle accelerates
        // in the wrong direction and the loop is unstable.
        self.supports_attitude_control()
            && self.heading_valid
            && self.horizontal_position_valid
            && self.horizontal_velocity_valid
            && self.vertical_valid
    }
}

/// Estimated state.
///
/// Position is relative to a local NED origin fixed at the first arming; global
/// coordinates are carried separately (`origin_lat_1e7` and `origin_lon_1e7`), because
/// carrying latitude/longitude in `f32` means ~1 m error and is
/// insufficient for position hold.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct State {
    /// The moment the state is valid.
    pub t: Timestamp,
    /// Position in the local NED frame, metres.
    pub pos_ned_m: Vec3,
    /// Velocity in the local NED frame, m/s.
    pub vel_ned_mps: Vec3,
    /// Body-to-NED transform (attitude).
    pub att: Quat,
    /// Bias-corrected angular rate, body frame, rad/s.
    pub gyro_rps: Vec3,
    /// Estimated gyro bias, rad/s.
    pub gyro_bias_rps: Vec3,
    /// Estimated accelerometer bias, m/s².
    pub accel_bias_mps2: Vec3,
    /// Estimated wind / current velocity, NED, m/s.
    ///
    /// Interpreted as wind on aircraft and surface current on sea vehicles; kept at zero on
    /// ground vehicles. The same measurement-model framework
    /// feeds this field in all three domains.
    pub wind_ned_mps: Vec3,
    /// Latitude of the local NED origin, 1e-7 degrees.
    pub origin_lat_1e7: i32,
    /// Longitude of the local NED origin, 1e-7 degrees.
    pub origin_lon_1e7: i32,
    /// Height of the local NED origin above the ellipsoid, millimetres.
    pub origin_alt_mm: i32,
    /// Which components are trustworthy.
    pub flags: StateFlags,
}

impl Default for State {
    fn default() -> Self {
        Self {
            t: Timestamp::ZERO,
            pos_ned_m: Vec3::ZERO,
            vel_ned_mps: Vec3::ZERO,
            att: Quat::IDENTITY,
            gyro_rps: Vec3::ZERO,
            gyro_bias_rps: Vec3::ZERO,
            accel_bias_mps2: Vec3::ZERO,
            wind_ned_mps: Vec3::ZERO,
            origin_lat_1e7: 0,
            origin_lon_1e7: 0,
            origin_alt_mm: 0,
            flags: StateFlags::default(),
        }
    }
}

impl State {
    /// Height above ground (the sign is flipped because down is positive in NED).
    #[must_use]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned_m.z
    }

    /// Vertical speed, up positive.
    #[must_use]
    pub fn climb_rate_mps(&self) -> f32 {
        -self.vel_ned_mps.z
    }

    /// Squared horizontal speed (without `sqrt`; for threshold comparisons).
    #[must_use]
    pub fn ground_speed_squared(&self) -> f32 {
        let v = self.vel_ned_mps;
        v.x * v.x + v.y * v.y
    }

    /// Whether all estimate fields are finite.
    ///
    /// Checked at the end of `step` to catch `NaN` propagation after filter divergence
    /// before it enters the control layer.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        self.pos_ned_m.is_finite()
            && self.vel_ned_mps.is_finite()
            && self.att.is_finite()
            && self.gyro_rps.is_finite()
            && self.gyro_bias_rps.is_finite()
            && self.accel_bias_mps2.is_finite()
            && self.wind_ned_mps.is_finite()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_state_is_invalid() {
        let s = State::default();
        // An uninitialized filter must not authorize any control layer.
        assert!(!s.flags.supports_attitude_control());
        assert!(!s.flags.supports_position_control());
        assert!(s.is_finite());
    }

    #[test]
    fn ned_sign_conversions() {
        let s = State {
            pos_ned_m: Vec3::new(0.0, 0.0, -25.0),
            vel_ned_mps: Vec3::new(3.0, 4.0, -1.5),
            ..State::default()
        };
        assert_eq!(s.altitude_m(), 25.0);
        assert_eq!(s.climb_rate_mps(), 1.5);
        assert_eq!(s.ground_speed_squared(), 25.0);
    }

    #[test]
    fn position_control_needs_attitude_and_heading() {
        let mut f = StateFlags {
            initialized: true,
            horizontal_position_valid: true,
            horizontal_velocity_valid: true,
            vertical_valid: true,
            ..StateFlags::default()
        };
        // No position control without a valid attitude...
        assert!(!f.supports_position_control());
        f.attitude_valid = true;
        // ...nor with an unknown heading: the velocity command would be
        // turned into a tilt in the wrong direction.
        assert!(!f.supports_position_control());
        f.heading_valid = true;
        assert!(f.supports_position_control());
    }

    #[test]
    fn nan_propagation_is_caught() {
        let s = State {
            vel_ned_mps: Vec3::new(f32::NAN, 0.0, 0.0),
            ..State::default()
        };
        assert!(!s.is_finite());
    }
}
