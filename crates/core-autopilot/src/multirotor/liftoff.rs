// SPDX-License-Identifier: BSD-3-Clause
//! The IMU's motion cues for the manual take-off and landing: rotation
//! and free fall, read without the height estimate.
//!
//! PX4's multicopter land detector will not call a vehicle (maybe) landed
//! while its roll and pitch rate is above `LNDMC_ROT_MAX` (20 deg/s,
//! widened 2.5 times once landed) or while its specific force has been
//! under 2 m/s² for 0.3 s (free fall). Here the same two cues serve both
//! directions:
//!
//! - **Lift-off** ([`MotionCue::lifting`]): a vehicle on its feet cannot
//!   turn about roll or pitch; one that has left them wobbles at once,
//!   however well it is tuned. The roll-pitch rate through a
//!   [`FILTER_TAU_S`] low-pass above [`LIFT_ROT_RPS`] for [`LIFT_HOLD_S`]
//!   is a lift-off. Measured on the first flight (GEPRC F405 HD 5",
//!   2026-12-01, filtered as here): 2..3.8 deg/s through four ground runs
//!   with propellers up to a quarter throttle, 7..12 deg/s within half a
//!   second of the two lift-offs. PX4's own threshold (50 deg/s once
//!   landed) is meant to keep a landed vehicle landed through a throttle
//!   blip; it would have seen these lift-offs a second late or never, so
//!   the lift-off cue is lower and held for a time instead. The baro is
//!   not read: rotor wash pulled that flight's height estimate down 1..4 m
//!   at every spool-up.
//! - **Not landed** ([`MotionCue::rotating`], [`MotionCue::free_fall`]):
//!   PX4's two conditions as they are, for the manual landing.
//!
//! Time and the measurements are arguments.

use core_types::Vec3;

/// Time constant of the rate and specific-force low-pass, s.
pub const FILTER_TAU_S: f32 = 0.1;
/// Roll-pitch rate above which the vehicle is off its feet, rad/s
/// (8 deg/s: twice the highest ground-run reading measured).
pub const LIFT_ROT_RPS: f32 = 8.0 * core::f32::consts::PI / 180.0;
/// ... for this long, s.
pub const LIFT_HOLD_S: f32 = 0.2;
/// Roll-pitch rate above which the vehicle is not landed, rad/s (PX4
/// `LNDMC_ROT_MAX` default, 20 deg/s).
pub const LAND_ROT_MAX_RPS: f32 = 20.0 * core::f32::consts::PI / 180.0;
/// Specific force under which the vehicle is falling, m/s² (PX4).
pub const FREE_FALL_MPS2: f32 = 2.0;
/// ... for this long, s (PX4: 0.3 s).
pub const FREE_FALL_HOLD_S: f32 = 0.3;

/// The cue state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionCue {
    /// Filtered roll-pitch rate, rad/s.
    rate_xy_rps: f32,
    /// Time the filtered rate has been above [`LIFT_ROT_RPS`], s.
    lift_s: f32,
    /// Time the specific force has been under [`FREE_FALL_MPS2`], s.
    fall_s: f32,
}

impl Default for MotionCue {
    fn default() -> Self {
        Self::new()
    }
}

impl MotionCue {
    /// Nothing seen: still, not falling.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            rate_xy_rps: 0.0,
            lift_s: 0.0,
            fall_s: 0.0,
        }
    }

    /// Takes a step's body rate and specific-force magnitude. A NaN or
    /// non-positive `dt` changes nothing; a NaN reading is skipped.
    pub fn update(&mut self, dt: f32, gyro_rps: Vec3, accel_norm_mps2: f32) {
        if dt.is_nan() || dt <= 0.0 {
            return;
        }
        let w = libm::sqrtf(gyro_rps.x * gyro_rps.x + gyro_rps.y * gyro_rps.y);
        if w.is_finite() {
            self.rate_xy_rps += dt / (dt + FILTER_TAU_S) * (w - self.rate_xy_rps);
        }
        self.lift_s = if self.rate_xy_rps > LIFT_ROT_RPS {
            self.lift_s + dt
        } else {
            0.0
        };
        if accel_norm_mps2.is_finite() {
            self.fall_s = if accel_norm_mps2 < FREE_FALL_MPS2 {
                self.fall_s + dt
            } else {
                0.0
            };
        }
    }

    /// The vehicle has left its feet (see the module text).
    #[must_use]
    pub fn lifting(&self) -> bool {
        self.lift_s >= LIFT_HOLD_S
    }

    /// Rotating too fast about roll or pitch to be landed (PX4).
    #[must_use]
    pub fn rotating(&self) -> bool {
        self.rate_xy_rps > LAND_ROT_MAX_RPS
    }

    /// In free fall (PX4).
    #[must_use]
    pub fn free_fall(&self) -> bool {
        self.fall_s >= FREE_FALL_HOLD_S
    }
}

#[cfg(test)]
pub(crate) mod flight1;
#[cfg(test)]
mod tests;
