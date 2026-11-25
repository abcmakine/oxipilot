// SPDX-License-Identifier: BSD-3-Clause
//! State resets of the horizontal velocity, the horizontal position and
//! the yaw, with the reset deltas EKF2 reports (ADR-0041 part 2, "Resets
//! and faults"; package E3; read 2026-11-25).
//!
//! Every reset sets the state, uncorrelates its rows with the new
//! variance (at least `0.01^2`), counts itself and records its delta in
//! [`Resets`](super::filter::Resets): the delta of the last reset and the
//! sum of all of them, which the output predictor follows (it applies the
//! summed deltas it has not applied yet, so none is lost when two
//! corrections are written between two of its calls). The height and the
//! vertical velocity resets are E2's (`baro.rs`).
//!
//! - **Horizontal velocity** (EKF2's `resetHorizontalVelocityTo`): the
//!   velocity rows and the horizontal position rows are uncorrelated (the
//!   position keeps its variances); a reset counts as a velocity fusion
//!   for the aiding timers.
//! - **Horizontal position** (`resetHorizontalPositionTo`,
//!   `resetLatLonTo`): both axes take one variance; a reset counts as a
//!   position fusion for the aiding timers (ADR-0037, decision 5).
//! - **Yaw** (`resetQuatStateYaw`): the yaw of the 3-2-1 Euler angles is
//!   replaced, the roll and pitch kept, which is a rotation about the down
//!   axis applied on the left; the horizontal velocity turns with it
//!   (`resetHorizontalVelocityToMatchYaw`), the yaw row takes the new
//!   variance. EKF2's switch to the 3-1-2 sequence near 90 degrees of
//!   pitch is E5's (ADR-0041, "What could not be determined").
//! - **Origin** (`resetLatLonTo` without an origin): the local origin is
//!   the first GNSS position the filter resets to; if the horizontal
//!   position is valid at that moment, the origin is placed so that the
//!   measurement lands on the current estimate and the position does not
//!   jump. The origin's height is the receiver's height less the local
//!   height at that time (DL143: EKF2 sets its origin altitude only with
//!   GNSS height fusion or from outside).

use super::filter::DelayedHalf;
use super::health::uncorrelate;
use super::state::{POS, VEL};
use core_math::QuatExt;
use core_math::ext::wrap_pi;
use core_types::geo::LocalOrigin;
use core_types::{Quat, Vec3};

/// Smallest variance a reset sets (EKF2's `sq(0.01)`).
pub const MIN_RESET_VAR: f32 = 1e-4;

/// The variance a reset sets: `var` when finite, at least
/// [`MIN_RESET_VAR`]; otherwise `keep`.
fn reset_var(var: f32, keep: f32) -> f32 {
    if var.is_finite() {
        var.max(MIN_RESET_VAR)
    } else {
        keep
    }
}

/// The origin that puts the global position `(lat, lon, alt)` at the
/// local position `ned`.
#[must_use]
#[allow(
    clippy::cast_possible_truncation,
    reason = "offsets of a local frame are far inside i32"
)]
pub fn origin_at(lat_1e7: i32, lon_1e7: i32, alt_mm: i32, ned: Vec3) -> LocalOrigin {
    let scale = LocalOrigin::new(lat_1e7, lon_1e7, alt_mm);
    let dlat = if scale.m_per_lat > 0.0 {
        libm::roundf(ned.x / scale.m_per_lat)
    } else {
        0.0
    };
    let dlon = if scale.m_per_lon.abs() > 1e-9 {
        libm::roundf(ned.y / scale.m_per_lon)
    } else {
        0.0
    };
    let dalt = libm::roundf(ned.z * 1000.0);
    let finite = |v: f32| if v.is_finite() { v } else { 0.0 };
    let lat = i64::from(lat_1e7) - finite(dlat) as i64;
    let mut lon = i64::from(lon_1e7) - finite(dlon) as i64;
    if lon > 1_800_000_000 {
        lon -= 3_600_000_000;
    } else if lon < -1_800_000_000 {
        lon += 3_600_000_000;
    }
    let alt = i64::from(alt_mm) + finite(dalt) as i64;
    let c = |v: i64| v.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
    LocalOrigin::new(c(lat.clamp(-900_000_000, 900_000_000)), c(lon), c(alt))
}

impl<const N: usize> DelayedHalf<N> {
    /// Sets the horizontal velocity (EKF2's `resetHorizontalVelocityTo`);
    /// a variance that is not finite keeps the present one.
    pub fn reset_vel_ne(&mut self, vel_ne_mps: [f32; 2], var: [f32; 2]) {
        let mut delta = [0.0; 2];
        for k in 0..2 {
            let i = VEL + k;
            delta[k] = vel_ne_mps[k] - self.d.x.x[i];
            self.d.x.x[i] = vel_ne_mps[k];
            let v = reset_var(var[k], self.d.p[i][i]);
            uncorrelate(&mut self.d.p, i, v);
        }
        for k in 0..2 {
            let i = POS + k;
            let v = self.d.p[i][i];
            uncorrelate(&mut self.d.p, i, v);
        }
        let r = &mut self.resets;
        r.vel_ne_count = r.vel_ne_count.wrapping_add(1);
        r.vel_ne_last_mps = delta;
        r.vel_ne_sum_mps[0] += delta[0];
        r.vel_ne_sum_mps[1] += delta[1];
        self.time_last_hor_vel_fuse_us = self.time_delayed_us;
    }

    /// Sets the whole velocity (EKF2's `resetVelocityTo`).
    pub fn reset_velocity(&mut self, vel_ned_mps: Vec3, var: Vec3) {
        self.reset_vel_ne([vel_ned_mps.x, vel_ned_mps.y], [var.x, var.y]);
        let vz_var = reset_var(var.z, self.d.p[VEL + 2][VEL + 2]);
        self.reset_vel_d(vel_ned_mps.z, vz_var);
    }

    /// Sets the horizontal position, both axes with variance `var` (EKF2's
    /// `resetHorizontalPositionTo`); a variance that is not finite keeps
    /// the present ones.
    pub fn reset_pos_ne(&mut self, pos_ne_m: [f32; 2], var: f32) {
        let mut delta = [0.0; 2];
        for k in 0..2 {
            let i = POS + k;
            delta[k] = pos_ne_m[k] - self.d.x.x[i];
            self.d.x.x[i] = pos_ne_m[k];
            let v = reset_var(var, self.d.p[i][i]);
            uncorrelate(&mut self.d.p, i, v);
        }
        let r = &mut self.resets;
        r.pos_ne_count = r.pos_ne_count.wrapping_add(1);
        r.pos_ne_last_m = delta;
        r.pos_ne_sum_m[0] += delta[0];
        r.pos_ne_sum_m[1] += delta[1];
        self.time_last_hor_pos_fuse_us = self.time_delayed_us;
    }

    /// Resets the horizontal position to a global position (EKF2's
    /// `resetLatLonTo`), fixing the local origin first if there is none
    /// (module documentation).
    pub fn reset_pos_to_global(&mut self, lat_1e7: i32, lon_1e7: i32, alt_mm: i32, var: f32) {
        let o = match self.origin {
            Some(o) => o,
            None => {
                let p = self.d.x.pos_ned_m();
                let at = if self.horizontal_valid_local() {
                    p
                } else {
                    Vec3::new(0.0, 0.0, p.z)
                };
                let o = origin_at(lat_1e7, lon_1e7, alt_mm, at);
                self.origin = Some(o);
                o
            }
        };
        let m = o.to_ned(lat_1e7, lon_1e7, alt_mm);
        if m.x.is_finite() && m.y.is_finite() {
            self.reset_pos_ne([m.x, m.y], var);
        }
    }

    /// Replaces the yaw (EKF2's `resetQuatStateYaw`); a variance that is not
    /// finite or not positive keeps the present one.
    pub fn reset_yaw(&mut self, yaw_rad: f32, var: f32) {
        if !yaw_rad.is_finite() {
            return;
        }
        let q0 = self.d.x.q;
        let d = wrap_pi(yaw_rad - q0.to_euler().z);
        let qd = Quat::from_rotvec(Vec3::new(0.0, 0.0, d));
        self.d.x.q = qd.compose(q0).normalize();
        if var.is_finite() && var > f32::EPSILON {
            uncorrelate(&mut self.d.p, 2, var);
        }
        let r = &mut self.resets;
        r.yaw_count = r.yaw_count.wrapping_add(1);
        r.yaw_last_rad = d;
        r.yaw_sum_rad += d;
        self.time_last_heading_fuse_us = self.time_delayed_us;
        // The horizontal velocity turns with the heading.
        let v = self.d.x.vel_ned_mps();
        let (s, c) = (libm::sinf(d), libm::cosf(d));
        self.reset_vel_ne([c * v.x - s * v.y, s * v.x + c * v.y], [f32::NAN; 2]);
    }
}
