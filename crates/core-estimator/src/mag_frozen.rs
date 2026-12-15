// SPDX-License-Identifier: BSD-3-Clause
//! A compass that repeats one reading (a stuck sensor or driver; the PX4
//! comparison's finding 002, DL-new-frozen).
//!
//! Fused as fresh, a frozen reading pins the heading while the vehicle
//! turns: the filter explains the gyro's real yaw rate as gyro bias, and
//! with the bias-corrected rate at zero the vehicle turns unnoticed. PX4
//! flags a magnetometer whose data stop changing as stale and stops using
//! it; this check does the same, with one condition PX4's has no need of:
//! the reading counts as frozen only when it stayed bit-identical while the
//! gyro says the vehicle turned by [`TURN_RAD`]. A real sensor's noise
//! changes every reading, and any rotation changes the body-frame field;
//! but a simulated sensor without noise, at rest, repeats its reading
//! honestly, and is not frozen.
//!
//! The turn is measured from the raw gyro minus the bias estimate at the
//! reading's first appearance, not the filter's current one, which the
//! frozen reading is pulling. When the freeze is found, the estimator puts
//! that bias back and turns the yaw by what the gyro measured since
//! ([`crate::Estimator`]'s `on_mag_frozen`), so what was learned from the
//! frozen samples is undone. A frozen compass is trusted again after
//! [`THAW_SAMPLES`] readings in a row, each different from the one before.

use crate::{Estimator, Report};
use core_math::ext::wrap_pi;
use core_math::{QuatExt, Vec3Ext};
use core_types::{Quat, Timestamp, Vec3};

/// The gyro has turned the body this far, rad (5 degrees), under one
/// unchanged reading.
pub const TURN_RAD: f32 = 5.0 * core::f32::consts::PI / 180.0;
/// And the reading has stayed unchanged this long, µs: a short repeat
/// (a driver that delivered one sample twice in a fast turn) is not a
/// freeze.
pub const MIN_US: i64 = 250_000;
/// A frozen compass is trusted again after this many readings in a row,
/// each different from the one before.
pub const THAW_SAMPLES: u8 = 10;

/// What one reading changed.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Event {
    /// Nothing.
    None,
    /// The compass has just been found frozen.
    Froze {
        /// The gyro bias estimate when the frozen reading first appeared.
        bias0_rps: Vec3,
        /// The attitude estimate then.
        q0: Quat,
        /// The body rotation the gyro measured since, minus `bias0_rps`,
        /// rad (summed rate times time).
        turned: Vec3,
    },
    /// A frozen compass changes its readings again.
    Thawed,
}

/// The frozen-reading check.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct FrozenCheck {
    /// The last reading.
    last: Option<Vec3>,
    /// When it first appeared.
    since: Option<Timestamp>,
    /// The gyro bias and the attitude estimates then.
    bias0: Vec3,
    q0: Quat,
    /// The gyro's turn since, rad.
    turned: Vec3,
    frozen: bool,
    /// Changed readings in a row while frozen.
    thaw: u8,
}

impl FrozenCheck {
    /// No reading yet.
    pub const EMPTY: Self = Self {
        last: None,
        since: None,
        bias0: Vec3::ZERO,
        q0: Quat::IDENTITY,
        turned: Vec3::ZERO,
        frozen: false,
        thaw: 0,
    };

    /// Whether the compass is frozen (its readings are not fused).
    #[must_use]
    pub const fn frozen(&self) -> bool {
        self.frozen
    }

    /// One gyro sample, rad/s, over `dt` s.
    pub fn on_gyro(&mut self, gyro_rps: Vec3, dt: f32) {
        if self.since.is_some() {
            self.turned += (gyro_rps - self.bias0) * dt;
        }
    }

    /// One compass reading `m` (any unit, as long as the same one each
    /// time) at `t`, with the filter's attitude and gyro bias estimates.
    pub fn on_sample(&mut self, t: Timestamp, m: Vec3, q: Quat, bias_rps: Vec3) -> Event {
        if self.last == Some(m) {
            self.thaw = 0;
            let long = self
                .since
                .is_some_and(|s| t >= s && t.duration_since(s).as_micros() >= MIN_US);
            if !self.frozen && long && self.turned.norm() >= TURN_RAD {
                self.frozen = true;
                return Event::Froze {
                    bias0_rps: self.bias0,
                    q0: self.q0,
                    turned: self.turned,
                };
            }
            return Event::None;
        }
        self.last = Some(m);
        self.since = Some(t);
        self.bias0 = bias_rps;
        self.q0 = q;
        self.turned = Vec3::ZERO;
        if self.frozen {
            self.thaw = self.thaw.saturating_add(1);
            if self.thaw >= THAW_SAMPLES {
                self.frozen = false;
                self.thaw = 0;
                return Event::Thawed;
            }
        }
        Event::None
    }
}

/// The yaw, rad, of `q0` turned in the body by `turned` (a rotation
/// vector): where the gyro says the heading is now.
#[must_use]
pub fn yaw_after(q0: Quat, turned: Vec3) -> f32 {
    q0.compose(Quat::from_rotvec(turned))
        .normalize()
        .to_euler()
        .z
}

impl Estimator {
    /// One compass reading through the frozen check. When the compass is
    /// found frozen, what its frozen samples taught the filter is undone:
    /// the gyro bias goes back to its value when the reading first
    /// appeared, and the yaw is turned to where the gyro says it is (a
    /// heading reset, reported with its delta); the compass's refusal
    /// window is emptied, and the freeze is reported as an inconsistent
    /// compass.
    pub(crate) fn check_mag_frozen(&mut self, t: Timestamp, m: Vec3, rep: &mut Report) {
        match self.mag_frozen.on_sample(t, m, self.nav.q, self.nav.bg) {
            Event::Froze {
                bias0_rps,
                q0,
                turned,
            } => {
                self.pending.mag = None;
                self.mag_win.clear();
                self.mag_kept_reported = false;
                if bias0_rps.is_finite() {
                    self.nav.bg = bias0_rps;
                }
                if self.yaw_aligned {
                    let d = wrap_pi(yaw_after(q0, turned) - self.nav.q.to_euler().z);
                    if d.is_finite() {
                        self.turn_yaw(d);
                        rep.heading_reset = true;
                        rep.heading_delta_rad = wrap_pi(rep.heading_delta_rad + d);
                    }
                }
                rep.mag_inconsistent = true;
            }
            Event::Thawed => self.mag_win.clear(),
            Event::None => {}
        }
    }
}

#[cfg(test)]
mod tests;
