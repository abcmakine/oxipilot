// SPDX-License-Identifier: BSD-3-Clause
//! The declination the compass heading is turned by (ADR-0041 part 8,
//! decision 5, as far as today's filter can follow it; an interim step
//! ahead of package E5, DL-new-decl).
//!
//! The order of the sources is decision 5's: today's filter has no Earth
//! field states, so the first source is the world magnetic model
//! ([`crate::magmodel`]) at the GNSS position; without one, the configured
//! value ([`EstimatorConfig::mag_declination_rad`], the parameter
//! `EKF_MAG_DECL`), which stands for EKF2's saved `EKF2_MAG_DECL`; it is
//! zero unless set. EKF2 also writes its declination back to the parameter
//! on disarm, and fuses the declination as an observation while the
//! compass is the only heading aid; both are E5's.
//!
//! The model is looked up at the first GNSS origin and again when the
//! position has moved [`LOOKUP_MOVE_1E7`] from the last lookup; a new value
//! is applied when it differs from the one in use by more than
//! [`APPLY_CHANGE_RAD`] (EKF2 applies a model value that changed by more
//! than a degree). The model's strength and inclination are kept for the
//! compass's field check ([`crate::mag_check::MagWindow::matches_model`]).

use crate::magmodel::{self, MagField};
use crate::{Estimator, Report};
use core_math::QuatExt;
use core_math::ext::wrap_pi;
use core_types::{GnssFix, Quat, Vec3};

/// The model is looked up again after the position moved this far, in
/// latitude or longitude, from the last lookup, 1e-7 degree (0.1 degree,
/// about 11 km of latitude): the table's cells are 10 degrees wide and
/// interpolated, so the value changes smoothly in between.
pub const LOOKUP_MOVE_1E7: i64 = 1_000_000;

/// A model declination is applied when it differs from the one in use by
/// more than this, rad (1 degree, as EKF2).
pub const APPLY_CHANGE_RAD: f32 = 1.0 * core::f32::consts::PI / 180.0;

/// The declination in use and where it came from.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Declination {
    /// In use, rad, positive towards east.
    rad: f32,
    /// Where the model was last looked up, 1e-7 degree.
    at: Option<(i32, i32)>,
    /// The model's field there; [`MagField::NEUTRAL`] before a lookup that
    /// gave a value.
    field: MagField,
    /// The model's declination is the one in use.
    from_model: bool,
}

impl Declination {
    /// The configured value until a GNSS position gives the model's.
    #[must_use]
    pub const fn new(configured_rad: f32) -> Self {
        Self {
            rad: if configured_rad.is_finite() {
                configured_rad
            } else {
                0.0
            },
            at: None,
            field: MagField::NEUTRAL,
            from_model: false,
        }
    }

    /// The declination in use, rad.
    #[must_use]
    pub const fn rad(&self) -> f32 {
        self.rad
    }

    /// The model's field at the last lookup ([`MagField::is_known`] false
    /// before one).
    #[must_use]
    pub const fn field(&self) -> MagField {
        self.field
    }

    /// Whether the model's declination is in use.
    #[must_use]
    pub const fn from_model(&self) -> bool {
        self.from_model
    }

    /// A GNSS position. `Some(new minus old declination)`, rad, when the
    /// declination in use changed.
    pub fn on_position(&mut self, lat_1e7: i32, lon_1e7: i32) -> Option<f32> {
        if let Some((a, b)) = self.at {
            let moved = (i64::from(lat_1e7) - i64::from(a)).abs() >= LOOKUP_MOVE_1E7
                || (i64::from(lon_1e7) - i64::from(b)).abs() >= LOOKUP_MOVE_1E7;
            if !moved {
                return None;
            }
        }
        self.at = Some((lat_1e7, lon_1e7));
        let m = magmodel::lookup(lat_1e7, lon_1e7);
        if !m.is_known() || !m.declination_rad.is_finite() {
            return None;
        }
        self.field = m;
        let change = wrap_pi(m.declination_rad - self.rad);
        if self.from_model && change.abs() <= APPLY_CHANGE_RAD {
            return None;
        }
        self.from_model = true;
        self.rad = m.declination_rad;
        Some(change)
    }
}

impl Estimator {
    /// A GNSS fix's position updates the declination (after the origin is
    /// set). The first model value turns the yaw with it: until then the
    /// heading came from the compass under the configured declination and
    /// no GNSS velocity had been fused, so the yaw is off by exactly the
    /// change; in the air it is reported as a heading reset. A later change (a degree
    /// after a long flight) is left to the compass fusion.
    pub(crate) fn update_declination(&mut self, g: &GnssFix, rep: &mut Report) {
        if self.origin.is_none() {
            return;
        }
        let first = !self.decl.from_model();
        let Some(change) = self.decl.on_position(g.lat_1e7, g.lon_1e7) else {
            return;
        };
        // The refused samples were judged against the old declination.
        self.mag_win.clear();
        if first && self.yaw_aligned && change != 0.0 {
            self.turn_yaw(change);
            // In the air the caller carries the turn into its held heading;
            // on the ground (the usual case: the first fix before arming)
            // there is none, and a warning at every boot would be noise.
            if !self.ground_hint {
                rep.heading_reset = true;
                rep.heading_delta_rad = wrap_pi(rep.heading_delta_rad + change);
            }
        }
    }

    /// Turns the attitude about the world z by `d`, rad: the yaw changes by
    /// `d`. The covariance is kept (a known turn adds no uncertainty).
    pub(crate) fn turn_yaw(&mut self, d: f32) {
        self.nav.q = Quat::from_rotvec(Vec3::new(0.0, 0.0, d))
            .compose(self.nav.q)
            .normalize();
    }

    /// The declination in use, rad, positive towards east: the world
    /// magnetic model's at the GNSS position once there is one, the
    /// configured value before.
    #[must_use]
    pub const fn declination_rad(&self) -> f32 {
        self.decl.rad()
    }
}
