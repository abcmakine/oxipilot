// SPDX-License-Identifier: BSD-3-Clause
//! Guided targets (ADR-0057 NP4): the point of a `DO_REPOSITION` and the
//! height of a `DO_CHANGE_ALTITUDE`, as the local point Hold flies to. A
//! global point needs the estimator's origin; a height above mean sea
//! level is taken on the origin's scale (`Setpoint::alt_amsl_mm`'s).

use super::*;

/// What a guided command asks for, before it becomes a local point.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct GuidedTarget {
    /// Latitude, 1e-7 degree; with `lon_1e7`, both 0: keep the
    /// horizontal point.
    pub(crate) lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub(crate) lon_1e7: i32,
    /// Height, m, on the scale `amsl` names; NaN: keep the height.
    pub(crate) alt_m: f32,
    /// `alt_m` is above mean sea level, not above home.
    pub(crate) amsl: bool,
}

impl Navigator {
    /// The height above home of `alt_m` (above mean sea level when
    /// `amsl`): `None` for a sea-level height without an origin, or one
    /// that is not finite.
    pub(crate) fn height_above_home(
        &self,
        st: &core_types::State,
        alt_m: f32,
        amsl: bool,
    ) -> Option<f32> {
        let h = if amsl {
            let o = estimator_origin(st)?;
            #[allow(clippy::cast_precision_loss, reason = "mm of a height")]
            let origin_m = o.alt_mm as f32 * 1e-3;
            alt_m - origin_m - self.home_alt_m
        } else {
            alt_m
        };
        h.is_finite().then_some(h)
    }

    /// The local point of `g`: its global point (or `keep_ne`, local
    /// north and east), at its height (or `keep_alt_m`, a local height).
    /// `None`: a global point or a sea-level height without the
    /// estimator's origin, or a point that is not finite.
    pub(crate) fn guided_point(
        &self,
        st: &core_types::State,
        g: GuidedTarget,
        keep_ne: [f32; 2],
        keep_alt_m: f32,
    ) -> Option<Vec3> {
        let alt_m = if g.alt_m.is_nan() {
            keep_alt_m
        } else {
            self.home_alt_m + self.height_above_home(st, g.alt_m, g.amsl)?
        };
        let ne = if g.lat_1e7 == 0 && g.lon_1e7 == 0 {
            keep_ne
        } else {
            let p = core_mission::local_target(st, self.home_alt_m, g.lat_1e7, g.lon_1e7, 0.0)?;
            [p.x, p.y]
        };
        let p = Vec3::new(ne[0], ne[1], -alt_m);
        (p.x.is_finite() && p.y.is_finite() && p.z.is_finite()).then_some(p)
    }
}
