// SPDX-License-Identifier: BSD-3-Clause
//! A scenario's fence plan (ADR-0057 NP6): the `zones` of a `fence` event,
//! as a ground station would upload them (`MAV_MISSION_TYPE_FENCE`), given
//! north and east of the simulation origin and turned into latitude and
//! longitude at the upload, as a mission's waypoints are.
//!
//! ```toml
//! [[events]]
//! t_s = 0.5
//! kind = "fence"                 # zones = [] clears the plan
//! zones = [
//!   { zone = "polygon_inclusion", vertices = [[-40.0, -40.0], [-40.0, 40.0],
//!                                             [40.0, 40.0], [40.0, -40.0]] },
//!   { zone = "circle_exclusion", north_m = 20.0, east_m = 0.0, radius_m = 5.0 },
//! ]                              # also polygon_exclusion, circle_inclusion
//! ```

use core_types::{FenceItem, FenceShape};
use serde::Deserialize;
use sim_sensors::GeoOrigin;

use super::finite_in;

/// One zone of a `fence` event.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(tag = "zone", rename_all = "snake_case", deny_unknown_fields)]
pub enum FenceEntry {
    /// A polygon the vehicle must stay inside.
    PolygonInclusion {
        /// Its vertices, `[north, east]` of the origin, m, in order.
        vertices: Vec<[f32; 2]>,
    },
    /// A polygon the vehicle must stay out of.
    PolygonExclusion {
        /// Its vertices, `[north, east]` of the origin, m, in order.
        vertices: Vec<[f32; 2]>,
    },
    /// A circle the vehicle must stay inside.
    CircleInclusion {
        /// Centre north of the origin, m.
        north_m: f32,
        /// Centre east of the origin, m.
        east_m: f32,
        /// Radius, m.
        radius_m: f32,
    },
    /// A circle the vehicle must stay out of.
    CircleExclusion {
        /// Centre north of the origin, m.
        north_m: f32,
        /// Centre east of the origin, m.
        east_m: f32,
        /// Radius, m.
        radius_m: f32,
    },
}

/// Latitude and longitude of the point `ne` of the origin, as the simulated
/// receiver would report it (`MissionEntry`'s conversion).
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    reason = "offsets within 10 km, as the simulated receiver"
)]
fn global(origin: &GeoOrigin, ne: [f32; 2]) -> (i32, i32) {
    let earth_radius_m = 6_378_137.0_f32;
    let rad_to_1e7deg = 180.0 / core::f32::consts::PI * 1e7;
    let lat0_rad = origin.lat_1e7 as f32 * 1e-7 * core::f32::consts::PI / 180.0;
    let dlat = ne[0] / earth_radius_m * rad_to_1e7deg;
    let dlon = ne[1] / (earth_radius_m * lat0_rad.cos()) * rad_to_1e7deg;
    (
        origin.lat_1e7.saturating_add(dlat.round() as i32),
        origin.lon_1e7.saturating_add(dlon.round() as i32),
    )
}

impl FenceEntry {
    /// Pushes the zone's fence items onto `out`.
    pub(super) fn push_items(&self, origin: &GeoOrigin, out: &mut Vec<FenceItem>) {
        let mut put = |shape: FenceShape, ne: [f32; 2]| {
            let (lat_1e7, lon_1e7) = global(origin, ne);
            out.push(FenceItem {
                shape,
                lat_1e7,
                lon_1e7,
            });
        };
        match self {
            Self::PolygonInclusion { vertices } | Self::PolygonExclusion { vertices } => {
                let n = u16::try_from(vertices.len()).unwrap_or(u16::MAX);
                let shape = if matches!(self, Self::PolygonInclusion { .. }) {
                    FenceShape::PolygonInclusion { vertices: n }
                } else {
                    FenceShape::PolygonExclusion { vertices: n }
                };
                for v in vertices {
                    put(shape, *v);
                }
            }
            Self::CircleInclusion {
                north_m,
                east_m,
                radius_m,
            } => put(
                FenceShape::CircleInclusion {
                    radius_m: *radius_m,
                },
                [*north_m, *east_m],
            ),
            Self::CircleExclusion {
                north_m,
                east_m,
                radius_m,
            } => put(
                FenceShape::CircleExclusion {
                    radius_m: *radius_m,
                },
                [*north_m, *east_m],
            ),
        }
    }

    /// Whether the values are finite and in range: a polygon has three
    /// vertices or more, a circle a positive radius.
    pub(super) fn valid(&self) -> bool {
        let near = |v: f32| finite_in(v, -10_000.0, 10_000.0);
        match self {
            Self::PolygonInclusion { vertices } | Self::PolygonExclusion { vertices } => {
                (3..=64).contains(&vertices.len())
                    && vertices.iter().all(|v| near(v[0]) && near(v[1]))
            }
            Self::CircleInclusion {
                north_m,
                east_m,
                radius_m,
            }
            | Self::CircleExclusion {
                north_m,
                east_m,
                radius_m,
            } => near(*north_m) && near(*east_m) && finite_in(*radius_m, 0.1, 10_000.0),
        }
    }
}
