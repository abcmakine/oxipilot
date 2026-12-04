// SPDX-License-Identifier: BSD-3-Clause
//! The checks a fence or rally upload passes before it is kept (ADR-0057
//! NP1). Only ranges are checked here: whether a fence's polygons are
//! whole is `core_types::fence_plan_break` (NP6, checked by the link
//! before an upload is put in force) and where the vehicle stands against
//! them is `core_compliance::zones`. An upload is all or nothing, as the
//! mission's.

use core_types::{FenceItem, FenceShape, RallyPoint};

use crate::MAX_ALT_M;

/// Largest fence circle accepted, m.
pub const MAX_FENCE_RADIUS_M: f32 = 100_000.0;

fn position_ok(lat_1e7: i32, lon_1e7: i32) -> bool {
    (-900_000_000..=900_000_000).contains(&lat_1e7)
        && (-1_800_000_000..=1_800_000_000).contains(&lon_1e7)
}

fn alt_ok(a: f32) -> bool {
    a.is_finite() && (0.0..=MAX_ALT_M).contains(&a)
}

/// Whether one fence item is within range: a polygon has three vertices
/// or more, a circle a positive finite radius.
#[must_use]
pub fn fence_item_valid(it: &FenceItem) -> bool {
    let shape_ok = match it.shape {
        FenceShape::PolygonInclusion { vertices } | FenceShape::PolygonExclusion { vertices } => {
            vertices >= 3
        }
        FenceShape::CircleInclusion { radius_m } | FenceShape::CircleExclusion { radius_m } => {
            radius_m.is_finite() && radius_m > 0.0 && radius_m <= MAX_FENCE_RADIUS_M
        }
        FenceShape::ReturnPoint { alt_m } => alt_ok(alt_m),
    };
    shape_ok && position_ok(it.lat_1e7, it.lon_1e7)
}

/// Whether one rally point is within range.
#[must_use]
pub fn rally_point_valid(p: &RallyPoint) -> bool {
    position_ok(p.lat_1e7, p.lon_1e7) && alt_ok(p.alt_m)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(shape: FenceShape) -> FenceItem {
        FenceItem {
            shape,
            lat_1e7: 410_000_000,
            lon_1e7: 290_000_000,
        }
    }

    #[test]
    fn a_polygon_needs_three_vertices_and_a_circle_a_real_radius() {
        assert!(fence_item_valid(&at(FenceShape::PolygonInclusion {
            vertices: 3
        })));
        assert!(!fence_item_valid(&at(FenceShape::PolygonExclusion {
            vertices: 2
        })));
        assert!(fence_item_valid(&at(FenceShape::CircleExclusion {
            radius_m: 50.0
        })));
        for r in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            assert!(!fence_item_valid(&at(FenceShape::CircleInclusion {
                radius_m: r
            })));
        }
    }

    #[test]
    fn a_position_off_the_globe_is_refused() {
        let mut it = at(FenceShape::ReturnPoint { alt_m: 10.0 });
        assert!(fence_item_valid(&it));
        it.lat_1e7 = 910_000_000;
        assert!(!fence_item_valid(&it));
        let p = RallyPoint {
            lat_1e7: 410_000_000,
            lon_1e7: 1_810_000_000,
            alt_m: 20.0,
        };
        assert!(!rally_point_valid(&p));
        assert!(rally_point_valid(&RallyPoint {
            lon_1e7: 290_000_000,
            ..p
        }));
        assert!(!rally_point_valid(&RallyPoint {
            lon_1e7: 290_000_000,
            alt_m: f32::NAN,
            ..p
        }));
    }
}
