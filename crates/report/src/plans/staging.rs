// SPDX-License-Identifier: BSD-3-Clause
//! The upload room the three plans share (one upload at a time): a fence
//! item or a rally point is held there as a mission item that carries its
//! fields without loss, so one typed buffer serves all three and the
//! mission upload is handed to the core as it is (`Inputs::mission` is a
//! slice of mission items).
//!
//! The carrier is a `Waypoint`: latitude and longitude as they are, the
//! fence shape's tag in `hold_s` and its value (vertex count, radius,
//! height) in `alt_m`; every value fits an `f32` exactly (a tag below 5, a
//! vertex count below 65536, the others already `f32`).

use core_types::{FenceItem, FenceShape, MissionItem, RallyPoint};

const POLYGON_IN: f32 = 0.0;
const POLYGON_OUT: f32 = 1.0;
const CIRCLE_IN: f32 = 2.0;
const CIRCLE_OUT: f32 = 3.0;
const RETURN_POINT: f32 = 4.0;

const fn carrier(lat_1e7: i32, lon_1e7: i32, alt_m: f32, tag: f32) -> MissionItem {
    MissionItem::Waypoint {
        lat_1e7,
        lon_1e7,
        alt_m,
        hold_s: tag,
        accept_radius_m: 0.0,
    }
}

/// A fence item in the upload room.
#[must_use]
pub fn from_fence(f: FenceItem) -> MissionItem {
    let (tag, value) = match f.shape {
        FenceShape::PolygonInclusion { vertices } => (POLYGON_IN, f32::from(vertices)),
        FenceShape::PolygonExclusion { vertices } => (POLYGON_OUT, f32::from(vertices)),
        FenceShape::CircleInclusion { radius_m } => (CIRCLE_IN, radius_m),
        FenceShape::CircleExclusion { radius_m } => (CIRCLE_OUT, radius_m),
        FenceShape::ReturnPoint { alt_m } => (RETURN_POINT, alt_m),
    };
    carrier(f.lat_1e7, f.lon_1e7, value, tag)
}

/// The fence item held in the upload room ([`from_fence`]); anything else
/// reads as [`FenceItem::EMPTY`].
#[must_use]
pub fn to_fence(m: MissionItem) -> FenceItem {
    let MissionItem::Waypoint {
        lat_1e7,
        lon_1e7,
        alt_m: v,
        hold_s: tag,
        ..
    } = m
    else {
        return FenceItem::EMPTY;
    };
    // `as` saturates; the value came from a `u16`.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let vertices = v as u16;
    let shape = if tag == POLYGON_IN {
        FenceShape::PolygonInclusion { vertices }
    } else if tag == POLYGON_OUT {
        FenceShape::PolygonExclusion { vertices }
    } else if tag == CIRCLE_IN {
        FenceShape::CircleInclusion { radius_m: v }
    } else if tag == CIRCLE_OUT {
        FenceShape::CircleExclusion { radius_m: v }
    } else if tag == RETURN_POINT {
        FenceShape::ReturnPoint { alt_m: v }
    } else {
        return FenceItem::EMPTY;
    };
    FenceItem {
        shape,
        lat_1e7,
        lon_1e7,
    }
}

/// A rally point in the upload room.
#[must_use]
pub const fn from_rally(r: RallyPoint) -> MissionItem {
    carrier(r.lat_1e7, r.lon_1e7, r.alt_m, 0.0)
}

/// The rally point held in the upload room ([`from_rally`]); anything
/// else reads as [`RallyPoint::EMPTY`].
#[must_use]
pub const fn to_rally(m: MissionItem) -> RallyPoint {
    match m {
        MissionItem::Waypoint {
            lat_1e7,
            lon_1e7,
            alt_m,
            ..
        } => RallyPoint {
            lat_1e7,
            lon_1e7,
            alt_m,
        },
        _ => RallyPoint::EMPTY,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_fence_shape_and_rally_point_comes_back_unchanged() {
        let shapes = [
            FenceShape::PolygonInclusion { vertices: 3 },
            FenceShape::PolygonExclusion { vertices: u16::MAX },
            FenceShape::CircleInclusion { radius_m: 120.5 },
            FenceShape::CircleExclusion { radius_m: 0.25 },
            FenceShape::ReturnPoint { alt_m: -12.0 },
        ];
        for shape in shapes {
            let f = FenceItem {
                shape,
                lat_1e7: -899_999_999,
                lon_1e7: 1_799_999_999,
            };
            assert_eq!(to_fence(from_fence(f)), f);
        }
        let r = RallyPoint {
            lat_1e7: 410_000_001,
            lon_1e7: -290_000_000,
            alt_m: 35.5,
        };
        assert_eq!(to_rally(from_rally(r)), r);
    }

    #[test]
    fn what_is_not_a_carrier_reads_as_empty() {
        assert_eq!(to_fence(MissionItem::Land), FenceItem::EMPTY);
        assert_eq!(to_rally(MissionItem::ReturnToLaunch), RallyPoint::EMPTY);
        assert_eq!(to_fence(carrier(1, 2, 3.0, 9.0)), FenceItem::EMPTY);
    }
}
