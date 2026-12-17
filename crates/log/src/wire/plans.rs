// SPDX-License-Identifier: BSD-3-Clause
//! Mission and fence plans and the compliance configuration.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::{
    ComplianceConfig, FenceAction, FenceItem, FenceShape, GeofenceConfig, MissionError, MissionItem,
};

impl Wire for MissionItem {
    fn put(&self, w: &mut Writer<'_>) {
        match *self {
            Self::Takeoff { alt_m } => {
                0u8.put(w);
                alt_m.put(w);
            }
            Self::Waypoint {
                lat_1e7,
                lon_1e7,
                alt_m,
                hold_s,
                accept_radius_m,
            } => {
                1u8.put(w);
                lat_1e7.put(w);
                lon_1e7.put(w);
                alt_m.put(w);
                hold_s.put(w);
                accept_radius_m.put(w);
            }
            Self::Land => 2u8.put(w),
            Self::ReturnToLaunch => 3u8.put(w),
            Self::ChangeSpeed { speed_mps } => {
                4u8.put(w);
                speed_mps.put(w);
            }
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::Takeoff {
                alt_m: Wire::get(r)?,
            },
            1 => Self::Waypoint {
                lat_1e7: Wire::get(r)?,
                lon_1e7: Wire::get(r)?,
                alt_m: Wire::get(r)?,
                hold_s: Wire::get(r)?,
                accept_radius_m: Wire::get(r)?,
            },
            2 => Self::Land,
            3 => Self::ReturnToLaunch,
            4 => Self::ChangeSpeed {
                speed_mps: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}

/// A fence plan item (ADR-0057 NP6): the shape's tag and value, then the
/// position.
impl Wire for FenceItem {
    fn put(&self, w: &mut Writer<'_>) {
        match self.shape {
            FenceShape::PolygonInclusion { vertices } => {
                0u8.put(w);
                vertices.put(w);
            }
            FenceShape::PolygonExclusion { vertices } => {
                1u8.put(w);
                vertices.put(w);
            }
            FenceShape::CircleInclusion { radius_m } => {
                2u8.put(w);
                radius_m.put(w);
            }
            FenceShape::CircleExclusion { radius_m } => {
                3u8.put(w);
                radius_m.put(w);
            }
            FenceShape::ReturnPoint { alt_m } => {
                4u8.put(w);
                alt_m.put(w);
            }
        }
        self.lat_1e7.put(w);
        self.lon_1e7.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let shape = match u8::get(r)? {
            0 => FenceShape::PolygonInclusion {
                vertices: Wire::get(r)?,
            },
            1 => FenceShape::PolygonExclusion {
                vertices: Wire::get(r)?,
            },
            2 => FenceShape::CircleInclusion {
                radius_m: Wire::get(r)?,
            },
            3 => FenceShape::CircleExclusion {
                radius_m: Wire::get(r)?,
            },
            4 => FenceShape::ReturnPoint {
                alt_m: Wire::get(r)?,
            },
            t => return Err(DecodeError::BadTag(t)),
        };
        Ok(Self {
            shape,
            lat_1e7: Wire::get(r)?,
            lon_1e7: Wire::get(r)?,
        })
    }
}

impl Wire for MissionError {
    fn put(&self, w: &mut Writer<'_>) {
        match *self {
            Self::TooManyItems => 0u8.put(w),
            Self::InvalidItem { index } => {
                1u8.put(w);
                index.put(w);
            }
            Self::Busy => 2u8.put(w),
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        Ok(match u8::get(r)? {
            0 => Self::TooManyItems,
            1 => Self::InvalidItem {
                index: Wire::get(r)?,
            },
            2 => Self::Busy,
            t => return Err(DecodeError::BadTag(t)),
        })
    }
}
wire_enum!(FenceAction {
    Warn = 0,
    Return = 1,
    Land = 2,
});
wire_struct!(GeofenceConfig {
    enabled,
    max_radius_m,
    max_alt_m,
    margin_m,
    action,
});
wire_struct!(ComplianceConfig {
    geofence,
    remote_id_required,
    traffic_required,
    bench_profile,
});
