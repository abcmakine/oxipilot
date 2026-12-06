// SPDX-License-Identifier: BSD-3-Clause
//! The plans a vehicle keeps besides its mission: fence items and rally
//! points (ADR-0057 NP1). They are stored and served (uploaded, downloaded,
//! kept across a reboot). The core measures the fence's zones each step
//! (NP6, `core_compliance::zones`); the rally points are NP5's. The mission's own items are [`crate::MissionItem`].
//!
//! Positions are global (`lat_1e7`, `lon_1e7`); heights are above home,
//! like MAVLink `MAV_FRAME_GLOBAL_RELATIVE_ALT`.

/// Which plan: MAVLink's `MAV_MISSION_TYPE` (0 mission, 1 fence, 2 rally).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum PlanKind {
    /// The mission (`MAV_MISSION_TYPE_MISSION`).
    Mission,
    /// The fence (`MAV_MISSION_TYPE_FENCE`).
    Fence,
    /// The rally points (`MAV_MISSION_TYPE_RALLY`).
    Rally,
}

impl PlanKind {
    /// The three, in `MAV_MISSION_TYPE` order.
    pub const ALL: [Self; 3] = [Self::Mission, Self::Fence, Self::Rally];

    /// From `MAV_MISSION_TYPE`; `None` for another value (`ALL` = 255 too:
    /// it is meaningful only in a clear, which takes it apart).
    #[must_use]
    pub const fn from_mav(t: u8) -> Option<Self> {
        match t {
            0 => Some(Self::Mission),
            1 => Some(Self::Fence),
            2 => Some(Self::Rally),
            _ => None,
        }
    }

    /// Its `MAV_MISSION_TYPE`.
    #[must_use]
    pub const fn to_mav(self) -> u8 {
        match self {
            Self::Mission => 0,
            Self::Fence => 1,
            Self::Rally => 2,
        }
    }

    /// Its index in [`Self::ALL`].
    #[must_use]
    pub const fn index(self) -> usize {
        self.to_mav() as usize
    }
}

/// The shape a fence item belongs to (MAVLink `MAV_CMD_NAV_FENCE_*`).
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum FenceShape {
    /// A vertex of a polygon the vehicle must stay inside
    /// (`NAV_FENCE_POLYGON_VERTEX_INCLUSION`).
    PolygonInclusion {
        /// Vertices of this polygon (the items that follow it, it included).
        vertices: u16,
    },
    /// A vertex of a polygon the vehicle must stay out of
    /// (`NAV_FENCE_POLYGON_VERTEX_EXCLUSION`).
    PolygonExclusion {
        /// Vertices of this polygon.
        vertices: u16,
    },
    /// A circle the vehicle must stay inside (`NAV_FENCE_CIRCLE_INCLUSION`).
    CircleInclusion {
        /// Radius, m.
        radius_m: f32,
    },
    /// A circle the vehicle must stay out of (`NAV_FENCE_CIRCLE_EXCLUSION`).
    CircleExclusion {
        /// Radius, m.
        radius_m: f32,
    },
    /// Where to go on a breach (`NAV_FENCE_RETURN_POINT`).
    ReturnPoint {
        /// Height above home, m.
        alt_m: f32,
    },
}

/// One fence item: a polygon vertex, a circle's centre or the return point.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct FenceItem {
    /// What it is.
    pub shape: FenceShape,
    /// Latitude, 1e-7 degree.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub lon_1e7: i32,
}

impl FenceItem {
    /// A placeholder for unused storage.
    pub const EMPTY: Self = Self {
        shape: FenceShape::ReturnPoint { alt_m: 0.0 },
        lat_1e7: 0,
        lon_1e7: 0,
    };
}

/// One rally point (`NAV_RALLY_POINT`): a place to return to besides home.
#[derive(Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RallyPoint {
    /// Latitude, 1e-7 degree.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub lon_1e7: i32,
    /// Height above home, m.
    pub alt_m: f32,
}

impl RallyPoint {
    /// A placeholder for unused storage.
    pub const EMPTY: Self = Self {
        lat_1e7: 0,
        lon_1e7: 0,
        alt_m: 0.0,
    };
}

/// The first item that breaks the fence plan's polygons, `None` when they
/// are whole (ADR-0057 NP6): a polygon vertex says how many vertices its
/// polygon has, and that many items of the same kind and count follow
/// from it (it included). Circles and the return point stand alone.
/// `item(i)` gives item `i` of a plan of `len` items. Checked on an upload
/// before the plan is put in force, and by the core when it takes one.
#[must_use]
pub fn fence_plan_break(len: usize, item: impl Fn(usize) -> Option<FenceItem>) -> Option<usize> {
    let mut i = 0;
    while i < len {
        let Some(first) = item(i) else {
            return Some(i);
        };
        let n = match first.shape {
            FenceShape::PolygonInclusion { vertices }
            | FenceShape::PolygonExclusion { vertices } => {
                if vertices < 3 {
                    return Some(i);
                }
                usize::from(vertices)
            }
            FenceShape::CircleInclusion { .. }
            | FenceShape::CircleExclusion { .. }
            | FenceShape::ReturnPoint { .. } => 1,
        };
        let mut k = 1;
        while k < n {
            let at = i.saturating_add(k);
            match item(at) {
                Some(v) if at < len && v.shape == first.shape => {}
                _ => return Some(at.min(len)),
            }
            k += 1;
        }
        i = i.saturating_add(n);
    }
    None
}
