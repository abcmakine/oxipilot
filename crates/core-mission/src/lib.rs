// SPDX-License-Identifier: BSD-3-Clause
//! Mission storage and validation.
//!
//! The mission is a fixed array of at most
//! [`MAX_MISSION_ITEMS`](core_types::MAX_MISSION_ITEMS) items; an upload
//! replaces it **atomically**: either every item is valid and the whole list
//! is stored, or nothing changes. Flying the mission (which item is active,
//! when it is reached) is the autopilot's job; this crate only answers what
//! the items are and where they are in the local frame.

#![no_std]
#![forbid(clippy::mem_forget)]

use core_types::geo::LocalOrigin;
use core_types::{MAX_MISSION_ITEMS, MissionError, MissionItem, State, Vec3};

pub mod params;
pub use params::{LandingParams, ReturnParams};

/// Highest height above home accepted in an item, m.
pub const MAX_ALT_M: f32 = 1000.0;
/// Longest hold accepted in a waypoint, s.
pub const MAX_HOLD_S: f32 = 3600.0;
/// Acceptance radius used when an item gives 0 or less, m.
pub const DEFAULT_ACCEPT_RADIUS_M: f32 = 1.0;

/// The stored mission.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Mission {
    items: [MissionItem; MAX_MISSION_ITEMS],
    count: usize,
}

impl Default for Mission {
    fn default() -> Self {
        Self::new()
    }
}

impl Mission {
    /// Empty mission.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: [MissionItem::Land; MAX_MISSION_ITEMS],
            count: 0,
        }
    }

    /// Number of items.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.count
    }

    /// Whether there are no items.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Item `index`.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<MissionItem> {
        self.items[..self.count].get(index).copied()
    }

    /// Replaces the mission with `items` if all of them are valid.
    ///
    /// # Errors
    /// Too many items or the first invalid item; the stored mission is then
    /// unchanged.
    pub fn replace(&mut self, items: &[MissionItem]) -> Result<(), MissionError> {
        if items.len() > MAX_MISSION_ITEMS {
            return Err(MissionError::TooManyItems);
        }
        if let Some(i) = items.iter().position(|it| !valid(it)) {
            return Err(MissionError::InvalidItem {
                index: u16::try_from(i).unwrap_or(u16::MAX),
            });
        }
        self.items[..items.len()].copy_from_slice(items);
        self.count = items.len();
        Ok(())
    }
}

fn valid(it: &MissionItem) -> bool {
    let alt_ok = |a: f32| a.is_finite() && (0.0..=MAX_ALT_M).contains(&a);
    match *it {
        MissionItem::Takeoff { alt_m } => alt_ok(alt_m) && alt_m > 0.0,
        MissionItem::Waypoint {
            lat_1e7,
            lon_1e7,
            alt_m,
            hold_s,
            accept_radius_m,
        } => {
            (-900_000_000..=900_000_000).contains(&lat_1e7)
                && (-1_800_000_000..=1_800_000_000).contains(&lon_1e7)
                && alt_ok(alt_m)
                && hold_s.is_finite()
                && (0.0..=MAX_HOLD_S).contains(&hold_s)
                && accept_radius_m.is_finite()
        }
        MissionItem::Land | MissionItem::ReturnToLaunch => true,
    }
}

/// Local NED target of a waypoint: horizontal from the estimator's origin,
/// height above `home_alt_m` (local up). `None` without a GNSS origin.
#[must_use]
pub fn local_target(
    st: &State,
    home_alt_m: f32,
    lat_1e7: i32,
    lon_1e7: i32,
    alt_m: f32,
) -> Option<Vec3> {
    if st.origin_lat_1e7 == 0 && st.origin_lon_1e7 == 0 {
        return None;
    }
    let o = LocalOrigin::new(st.origin_lat_1e7, st.origin_lon_1e7, st.origin_alt_mm);
    let p = o.to_ned(lat_1e7, lon_1e7, st.origin_alt_mm);
    Some(Vec3::new(p.x, p.y, -(home_alt_m + alt_m)))
}

/// Acceptance radius of a waypoint (default when not positive).
#[must_use]
pub fn accept_radius(r: f32) -> f32 {
    if r > 0.0 { r } else { DEFAULT_ACCEPT_RADIUS_M }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wp(lat_1e7: i32, alt_m: f32) -> MissionItem {
        MissionItem::Waypoint {
            lat_1e7,
            lon_1e7: 290_000_000,
            alt_m,
            hold_s: 0.0,
            accept_radius_m: 2.0,
        }
    }

    #[test]
    fn valid_mission_is_stored_whole() {
        let mut m = Mission::new();
        let items = [
            MissionItem::Takeoff { alt_m: 10.0 },
            wp(410_000_000, 15.0),
            MissionItem::ReturnToLaunch,
        ];
        assert_eq!(m.replace(&items), Ok(()));
        assert_eq!(m.len(), 3);
        assert_eq!(m.get(1), Some(items[1]));
        assert_eq!(m.get(3), None);
    }

    #[test]
    fn one_bad_item_rejects_the_upload_and_keeps_the_old_mission() {
        let mut m = Mission::new();
        m.replace(&[MissionItem::Takeoff { alt_m: 5.0 }]).unwrap();
        for bad in [
            wp(910_000_000, 10.0),
            wp(410_000_000, f32::NAN),
            wp(410_000_000, -1.0),
            MissionItem::Takeoff { alt_m: 0.0 },
        ] {
            assert_eq!(
                m.replace(&[MissionItem::Land, bad]),
                Err(MissionError::InvalidItem { index: 1 })
            );
        }
        assert_eq!(m.len(), 1);
        assert_eq!(m.get(0), Some(MissionItem::Takeoff { alt_m: 5.0 }));
    }

    #[test]
    fn too_many_items_are_refused_and_empty_clears() {
        let mut m = Mission::new();
        let many = [MissionItem::Land; MAX_MISSION_ITEMS + 1];
        assert_eq!(m.replace(&many), Err(MissionError::TooManyItems));
        m.replace(&[MissionItem::Land]).unwrap();
        m.replace(&[]).unwrap();
        assert!(m.is_empty());
    }

    #[test]
    fn waypoint_target_is_relative_to_the_estimator_origin_and_home() {
        let st = State {
            origin_lat_1e7: 410_000_000,
            origin_lon_1e7: 290_000_000,
            ..State::default()
        };
        let p = local_target(&st, -2.0, 410_010_000, 290_000_000, 10.0).unwrap();
        assert!((p.x - 111.32).abs() < 0.1, "{p:?}");
        assert!((p.z + 8.0).abs() < 1e-5);
        assert_eq!(local_target(&State::default(), 0.0, 1, 1, 1.0), None);
        assert_eq!(accept_radius(0.0), DEFAULT_ACCEPT_RADIUS_M);
    }
}
