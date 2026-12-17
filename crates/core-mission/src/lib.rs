// SPDX-License-Identifier: BSD-3-Clause
//! Mission storage and validation, and the plans' stored form.
//!
//! The mission is kept in storage its owner lends ([`Mission::lend`]): a
//! slice sized from the MCU table (`[plans] mission`, ADR-0057 NP1) that
//! the firmware declares as a static and the SITL allocates once, so the
//! core stays MCU-independent and allocates nothing. An upload replaces
//! it **atomically**: either every item is valid and the whole list is
//! stored, or nothing changes. Flying the mission (which item is active,
//! when it is reached) is the autopilot's job; this crate only answers
//! what the items are and where they are in the local frame.
//!
//! [`plans`] checks fence items and rally points, which are stored and
//! served beside the mission; [`record`] is the form all three plans take
//! on the parameter store's medium, so they are kept across a reboot.

#![no_std]
#![forbid(clippy::mem_forget)]

use core_types::geo::LocalOrigin;
use core_types::{MissionError, MissionItem, State, Vec3};

pub mod params;
pub mod plans;
pub mod record;
pub use params::{LandingParams, ReturnParams};

/// Storage lent to a [`Mission`]: one item per slot, its length the
/// capacity.
pub type Storage<'s> = &'s mut [MissionItem];

/// Highest height above home accepted in an item, m.
pub const MAX_ALT_M: f32 = 1000.0;
/// Longest hold accepted in a waypoint, s.
pub const MAX_HOLD_S: f32 = 3600.0;
/// Acceptance radius used when an item gives 0 or less, m.
pub const DEFAULT_ACCEPT_RADIUS_M: f32 = 1.0;

/// The stored mission, in lent storage.
#[derive(PartialEq, Debug)]
pub struct Mission<'s> {
    items: Storage<'s>,
    count: usize,
}

impl Default for Mission<'_> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'s> Mission<'s> {
    /// Empty mission without storage: every non-empty upload is refused
    /// ([`MissionError::TooManyItems`]) until storage is lent.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            items: &mut [],
            count: 0,
        }
    }

    /// Takes `storage` as the mission's room; the mission is then empty.
    pub fn lend(&mut self, storage: Storage<'s>) {
        self.items = storage;
        self.count = 0;
    }

    /// Items the storage holds at most.
    #[must_use]
    pub const fn capacity(&self) -> usize {
        self.items.len()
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
        self.items().get(index).copied()
    }

    /// The stored items.
    #[must_use]
    pub fn items(&self) -> &[MissionItem] {
        self.items.get(..self.count).unwrap_or(&[])
    }

    /// Replaces the mission with `items` if all of them are valid.
    ///
    /// # Errors
    /// More items than the storage holds, or the first invalid item; the
    /// stored mission is then unchanged.
    pub fn replace(&mut self, items: &[MissionItem]) -> Result<(), MissionError> {
        if items.len() > self.items.len() {
            return Err(MissionError::TooManyItems);
        }
        if let Some(i) = items.iter().position(|it| !valid(it)) {
            return Err(MissionError::InvalidItem {
                index: u16::try_from(i).unwrap_or(u16::MAX),
            });
        }
        let Some(room) = self.items.get_mut(..items.len()) else {
            return Err(MissionError::TooManyItems);
        };
        room.copy_from_slice(items);
        self.count = items.len();
        Ok(())
    }
}

/// Whether one mission item is within the ranges an upload accepts (the
/// check [`Mission::replace`] makes for every item).
#[must_use]
pub fn item_valid(it: &MissionItem) -> bool {
    valid(it)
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
        // Any finite speed: not positive is "no change", a high one is
        // capped by the class when flown.
        MissionItem::ChangeSpeed { speed_mps } => speed_mps.is_finite(),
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
        let mut room = [MissionItem::Land; 8];
        let mut m = Mission::new();
        m.lend(&mut room);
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
        let mut room = [MissionItem::Land; 8];
        let mut m = Mission::new();
        m.lend(&mut room);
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
    fn a_full_store_refuses_keeps_the_old_mission_and_empty_clears() {
        let mut room = [MissionItem::Land; 4];
        let mut m = Mission::new();
        m.lend(&mut room);
        assert_eq!(m.capacity(), 4);
        m.replace(&[MissionItem::Takeoff { alt_m: 3.0 }]).unwrap();
        let many = [MissionItem::Land; 5];
        assert_eq!(m.replace(&many), Err(MissionError::TooManyItems));
        assert_eq!(m.items(), &[MissionItem::Takeoff { alt_m: 3.0 }]);
        m.replace(&many[..4]).unwrap();
        assert_eq!(m.len(), 4);
        m.replace(&[]).unwrap();
        assert!(m.is_empty());
    }

    #[test]
    fn without_lent_storage_only_an_empty_mission_is_taken() {
        let mut m = Mission::new();
        assert_eq!(
            m.replace(&[MissionItem::Land]),
            Err(MissionError::TooManyItems)
        );
        assert_eq!(m.replace(&[]), Ok(()));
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
