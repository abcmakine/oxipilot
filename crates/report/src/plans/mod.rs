// SPDX-License-Identifier: BSD-3-Clause
//! The vehicle's plans over MAVLink (ADR-0057 NP1): the mission, the fence
//! and the rally points, uploaded and downloaded with the mission protocol
//! (`MAV_MISSION_TYPE` 0, 1, 2) and kept across a reboot on the parameter
//! store's medium. One home for the firmware and the SITL, as the rest of
//! this crate.
//!
//! - [`Shelf`]: the fence and the rally points in force, and the upload
//!   room the three plans share, in storage its owner lends (the
//!   firmware's statics sized from the MCU table, the SITL's allocation);
//!   an upload is kept there until it is complete, so a partial upload
//!   leaves the plan in force;
//! - [`transfer`]: the protocol, one transfer at a time;
//! - [`convert`]: an item to and from `MISSION_ITEM_INT`;
//! - [`staging`]: a fence item or rally point in the shared upload room.
//!
//! The mission in force has one copy, the core's (`Inputs::mission`, so
//! the log has it): a completed mission upload is handed to it and is in
//! force once it answers `MissionAccepted`, and a mission download reads
//! the core's items ([`Action::ItemFromCore`]). Fence and rally are in
//! force once complete (a fence whose polygons are not whole is refused,
//! NP6); the owner hands the core the fence whenever
//! [`Shelf::fence_version`] moves (`Inputs::fence`). The rally points are
//! not used yet (NP5).

pub mod convert;
pub mod staging;
pub mod transfer;

pub use core_mission::record::Medium;
use core_mission::record::{self, Kept, Layout, SaveError};
use core_types::{FenceItem, MissionItem, PlanKind, RallyPoint};
use oxi_mavlink::MissionItemInt;

pub use transfer::{Action, Reply, Transfer};

/// A list in lent storage: its length is the capacity.
#[derive(Debug)]
pub struct List<'a, T> {
    items: &'a mut [T],
    len: usize,
}

impl<'a, T: Copy> List<'a, T> {
    /// An empty list in `items`.
    pub fn new(items: &'a mut [T]) -> Self {
        Self { items, len: 0 }
    }

    /// The items.
    #[must_use]
    pub fn items(&self) -> &[T] {
        self.items.get(..self.len).unwrap_or(&[])
    }

    /// Items it holds at most.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.items.len()
    }
}

/// The storage a [`Shelf`] borrows.
pub struct Room<'a> {
    /// Mission items the core holds (the storage lent to it).
    pub mission_capacity: usize,
    /// The upload room the three plans share; at least as long as the
    /// largest plan (a plan's capacity is no more than this).
    pub staging: &'a mut [MissionItem],
    /// The fence in force.
    pub fence: &'a mut [FenceItem],
    /// The rally points in force.
    pub rally: &'a mut [RallyPoint],
}

/// What happened to the plans kept on the medium at boot, or since.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Keeping {
    /// No medium: the plans last until the next power cycle.
    NoMedium,
    /// Kept on the medium.
    Kept,
    /// The last save failed: what is in force was not kept.
    Failed,
}

/// The fence and rally points in force, the mission's length, and the
/// upload being received.
pub struct Shelf<'a> {
    staging: &'a mut [MissionItem],
    mission_capacity: usize,
    /// Items of the core's mission (as it last accepted one).
    mission_len: usize,
    fence: List<'a, FenceItem>,
    rally: List<'a, RallyPoint>,
    /// The medium's slots; `None` without a medium.
    layout: Option<Layout>,
    kept: Kept,
    keeping: Keeping,
    /// Counts every change of the fence in force (its owner hands the
    /// fence to the core when it moved, ADR-0057 NP6).
    fence_version: u32,
}

impl<'a> Shelf<'a> {
    /// A shelf with nothing in it, kept nowhere.
    #[must_use]
    pub fn new(room: Room<'a>) -> Self {
        Self {
            staging: room.staging,
            mission_capacity: room.mission_capacity,
            mission_len: 0,
            fence: List::new(room.fence),
            rally: List::new(room.rally),
            layout: None,
            kept: Kept::default(),
            keeping: Keeping::NoMedium,
            fence_version: 0,
        }
    }

    fn ram_capacity(&self, kind: PlanKind) -> usize {
        let own = match kind {
            PlanKind::Mission => self.mission_capacity,
            PlanKind::Fence => self.fence.capacity(),
            PlanKind::Rally => self.rally.capacity(),
        };
        own.min(self.staging.len())
    }

    /// Loads the plans kept on `m` (boot): from now on every plan put in
    /// force is saved there, and a plan's capacity is no more than the
    /// medium holds. Returns the mission loaded, in the upload room, for
    /// the core: hand it over and tell the transfer
    /// ([`Transfer::loaded`]), so no upload overwrites it before the core
    /// answers.
    pub fn load(&mut self, m: &mut (dyn Medium + 'static)) -> &[MissionItem] {
        let room = PlanKind::ALL.map(|k| self.ram_capacity(k));
        let layout = Layout::new(m.len(), room);
        self.layout = Some(layout);
        self.keeping = Keeping::Kept;
        self.fence.len = record::load(m, &layout, &mut self.kept, self.fence.items);
        self.fence_version = self.fence_version.wrapping_add(1);
        self.rally.len = record::load(m, &layout, &mut self.kept, self.rally.items);
        let n = self.ram_capacity(PlanKind::Mission);
        let room = self.staging.get_mut(..n).unwrap_or(&mut []);
        let len = record::load(m, &layout, &mut self.kept, room);
        self.staging.get(..len).unwrap_or(&[])
    }

    /// Counts the changes of the fence in force: a value other than the
    /// last one seen means the core has not been handed the fence yet
    /// (ADR-0057 NP6).
    #[must_use]
    pub const fn fence_version(&self) -> u32 {
        self.fence_version
    }

    /// The first of the first `count` uploaded fence items that breaks a
    /// polygon ([`core_types::fence_plan_break`]), `None` when the
    /// polygons are whole (ADR-0057 NP6).
    #[must_use]
    pub fn staged_fence_break(&self, count: u16) -> Option<usize> {
        let staged = self.staging.get(..usize::from(count)).unwrap_or(&[]);
        core_types::fence_plan_break(staged.len(), |i| {
            staged.get(i).map(|m| staging::to_fence(*m))
        })
    }

    /// How the plans are kept.
    #[must_use]
    pub const fn keeping(&self) -> Keeping {
        self.keeping
    }

    /// Items plan `kind` takes at most: the smaller of its storage, the
    /// upload room and, with a medium, what the medium keeps.
    #[must_use]
    pub fn capacity(&self, kind: PlanKind) -> usize {
        let ram = self.ram_capacity(kind);
        self.layout.map_or(ram, |l| ram.min(l.room(kind)))
    }

    /// Items plan `kind` has in force.
    #[must_use]
    pub const fn len(&self, kind: PlanKind) -> usize {
        match kind {
            PlanKind::Mission => self.mission_len,
            PlanKind::Fence => self.fence.len,
            PlanKind::Rally => self.rally.len,
        }
    }

    /// Whether no plan has an item.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        PlanKind::ALL.iter().all(|&k| self.len(k) == 0)
    }

    /// The fence in force.
    #[must_use]
    pub fn fence(&self) -> &[FenceItem] {
        self.fence.items()
    }

    /// The rally points in force.
    #[must_use]
    pub fn rally(&self) -> &[RallyPoint] {
        self.rally.items()
    }

    /// Item `seq` of the fence or the rally points for a download (the
    /// mission's items are the core's: `None`).
    #[must_use]
    pub fn item(&self, kind: PlanKind, seq: u16) -> Option<MissionItemInt> {
        let i = usize::from(seq);
        match kind {
            PlanKind::Mission => None,
            PlanKind::Fence => Some(convert::fence_to_mav(seq, *self.fence.items().get(i)?)),
            PlanKind::Rally => Some(convert::rally_to_mav(seq, *self.rally.items().get(i)?)),
        }
    }

    /// Takes uploaded item `seq` of plan `kind` into the upload room.
    ///
    /// # Errors
    /// Its `MAV_MISSION_RESULT` when the item is refused.
    pub fn stage(&mut self, kind: PlanKind, seq: u16, m: &MissionItemInt) -> Result<(), u8> {
        let it = match kind {
            PlanKind::Mission => convert::mission_from_mav(m)?,
            PlanKind::Fence => staging::from_fence(convert::fence_from_mav(m)?),
            PlanKind::Rally => staging::from_rally(convert::rally_from_mav(m)?),
        };
        let fits = usize::from(seq) < self.ram_capacity(kind);
        match self.staging.get_mut(usize::from(seq)) {
            Some(s) if fits => {
                *s = it;
                Ok(())
            }
            _ => Err(oxi_mavlink::mission_result::NO_SPACE),
        }
    }

    /// The first `count` items of the mission upload (to hand to the
    /// core).
    #[must_use]
    pub fn staged_mission(&self, count: u16) -> &[MissionItem] {
        self.staging.get(..usize::from(count)).unwrap_or(&[])
    }

    /// Puts the first `count` uploaded items of plan `kind` in force (for
    /// the mission: once the core accepted them, and only its length is
    /// noted here) and saves the plan on the medium, if there is one.
    ///
    /// # Errors
    /// The save failed: the plan is in force but not kept ([`Self::keeping`]
    /// says so until a save succeeds).
    pub fn commit(
        &mut self,
        kind: PlanKind,
        count: u16,
        m: Option<&mut (dyn Medium + 'static)>,
    ) -> Result<(), SaveError> {
        let staged = self.staging.get(..usize::from(count)).unwrap_or(&[]);
        match kind {
            PlanKind::Mission => self.mission_len = staged.len(),
            PlanKind::Fence => {
                let mut n: usize = 0;
                for (d, s) in self.fence.items.iter_mut().zip(staged) {
                    *d = staging::to_fence(*s);
                    n = n.saturating_add(1);
                }
                self.fence.len = n;
                self.fence_version = self.fence_version.wrapping_add(1);
            }
            PlanKind::Rally => {
                let mut n: usize = 0;
                for (d, s) in self.rally.items.iter_mut().zip(staged) {
                    *d = staging::to_rally(*s);
                    n = n.saturating_add(1);
                }
                self.rally.len = n;
            }
        }
        self.save(kind, count, m)
    }

    fn save(
        &mut self,
        kind: PlanKind,
        count: u16,
        m: Option<&mut (dyn Medium + 'static)>,
    ) -> Result<(), SaveError> {
        let (Some(layout), Some(m)) = (self.layout, m) else {
            return Ok(());
        };
        let r = match kind {
            PlanKind::Mission => {
                let staged = self.staging.get(..usize::from(count)).unwrap_or(&[]);
                record::save(m, &layout, &mut self.kept, staged)
            }
            PlanKind::Fence => record::save(m, &layout, &mut self.kept, self.fence.items()),
            PlanKind::Rally => record::save(m, &layout, &mut self.kept, self.rally.items()),
        };
        self.keeping = if r.is_ok() {
            Keeping::Kept
        } else {
            Keeping::Failed
        };
        r
    }
}

#[cfg(test)]
mod tests;
