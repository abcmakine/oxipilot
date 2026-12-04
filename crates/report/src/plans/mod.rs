// SPDX-License-Identifier: BSD-3-Clause
//! The vehicle's plans over MAVLink (ADR-0057 NP1): the mission, the fence
//! and the rally points, uploaded and downloaded with the mission protocol
//! (`MAV_MISSION_TYPE` 0, 1, 2) and kept across a reboot on the parameter
//! store's medium. One home for the firmware and the SITL, as the rest of
//! this crate.
//!
//! - [`Shelf`]: the plans as the ground station sees them, in storage its
//!   owner lends (the firmware's statics sized from the MCU table, the
//!   SITL's allocation), and the upload being received, kept apart until
//!   it is complete, so a partial upload leaves the plan in force;
//! - [`transfer`]: the protocol, one transfer at a time;
//! - [`convert`]: an item to and from `MISSION_ITEM_INT`.
//!
//! The core flies the mission from its own copy (`Inputs::mission`, so
//! the log has it); a completed mission upload is handed to it and is in
//! force once it answers `MissionAccepted`. Fence and rally are not used
//! yet (NP5, NP6): they are in force once complete.

pub mod convert;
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

    fn set(&mut self, seq: usize, it: T) -> bool {
        match self.items.get_mut(seq) {
            Some(s) => {
                *s = it;
                true
            }
            None => false,
        }
    }

    fn copy_from(&mut self, from: &[T]) {
        if let Some(d) = self.items.get_mut(..from.len()) {
            d.copy_from_slice(from);
            self.len = from.len();
        }
    }
}

/// The storage a [`Shelf`] borrows: each plan as kept, and each plan's
/// upload room.
pub struct Room<'a> {
    /// The mission as kept (download, saving).
    pub mission: &'a mut [MissionItem],
    /// The mission upload being received.
    pub mission_in: &'a mut [MissionItem],
    /// The fence as kept.
    pub fence: &'a mut [FenceItem],
    /// The fence upload being received.
    pub fence_in: &'a mut [FenceItem],
    /// The rally points as kept.
    pub rally: &'a mut [RallyPoint],
    /// The rally upload being received.
    pub rally_in: &'a mut [RallyPoint],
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

/// The vehicle's three plans and the upload being received.
pub struct Shelf<'a> {
    mission: List<'a, MissionItem>,
    mission_in: List<'a, MissionItem>,
    fence: List<'a, FenceItem>,
    fence_in: List<'a, FenceItem>,
    rally: List<'a, RallyPoint>,
    rally_in: List<'a, RallyPoint>,
    /// The medium's slots; `None` without a medium.
    layout: Option<Layout>,
    kept: Kept,
    keeping: Keeping,
}

impl<'a> Shelf<'a> {
    /// A shelf with nothing in it, kept nowhere.
    #[must_use]
    pub fn new(room: Room<'a>) -> Self {
        Self {
            mission: List::new(room.mission),
            mission_in: List::new(room.mission_in),
            fence: List::new(room.fence),
            fence_in: List::new(room.fence_in),
            rally: List::new(room.rally),
            rally_in: List::new(room.rally_in),
            layout: None,
            kept: Kept::default(),
            keeping: Keeping::NoMedium,
        }
    }

    /// Loads the plans kept on `m` (boot): from now on every plan put in
    /// force is saved there, and a plan's capacity is no more than the
    /// medium holds. Returns the mission loaded, for the core.
    pub fn load(&mut self, m: &mut (dyn Medium + 'static)) -> &[MissionItem] {
        let room = [
            self.mission.capacity().min(self.mission_in.capacity()),
            self.fence.capacity().min(self.fence_in.capacity()),
            self.rally.capacity().min(self.rally_in.capacity()),
        ];
        let layout = Layout::new(m.len(), room);
        self.layout = Some(layout);
        self.keeping = Keeping::Kept;
        self.mission.len = record::load(m, &layout, &mut self.kept, self.mission.items);
        self.fence.len = record::load(m, &layout, &mut self.kept, self.fence.items);
        self.rally.len = record::load(m, &layout, &mut self.kept, self.rally.items);
        self.mission.items()
    }

    /// How the plans are kept.
    #[must_use]
    pub const fn keeping(&self) -> Keeping {
        self.keeping
    }

    /// Items plan `kind` takes at most: the smaller of its storage and,
    /// with a medium, what the medium keeps.
    #[must_use]
    pub fn capacity(&self, kind: PlanKind) -> usize {
        let ram = match kind {
            PlanKind::Mission => self.mission.capacity().min(self.mission_in.capacity()),
            PlanKind::Fence => self.fence.capacity().min(self.fence_in.capacity()),
            PlanKind::Rally => self.rally.capacity().min(self.rally_in.capacity()),
        };
        self.layout.map_or(ram, |l| ram.min(l.room(kind)))
    }

    /// Items plan `kind` has in force.
    #[must_use]
    pub fn len(&self, kind: PlanKind) -> usize {
        match kind {
            PlanKind::Mission => self.mission.len,
            PlanKind::Fence => self.fence.len,
            PlanKind::Rally => self.rally.len,
        }
    }

    /// Whether no plan has an item.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        PlanKind::ALL.iter().all(|&k| self.len(k) == 0)
    }

    /// The mission in force.
    #[must_use]
    pub fn mission(&self) -> &[MissionItem] {
        self.mission.items()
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

    /// Item `seq` of plan `kind` for a download.
    #[must_use]
    pub fn item(&self, kind: PlanKind, seq: u16) -> Option<MissionItemInt> {
        let i = usize::from(seq);
        match kind {
            PlanKind::Mission => Some(convert::mission_to_mav(seq, *self.mission.items().get(i)?)),
            PlanKind::Fence => Some(convert::fence_to_mav(seq, *self.fence.items().get(i)?)),
            PlanKind::Rally => Some(convert::rally_to_mav(seq, *self.rally.items().get(i)?)),
        }
    }

    /// Takes uploaded item `seq` of plan `kind` into the upload room.
    ///
    /// # Errors
    /// Its `MAV_MISSION_RESULT` when the item is refused.
    pub fn stage(&mut self, kind: PlanKind, seq: u16, m: &MissionItemInt) -> Result<(), u8> {
        let i = usize::from(seq);
        let ok = match kind {
            PlanKind::Mission => self.mission_in.set(i, convert::mission_from_mav(m)?),
            PlanKind::Fence => self.fence_in.set(i, convert::fence_from_mav(m)?),
            PlanKind::Rally => self.rally_in.set(i, convert::rally_from_mav(m)?),
        };
        if ok {
            Ok(())
        } else {
            Err(oxi_mavlink::mission_result::NO_SPACE)
        }
    }

    /// The first `count` items of the mission upload (to hand to the
    /// core).
    #[must_use]
    pub fn staged_mission(&self, count: u16) -> &[MissionItem] {
        self.mission_in
            .items
            .get(..usize::from(count))
            .unwrap_or(&[])
    }

    /// Puts the first `count` uploaded items of plan `kind` in force (for
    /// the mission: once the core accepted them) and saves the plan on the
    /// medium, if there is one.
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
        let n = usize::from(count);
        match kind {
            PlanKind::Mission => self
                .mission
                .copy_from(self.mission_in.items.get(..n).unwrap_or(&[])),
            PlanKind::Fence => self
                .fence
                .copy_from(self.fence_in.items.get(..n).unwrap_or(&[])),
            PlanKind::Rally => self
                .rally
                .copy_from(self.rally_in.items.get(..n).unwrap_or(&[])),
        }
        self.save(kind, m)
    }

    fn save(
        &mut self,
        kind: PlanKind,
        m: Option<&mut (dyn Medium + 'static)>,
    ) -> Result<(), SaveError> {
        let (Some(layout), Some(m)) = (self.layout, m) else {
            return Ok(());
        };

        let r = match kind {
            PlanKind::Mission => record::save(m, &layout, &mut self.kept, self.mission.items()),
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
