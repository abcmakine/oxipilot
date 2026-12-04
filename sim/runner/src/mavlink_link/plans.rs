// SPDX-License-Identifier: BSD-3-Clause
//! The SITL's plans (ADR-0057 NP1): the board's protocol and shelf
//! (`oxi_report::plans`) over storage allocated once, kept in a file when
//! `--plans FILE` is given, so they survive a restart of the SITL as the
//! board's survive a reboot on its parameter store's medium.

use std::path::PathBuf;

use core_types::{FenceItem, MissionError, MissionItem, RallyPoint};
use oxi_mavlink::Frame;
use oxi_report::plans::Medium;
use oxi_report::plans::transfer::core_item;
use oxi_report::plans::{Action, Reply, Room, Shelf, Transfer};

use crate::{SITL_FENCE_ITEMS, SITL_MISSION_ITEMS, SITL_RALLY_POINTS, Sim};

/// Bytes of the plans file: room for every plan at the SITL's capacity
/// in two slots each.
pub const FILE_LEN: usize = 48 * 1024;

/// A file of [`FILE_LEN`] bytes as the plans' medium: read whole at open,
/// written through on every change.
pub struct FileMedium {
    path: PathBuf,
    bytes: Vec<u8>,
}

impl FileMedium {
    /// Opens `path`; a missing or short file reads as nothing stored.
    #[must_use]
    pub fn open(path: PathBuf) -> Self {
        let mut bytes = std::fs::read(&path).unwrap_or_default();
        bytes.resize(FILE_LEN, 0xFF);
        Self { path, bytes }
    }
}

impl Medium for FileMedium {
    fn len(&self) -> usize {
        self.bytes.len()
    }
    fn read(&mut self, at: usize, buf: &mut [u8]) -> bool {
        self.bytes.get(at..at + buf.len()).is_some_and(|s| {
            buf.copy_from_slice(s);
            true
        })
    }
    fn write(&mut self, at: usize, data: &[u8]) -> bool {
        let Some(s) = self.bytes.get_mut(at..at + data.len()) else {
            return false;
        };
        s.copy_from_slice(data);
        std::fs::write(&self.path, &self.bytes).is_ok()
    }
}

fn leak<T: Copy>(v: T, n: usize) -> &'static mut [T] {
    Box::leak(vec![v; n].into_boxed_slice())
}

/// The SITL's plans and its side of the mission protocol.
pub struct SimPlans {
    shelf: Shelf<'static>,
    transfer: Transfer,
    file: Option<FileMedium>,
    /// The fence version the core was last handed (ADR-0057 NP6).
    fence_seen: u32,
}

impl Default for SimPlans {
    fn default() -> Self {
        Self::new()
    }
}

impl SimPlans {
    /// Empty plans, kept nowhere.
    #[must_use]
    pub fn new() -> Self {
        Self {
            shelf: Shelf::new(Room {
                mission_capacity: SITL_MISSION_ITEMS,
                staging: leak(
                    MissionItem::Land,
                    SITL_MISSION_ITEMS
                        .max(SITL_FENCE_ITEMS)
                        .max(SITL_RALLY_POINTS),
                ),
                fence: leak(FenceItem::EMPTY, SITL_FENCE_ITEMS),
                rally: leak(RallyPoint::EMPTY, SITL_RALLY_POINTS),
            }),
            transfer: Transfer::new(),
            file: None,
            fence_seen: 0,
        }
    }

    /// Keeps the plans in `file` from now on, and loads what it holds:
    /// the mission goes to the core at the next step, as the board hands
    /// its loaded mission over at boot.
    pub fn keep_in(&mut self, file: FileMedium, sim: &mut Sim) {
        let mut file = file;
        let mission = self.shelf.load(&mut file).to_vec();
        if !mission.is_empty() {
            self.transfer
                .loaded(u16::try_from(mission.len()).unwrap_or(u16::MAX));
            sim.upload_mission(mission);
        }
        self.file = Some(file);
        self.hand_fence(sim);
    }

    /// Hands the core the fence in force when it changed since the last
    /// time, as the board does (ADR-0057 NP6).
    fn hand_fence(&mut self, sim: &mut Sim) {
        let v = self.shelf.fence_version();
        if v != self.fence_seen {
            self.fence_seen = v;
            sim.upload_fence(self.shelf.fence().to_vec());
        }
    }

    /// The plans as a ground station sees them.
    #[must_use]
    pub const fn shelf(&self) -> &Shelf<'static> {
        &self.shelf
    }

    /// A frame from the ground station; the reply, if one goes back now.
    pub fn handle(&mut self, f: &Frame, now_ms: u64, sim: &mut Sim) -> Option<Reply> {
        let medium = self.file.as_mut().map(|f| f as &mut (dyn Medium + 'static));
        let action = self.transfer.handle(f, now_ms, &mut self.shelf, medium);
        self.hand_fence(sim);
        match action {
            Action::None => None,
            Action::Send(r) => Some(r),
            Action::MissionToCore(n) => {
                sim.upload_mission(self.shelf.staged_mission(n).to_vec());
                None
            }
            Action::ItemFromCore { seq, peer } => Some(core_item(
                peer,
                seq,
                sim.autopilot().mission().get(usize::from(seq)),
            )),
        }
    }

    /// The core's answer to a mission (its `MissionAccepted` or
    /// `MissionRejected` event); the ack, if an upload waited for it.
    pub fn answered(&mut self, answer: Result<(), MissionError>) -> Option<Reply> {
        let medium = self.file.as_mut().map(|f| f as &mut (dyn Medium + 'static));
        self.transfer
            .mission_answered(answer, &mut self.shelf, medium)
    }

    /// An item asked for again, or an upload given up.
    pub fn poll(&mut self, now_ms: u64) -> Option<Reply> {
        self.transfer.poll(now_ms)
    }
}
