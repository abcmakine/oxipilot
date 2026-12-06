// SPDX-License-Identifier: BSD-3-Clause
//! The MAVLink mission protocol for the three plans (ADR-0057 NP1), on the
//! vehicle's side, one transfer at a time.
//!
//! Upload: `MISSION_COUNT` (more than the plan's capacity: `NO_SPACE`;
//! 0: a clear), then `MISSION_REQUEST_INT` for each item in order, each
//! `MISSION_ITEM_INT` checked as it arrives (a refused one ends the upload
//! with its result), then `MISSION_ACK`. An item that is not the one asked
//! for is asked for again; a peer that stops answering is asked again
//! every [`RETRY_MS`] and given up after [`RETRIES`] (`OPERATION_CANCELLED`).
//! The items go into the upload room ([`super::Shelf::stage`]), never into
//! the plan in force, so a partial upload leaves the plan as it was. A
//! complete fence or rally upload is put in force at once; a complete
//! mission goes to the core first ([`Action::MissionToCore`]) and is acked
//! with the core's answer ([`Transfer::mission_answered`]), so a mission
//! being flown is refused (`DENIED`) as before.
//!
//! Download: `MISSION_REQUEST_LIST` gets `MISSION_COUNT`, each
//! `MISSION_REQUEST_INT` its item (one past the end: `INVALID_SEQUENCE`);
//! a mission item is read from the core ([`Action::ItemFromCore`]), which
//! holds the only copy of the mission in force.
//! `MISSION_CLEAR_ALL` clears one plan, or all three with type 255.

use core_types::{MissionError, MissionItem, PlanKind};
use oxi_mavlink::{
    Endpoint, Frame, MissionAck, MissionClearAll, MissionCount, MissionItemInt, MissionRequestInt,
    MissionRequestList, mission_result, mission_type,
};

use super::{Shelf, convert};
use core_mission::record::Medium;

/// An item not received this long after it was asked for is asked again,
/// ms.
pub const RETRY_MS: u64 = 1000;
/// Times an item is asked again before the upload is given up.
pub const RETRIES: u8 = 5;

/// A message to send back to the peer.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Reply {
    /// Ask for an item of an upload.
    Request(MissionRequestInt),
    /// End of a transfer.
    Ack(MissionAck),
    /// A plan's item count (download).
    Count(MissionCount),
    /// A plan's item (download).
    Item(MissionItemInt),
}

/// What the caller does after a frame.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Action {
    /// Nothing (not a mission-protocol frame, or nothing to answer).
    None,
    /// Send this.
    Send(Reply),
    /// A mission upload (or clear) of this many items is complete: hand
    /// [`Shelf::staged_mission`] to the core as `Inputs::mission`, then
    /// call [`Transfer::mission_answered`] with its answer.
    MissionToCore(u16),
    /// A download asks for item `seq` of the mission: read it from the
    /// core and send [`core_item`]`(peer, seq, item)`.
    ItemFromCore {
        /// The item asked for.
        seq: u16,
        /// Who asked.
        peer: Endpoint,
    },
}

#[derive(Clone, Copy, Debug)]
struct Upload {
    kind: PlanKind,
    count: u16,
    next: u16,
    peer: Endpoint,
    asked_ms: u64,
    retries: u8,
}

#[derive(Clone, Copy, Debug)]
struct Pending {
    count: u16,
    /// Who to ack; `None` for the mission loaded at boot.
    peer: Option<Endpoint>,
    /// The type the ack carries: the mission's, or 255 for a clear of all.
    ack_type: u8,
}

/// The vehicle's side of the mission protocol.
#[derive(Clone, Copy, Debug, Default)]
pub struct Transfer {
    upload: Option<Upload>,
    pending: Option<Pending>,
}

fn ack(peer: Endpoint, result: u8, ty: u8) -> Reply {
    Reply::Ack(MissionAck {
        target_system: peer.sysid,
        target_component: peer.compid,
        result,
        mission_type: ty,
    })
}

/// The reply to a download's request for mission item `seq`, `item` as
/// the core holds it (`None`: it has no such item).
#[must_use]
pub fn core_item(peer: Endpoint, seq: u16, item: Option<MissionItem>) -> Reply {
    match item {
        Some(it) => {
            let mut m = convert::mission_to_mav(seq, it);
            m.target_system = peer.sysid;
            m.target_component = peer.compid;
            Reply::Item(m)
        }
        None => ack(
            peer,
            mission_result::INVALID_SEQUENCE,
            mission_type::MISSION,
        ),
    }
}

fn request(peer: Endpoint, kind: PlanKind, seq: u16) -> Reply {
    Reply::Request(MissionRequestInt {
        seq,
        target_system: peer.sysid,
        target_component: peer.compid,
        mission_type: kind.to_mav(),
    })
}

impl Transfer {
    /// No transfer in progress.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            upload: None,
            pending: None,
        }
    }

    /// The mission loaded at boot was handed to the core
    /// ([`Shelf::load`]): it stays in the upload room, and no upload
    /// starts, until the core answers ([`Self::mission_answered`], which
    /// then sends nothing).
    pub fn loaded(&mut self, count: u16) {
        self.upload = None;
        self.pending = Some(Pending {
            count,
            peer: None,
            ack_type: mission_type::MISSION,
        });
    }

    /// Whether an upload is being received or a mission awaits the core.
    #[must_use]
    pub const fn busy(&self) -> bool {
        self.upload.is_some() || self.pending.is_some()
    }

    /// Handles frame `f` received at `now_ms`. `medium` keeps a fence or
    /// rally put in force (none: not kept).
    pub fn handle(
        &mut self,
        f: &Frame,
        now_ms: u64,
        shelf: &mut Shelf<'_>,
        medium: Option<&mut (dyn Medium + 'static)>,
    ) -> Action {
        let peer = f.from;
        if let Some(c) = f.parse::<MissionCount>() {
            self.on_count(peer, c.mission_type, c.count, now_ms, shelf, medium)
        } else if let Some(m) = f.parse::<MissionItemInt>() {
            self.on_item(peer, &m, now_ms, shelf, medium)
        } else if let Some(c) = f.parse::<MissionClearAll>() {
            self.on_clear(peer, c.mission_type, shelf, medium)
        } else if let Some(r) = f.parse::<MissionRequestList>() {
            match PlanKind::from_mav(r.mission_type) {
                Some(kind) => Action::Send(Reply::Count(MissionCount {
                    count: u16::try_from(shelf.len(kind)).unwrap_or(u16::MAX),
                    target_system: peer.sysid,
                    target_component: peer.compid,
                    mission_type: kind.to_mav(),
                })),
                None => Action::Send(ack(peer, mission_result::UNSUPPORTED, r.mission_type)),
            }
        } else if let Some(r) = f.parse::<MissionRequestInt>() {
            match PlanKind::from_mav(r.mission_type) {
                Some(PlanKind::Mission) => Action::ItemFromCore { seq: r.seq, peer },
                Some(kind) => match shelf.item(kind, r.seq) {
                    Some(mut it) => {
                        it.target_system = peer.sysid;
                        it.target_component = peer.compid;
                        Action::Send(Reply::Item(it))
                    }
                    None => {
                        Action::Send(ack(peer, mission_result::INVALID_SEQUENCE, r.mission_type))
                    }
                },
                None => Action::Send(ack(peer, mission_result::UNSUPPORTED, r.mission_type)),
            }
        } else {
            Action::None
        }
    }

    fn on_count(
        &mut self,
        peer: Endpoint,
        ty: u8,
        count: u16,
        now_ms: u64,
        shelf: &mut Shelf<'_>,
        medium: Option<&mut (dyn Medium + 'static)>,
    ) -> Action {
        let Some(kind) = PlanKind::from_mav(ty) else {
            return Action::Send(ack(peer, mission_result::UNSUPPORTED, ty));
        };
        if self.pending.is_some() {
            return Action::Send(ack(peer, mission_result::DENIED, ty));
        }
        // A new count replaces an upload in progress (a peer that started
        // over).
        self.upload = None;
        if usize::from(count) > shelf.capacity(kind) {
            return Action::Send(ack(peer, mission_result::NO_SPACE, ty));
        }
        if count == 0 {
            return self.complete(peer, kind, 0, ty, shelf, medium);
        }
        self.upload = Some(Upload {
            kind,
            count,
            next: 0,
            peer,
            asked_ms: now_ms,
            retries: 0,
        });
        Action::Send(request(peer, kind, 0))
    }

    fn on_item(
        &mut self,
        peer: Endpoint,
        m: &MissionItemInt,
        now_ms: u64,
        shelf: &mut Shelf<'_>,
        medium: Option<&mut (dyn Medium + 'static)>,
    ) -> Action {
        let Some(mut up) = self.upload else {
            return Action::None;
        };
        if m.mission_type != up.kind.to_mav() || peer != up.peer {
            return Action::None;
        }
        if m.seq != up.next {
            // Not the one asked for: ask for it again.
            return Action::Send(request(up.peer, up.kind, up.next));
        }
        if let Err(code) = shelf.stage(up.kind, m.seq, m) {
            self.upload = None;
            return Action::Send(ack(up.peer, code, up.kind.to_mav()));
        }
        up.next = up.next.saturating_add(1);
        if up.next >= up.count {
            self.upload = None;
            return self.complete(up.peer, up.kind, up.count, up.kind.to_mav(), shelf, medium);
        }
        up.asked_ms = now_ms;
        up.retries = 0;
        self.upload = Some(up);
        Action::Send(request(up.peer, up.kind, up.next))
    }

    fn on_clear(
        &mut self,
        peer: Endpoint,
        ty: u8,
        shelf: &mut Shelf<'_>,
        mut medium: Option<&mut (dyn Medium + 'static)>,
    ) -> Action {
        if self.pending.is_some() {
            return Action::Send(ack(peer, mission_result::DENIED, ty));
        }
        self.upload = None;
        if ty == mission_type::ALL {
            for kind in [PlanKind::Fence, PlanKind::Rally] {
                let _ = shelf.commit(kind, 0, medium.as_deref_mut());
            }
            return self.complete(peer, PlanKind::Mission, 0, ty, shelf, medium);
        }
        match PlanKind::from_mav(ty) {
            Some(kind) => self.complete(peer, kind, 0, ty, shelf, medium),
            None => Action::Send(ack(peer, mission_result::UNSUPPORTED, ty)),
        }
    }

    /// The first `count` staged items of `kind` are complete.
    fn complete(
        &mut self,
        peer: Endpoint,
        kind: PlanKind,
        count: u16,
        ack_type: u8,
        shelf: &mut Shelf<'_>,
        medium: Option<&mut (dyn Medium + 'static)>,
    ) -> Action {
        if kind == PlanKind::Mission {
            self.pending = Some(Pending {
                count,
                peer: Some(peer),
                ack_type,
            });
            return Action::MissionToCore(count);
        }
        // A fence whose polygons are not whole is refused (ADR-0057 NP6):
        // the fence in force stays.
        if kind == PlanKind::Fence && shelf.staged_fence_break(count).is_some() {
            return Action::Send(ack(peer, mission_result::INVALID, ack_type));
        }
        // In force whether or not the medium kept it (`Shelf::keeping`).
        let _ = shelf.commit(kind, count, medium);
        Action::Send(ack(peer, mission_result::ACCEPTED, ack_type))
    }

    /// The core's answer to the mission handed to it: `Ok` for
    /// `MissionAccepted`, the reason of `MissionRejected`. Puts it in force
    /// on the shelf and keeps it; the ack to send, `None` if no mission
    /// was waiting.
    pub fn mission_answered(
        &mut self,
        answer: Result<(), MissionError>,
        shelf: &mut Shelf<'_>,
        medium: Option<&mut (dyn Medium + 'static)>,
    ) -> Option<Reply> {
        let p = self.pending.take()?;
        let result = match answer {
            Ok(()) => {
                // The mission loaded at boot is kept already.
                let medium = if p.peer.is_some() { medium } else { None };
                let _ = shelf.commit(PlanKind::Mission, p.count, medium);
                mission_result::ACCEPTED
            }
            Err(MissionError::TooManyItems) => mission_result::NO_SPACE,
            Err(MissionError::InvalidItem { .. }) => mission_result::INVALID,
            Err(MissionError::Busy) => mission_result::DENIED,
        };
        Some(ack(p.peer?, result, p.ack_type))
    }

    /// Asks again for an item not received in time, or gives the upload
    /// up; call now and then (every link loop pass).
    pub fn poll(&mut self, now_ms: u64) -> Option<Reply> {
        let mut up = self.upload?;
        if now_ms.saturating_sub(up.asked_ms) < RETRY_MS {
            return None;
        }
        if up.retries >= RETRIES {
            self.upload = None;
            return Some(ack(
                up.peer,
                mission_result::OPERATION_CANCELLED,
                up.kind.to_mav(),
            ));
        }
        up.retries = up.retries.saturating_add(1);
        up.asked_ms = now_ms;
        self.upload = Some(up);
        Some(request(up.peer, up.kind, up.next))
    }
}
