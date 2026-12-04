// SPDX-License-Identifier: BSD-3-Clause
//! The vehicle's plans on the board (ADR-0057 NP1): the mission, the fence
//! and the rally points over the MAVLink mission protocol, kept on the
//! parameter store's medium.
//!
//! The protocol and the plans as the ground station sees them are
//! `oxi_report::plans` (the SITL runs the same code). This file owns their
//! storage, sized from the MCU table (`[plans]`, `layout::PLAN_*`), lends
//! the core its mission storage at boot, hands a completed mission upload
//! to the control step and brings the core's answer back to the link.
//!
//! **The handover.** A complete mission upload stays in the shelf's upload
//! room, which the link does not touch again until the core has answered
//! (the transfer refuses other uploads meanwhile): the link publishes a
//! pointer to it ([`OFFERED`]), the next step passes it as
//! `Inputs::mission` (so the log has it) and stores the core's answer
//! ([`ANSWER`]) from the step's events, and the link acks with it. The
//! mission loaded at boot is offered the same way, with no one to ack.
//!
//! **The medium.** Where the board's parameter store can be written while
//! the loop runs (the H7's FRAM: `param_flash::plans_*`, the area after
//! the parameter slots), every plan put in force is saved there and
//! loaded at boot; elsewhere (the F405, whose store erase stalls the
//! code) there is none yet and the plans last until the power cycle.

use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicUsize, Ordering};

use core_autopilot::Autopilot;
use core_types::{Event, FenceItem, FenceShape, MissionError, MissionItem, Outputs, RallyPoint};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use oxi_mavlink::{Frame, MAX_FRAME_LEN, Message, encode};
use oxi_report::plans::{Action, Medium, Reply, Room, Shelf, Transfer};
use platform_embassy::param_flash;
use static_cell::ConstStaticCell;

use crate::link::{Transport, VEHICLE, write};

const M: usize = crate::layout::PLAN_MISSION;
const F: usize = crate::layout::PLAN_FENCE;
const R: usize = crate::layout::PLAN_RALLY;

/// All-zero placeholders, so the storage is zero-initialised RAM.
const NO_ITEM: MissionItem = MissionItem::Takeoff { alt_m: 0.0 };
const NO_FENCE: FenceItem = FenceItem {
    shape: FenceShape::PolygonInclusion { vertices: 0 },
    lat_1e7: 0,
    lon_1e7: 0,
};

/// The plans' storage: the core's mission, then each plan as kept and its
/// upload room.
struct Storage {
    core: [MissionItem; M],
    mission: [MissionItem; M],
    mission_in: [MissionItem; M],
    fence: [FenceItem; F],
    fence_in: [FenceItem; F],
    rally: [RallyPoint; R],
    rally_in: [RallyPoint; R],
}

/// Taken once, at boot ([`boot`]).
static STORAGE: ConstStaticCell<Storage> = ConstStaticCell::new(Storage {
    core: [NO_ITEM; M],
    mission: [NO_ITEM; M],
    mission_in: [NO_ITEM; M],
    fence: [NO_FENCE; F],
    fence_in: [NO_FENCE; F],
    rally: [RallyPoint::EMPTY; R],
    rally_in: [RallyPoint::EMPTY; R],
});

/// The shelf and the transfer, used by the links (both on the I/O
/// executor); set at boot.
struct Plans {
    shelf: Shelf<'static>,
    transfer: Transfer,
    /// The transfer in progress came over the radio (its replies go back
    /// there).
    radio: bool,
}

static PLANS: Mutex<CriticalSectionRawMutex, Option<Plans>> = Mutex::new(None);

/// A mission offered to the control step: [`OFFER_PTR`] and
/// [`OFFER_LEN`] are valid while this is set (Release by the link or
/// boot, Acquire by the step, cleared by the step after it).
static OFFERED: AtomicBool = AtomicBool::new(false);
static OFFER_PTR: AtomicPtr<MissionItem> = AtomicPtr::new(core::ptr::null_mut());
static OFFER_LEN: AtomicUsize = AtomicUsize::new(0);

/// The core's answer to the last offer: [`NO_ANSWER`], or 1 + the
/// [`answer_code`].
static ANSWER: AtomicU8 = AtomicU8::new(NO_ANSWER);
const NO_ANSWER: u8 = 0;

/// The parameter store's medium, where it can hold plans.
struct Store;

impl Medium for Store {
    fn len(&self) -> usize {
        param_flash::plans_len()
    }
    fn read(&mut self, at: usize, buf: &mut [u8]) -> bool {
        param_flash::plans_read(at, buf)
    }
    fn write(&mut self, at: usize, data: &[u8]) -> bool {
        param_flash::plans_write(at, data)
    }
}

fn store() -> Option<Store> {
    (!Store.is_empty()).then_some(Store)
}

/// Offers `items` to the next control step.
fn offer(items: &[MissionItem]) {
    OFFER_PTR.store(items.as_ptr().cast_mut(), Ordering::Relaxed);
    OFFER_LEN.store(items.len(), Ordering::Relaxed);
    ANSWER.store(NO_ANSWER, Ordering::Relaxed);
    OFFERED.store(true, Ordering::Release);
}

/// At boot, after the parameter store is attached and the core built:
/// lends the core its mission storage, loads the plans kept on the
/// medium and offers the mission to the first step.
pub fn boot(ap: &mut Autopilot) {
    let s = STORAGE.take();
    ap.lend_mission_storage(&mut s.core);
    let mut shelf = Shelf::new(Room {
        mission: &mut s.mission,
        mission_in: &mut s.mission_in,
        fence: &mut s.fence,
        fence_in: &mut s.fence_in,
        rally: &mut s.rally,
        rally_in: &mut s.rally_in,
    });
    if let Some(mut m) = store() {
        let loaded = shelf.load(&mut m);
        if !loaded.is_empty() {
            offer(loaded);
        }
    }
    if let Ok(mut g) = PLANS.try_lock() {
        *g = Some(Plans {
            shelf,
            transfer: Transfer::new(),
            radio: false,
        });
    }
}

/// The control step: the mission offered, if one is.
#[must_use]
pub fn offered() -> Option<&'static [MissionItem]> {
    if !OFFERED.load(Ordering::Acquire) {
        return None;
    }
    let p = OFFER_PTR.load(Ordering::Relaxed);
    if p.is_null() {
        return None;
    }
    // SAFETY: `offer` stored a pointer and length taken from a slice of
    // `STORAGE` (static, never freed); while OFFERED is set nothing writes
    // those items: the shelf leaves its upload room alone until the
    // answer (the transfer refuses other uploads meanwhile), and the
    // mission as kept, offered at boot, is only replaced after the answer
    // to a later offer. The Release store in `offer` orders the items
    // before the flag this Acquire load read.
    Some(unsafe { core::slice::from_raw_parts(p, OFFER_LEN.load(Ordering::Relaxed)) })
}

fn answer_code(e: MissionError) -> u8 {
    match e {
        MissionError::TooManyItems => 2,
        MissionError::InvalidItem { .. } => 3,
        MissionError::Busy => 4,
    }
}

/// The control step, after the step that took the offer: its answer.
pub fn answered(o: &Outputs) {
    let a = o
        .events
        .iter()
        .find_map(|(_, e)| match e {
            Event::MissionAccepted { .. } => Some(1),
            Event::MissionRejected { reason } => Some(answer_code(reason)),
            _ => None,
        })
        // Not seen (the step's event queue overflowed): refused, as busy.
        .unwrap_or(answer_code(MissionError::Busy));
    ANSWER.store(a, Ordering::Relaxed);
    OFFERED.store(false, Ordering::Release);
}

fn take_answer() -> Option<Result<(), MissionError>> {
    if OFFERED.load(Ordering::Acquire) {
        return None;
    }
    Some(match ANSWER.swap(NO_ANSWER, Ordering::Relaxed) {
        NO_ANSWER => return None,
        1 => Ok(()),
        2 => Err(MissionError::TooManyItems),
        3 => Err(MissionError::InvalidItem { index: 0 }),
        _ => Err(MissionError::Busy),
    })
}

/// Whether `f` is a mission-protocol message.
const fn is_plan_frame(f: &Frame) -> bool {
    matches!(
        f.msgid,
        oxi_mavlink::MissionRequestList::ID
            | oxi_mavlink::MissionCount::ID
            | oxi_mavlink::MissionClearAll::ID
            | oxi_mavlink::MissionAck::ID
            | oxi_mavlink::MissionRequestInt::ID
            | oxi_mavlink::MissionItemInt::ID
    )
}

async fn send(r: Reply, class: &mut Transport, seq: &mut u8) {
    let mut b = [0u8; MAX_FRAME_LEN];
    let n = match r {
        Reply::Request(m) => encode(&m, *seq, VEHICLE, &mut b),
        Reply::Ack(m) => encode(&m, *seq, VEHICLE, &mut b),
        Reply::Count(m) => encode(&m, *seq, VEHICLE, &mut b),
        Reply::Item(m) => encode(&m, *seq, VEHICLE, &mut b),
    };
    *seq = seq.wrapping_add(1);
    let _ = write(class, &b[..n]).await;
}

fn now_ms() -> u64 {
    embassy_time::Instant::now().as_millis()
}

/// A frame from the link: handled here when it is a mission-protocol
/// message (`true`).
pub async fn handle(f: &Frame, radio: bool, class: &mut Transport, seq: &mut u8) -> bool {
    if !is_plan_frame(f) {
        return false;
    }
    let reply = {
        let mut g = PLANS.lock().await;
        let Some(p) = g.as_mut() else {
            return true;
        };
        let mut store = store();
        let medium = store.as_mut().map(|m| m as &mut (dyn Medium + 'static));
        match p.transfer.handle(f, now_ms(), &mut p.shelf, medium) {
            Action::None => None,
            Action::Send(r) => {
                if p.transfer.busy() {
                    p.radio = radio;
                }
                Some(r)
            }
            Action::MissionToCore(n) => {
                p.radio = radio;
                offer(p.shelf.staged_mission(n));
                None
            }
        }
    };
    if let Some(r) = reply {
        send(r, class, seq).await;
    }
    true
}

/// Every pass of a link loop: the ack of a mission the core answered, an
/// item asked for again, an upload given up, on the link the transfer
/// came over.
pub async fn poll(radio: bool, class: &mut Transport, seq: &mut u8) {
    let reply = {
        let mut g = PLANS.lock().await;
        let Some(p) = g.as_mut() else {
            return;
        };
        if p.radio != radio {
            return;
        }
        match take_answer() {
            Some(a) => {
                let mut store = store();
                let medium = store.as_mut().map(|m| m as &mut (dyn Medium + 'static));
                p.transfer.mission_answered(a, &mut p.shelf, medium)
            }
            None => p.transfer.poll(now_ms()),
        }
    };
    if let Some(r) = reply {
        send(r, class, seq).await;
    }
}
