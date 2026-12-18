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
//! **One copy of the mission.** The core's copy is the mission in force;
//! a download reads its items from the control interrupt one at a time
//! ([`ASK`], [`GOT`], [`serve`]), so RAM holds the core's mission, one
//! upload room shared by the three plans, and the fence and rally points.
//!
//! **The fence to the core** (ADR-0057 NP6). The core keeps its own copy
//! of the fence in force, with the items' local positions. Whenever the
//! shelf's fence changes (an upload, a clear, the load at boot) the link
//! sets [`FENCE_NEW`]; the control step then takes the shelf's lock
//! without waiting ([`fence_offered`]) and passes the fence as
//! `Inputs::fence`. The link holds the lock while it changes the fence,
//! and the step, which the link never interrupts, holds it while it
//! reads: a step that finds it taken tries again at the next one.
//!
//! **The medium.** Where the board's parameter store can be written while
//! the loop runs (the H7's FRAM: `param_flash::plans_*`, the area after
//! the parameter slots), every plan put in force is saved there and
//! loaded at boot; elsewhere (the F405, whose store erase stalls the
//! code) there is none yet and the plans last until the power cycle.

use core::cell::Cell;

use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use crate::target::param_flash;
use core_autopilot::{Autopilot, FencePoint};
use core_types::{Event, FenceItem, FenceShape, MissionError, MissionItem, Outputs, RallyPoint};
use embassy_sync::blocking_mutex::Mutex as IsrMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

use embassy_sync::mutex::{Mutex, MutexGuard};
use oxi_mavlink::Endpoint;

use oxi_mavlink::{Frame, MAX_FRAME_LEN, Message, encode};
use oxi_report::plans::transfer::core_item;

use oxi_report::plans::{Action, Medium, Reply, Room, Shelf, Transfer};
use static_cell::ConstStaticCell;

use crate::link::VEHICLE;
use crate::target::transport::{Transport, write};

const M: usize = crate::layout::PLAN_MISSION;
const F: usize = crate::layout::PLAN_FENCE;
const R: usize = crate::layout::PLAN_RALLY;
/// The upload room: the largest plan.
const S: usize = max(M, max(F, R));

const fn max(a: usize, b: usize) -> usize {
    if a > b { a } else { b }
}

/// All-zero placeholders, so the storage is zero-initialised RAM.
const NO_ITEM: MissionItem = MissionItem::Takeoff { alt_m: 0.0 };
const NO_FENCE: FenceItem = FenceItem {
    shape: FenceShape::PolygonInclusion { vertices: 0 },
    lat_1e7: 0,
    lon_1e7: 0,
};

/// The plans' storage: the core's mission (the one copy of the mission in
/// force) and fence plan, the upload room the three plans share, the
/// fence and the rally points in force.
struct Storage {
    core: [MissionItem; M],
    core_fence: [FencePoint; F],
    staging: [MissionItem; S],
    fence: [FenceItem; F],
    rally: [RallyPoint; R],
}

/// Taken once, at boot ([`boot`]). CPU-only on a chip with such a region:
/// the core and the I/O tasks read and write it, and the plan medium is
/// written from encoded copies (`Shelf`), never by a DMA from here; the
/// F405's plan medium is none (its CCM RAM holds it, DL-new; `build.rs`),
/// the H7 has no spare CPU-only region and keeps it in `.data`. Its
/// initial value is not all zero (the enum placeholders), so it is a
/// `.data`-kind section that the start-up copies from flash.
// SAFETY: a `.data`-kind section: its image is copied before any Rust
// code runs (`targets/stm32/handover.rs`) or by cortex-m-rt (`.data`).
#[unsafe(link_section = ".data.oxi_cpu.plans")]
static STORAGE: ConstStaticCell<Storage> = ConstStaticCell::new(Storage {
    core: [NO_ITEM; M],
    core_fence: [FencePoint::EMPTY; F],
    staging: [NO_ITEM; S],
    fence: [NO_FENCE; F],
    rally: [RallyPoint::EMPTY; R],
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

/// The shelf's fence changed since the core was last handed it (set by
/// the link and at boot, Release; cleared by the control step).
static FENCE_NEW: AtomicBool = AtomicBool::new(false);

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

/// A download's request for an item of the core's mission: 0, or 1 + its
/// index (set by the link, Release; cleared by the control interrupt).
static ASK: AtomicU32 = AtomicU32::new(0);
/// The control interrupt's answer to [`ASK`]: the index and the core's
/// item there (`None`: it has none).
static GOT: IsrMutex<CriticalSectionRawMutex, Cell<Option<Got>>> = IsrMutex::new(Cell::new(None));
/// One answer in [`GOT`]: the index asked for and the core's item there.
type Got = (u16, Option<MissionItem>);
/// How long a download waits for the control interrupt, in 250 µs polls.
const ASK_POLLS: u32 = 80;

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
    ap.lend_fence_storage(&mut s.core_fence);
    let mut shelf = Shelf::new(Room {
        mission_capacity: M,
        staging: &mut s.staging,
        fence: &mut s.fence,
        rally: &mut s.rally,
    });
    let mut transfer = Transfer::new();
    if let Some(mut m) = store() {
        let loaded = shelf.load(&mut m);
        if !loaded.is_empty() {
            offer(loaded);
            transfer.loaded(u16::try_from(loaded.len()).unwrap_or(u16::MAX));
        }
        if !shelf.fence().is_empty() {
            FENCE_NEW.store(true, Ordering::Release);
        }
    }
    if let Ok(mut g) = PLANS.try_lock() {
        *g = Some(Plans {
            shelf,
            transfer,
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

/// The shelf, held by the control step while it hands the core the fence.
pub struct FenceOffer(MutexGuard<'static, CriticalSectionRawMutex, Option<Plans>>);

impl FenceOffer {
    /// The fence in force.
    #[must_use]
    pub fn items(&self) -> &[FenceItem] {
        self.0.as_ref().map_or(&[], |p| p.shelf.fence())
    }
}

/// The control step: the shelf, when its fence changed since the core was
/// last handed it and the link does not hold it now (else the next step
/// tries again).
#[must_use]
pub fn fence_offered() -> Option<FenceOffer> {
    if !FENCE_NEW.load(Ordering::Acquire) {
        return None;
    }
    let g = PLANS.try_lock().ok()?;
    FENCE_NEW.store(false, Ordering::Relaxed);
    Some(FenceOffer(g))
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

/// The control interrupt, after the step: answers a download's request
/// for an item of the core's mission.
pub fn serve(ap: &Autopilot) {
    let a = ASK.load(Ordering::Acquire);
    if a == 0 {
        return;
    }
    let seq = u16::try_from(a.wrapping_sub(1)).unwrap_or(u16::MAX);
    let item = ap.mission().get(usize::from(seq));
    GOT.lock(|g| g.set(Some((seq, item))));
    ASK.store(0, Ordering::Release);
}

/// Item `seq` of the core's mission, through the control interrupt; `None`
/// when it did not answer in time (no reply: the peer asks again).
async fn from_core(seq: u16) -> Option<Option<MissionItem>> {
    GOT.lock(|g| g.set(None));
    ASK.store(u32::from(seq).wrapping_add(1), Ordering::Release);
    for _ in 0..ASK_POLLS {
        embassy_time::Timer::after_micros(250).await;
        if let Some((s, item)) = GOT.lock(Cell::take)
            && s == seq
        {
            return Some(item);
        }
    }
    ASK.store(0, Ordering::Relaxed);
    None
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
    let mut ask: Option<(u16, Endpoint)> = None;
    let mut reply = {
        let mut g = PLANS.lock().await;
        let Some(p) = g.as_mut() else {
            return true;
        };
        let mut store = store();
        let medium = store.as_mut().map(|m| m as &mut (dyn Medium + 'static));
        let fence_before = p.shelf.fence_version();
        let action = p.transfer.handle(f, now_ms(), &mut p.shelf, medium);
        if p.shelf.fence_version() != fence_before {
            FENCE_NEW.store(true, Ordering::Release);
        }
        match action {
            Action::None => None,
            Action::ItemFromCore { seq, peer } => {
                ask = Some((seq, peer));
                None
            }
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
    if let Some((s, peer)) = ask
        && let Some(item) = from_core(s).await
    {
        reply = Some(core_item(peer, s, item));
    }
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
