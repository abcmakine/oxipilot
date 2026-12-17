// SPDX-License-Identifier: BSD-3-Clause
//! Parameter store on the H7: the board's SPI FRAM (ADR-0034, DL306).
//!
//! It lives in the firmware, not in the platform layer: it composes the
//! FRAM device driver (`oxi_drivers::fram`) on the platform layer's SPI
//! bus, and the platform layer never depends on the drivers (DL477).
//! The firmware's `param_flash` is this module on the H7 and
//! `platform_embassy::param_flash` (the MCU's own flash) elsewhere.
//!
//! The same surface and the same store as the F4 module
//! (`oxi_params::store`: two slots, trailer last, the same record
//! layout), so a slot written here reads as one written there. The MCU
//! tables of this family have no `[param_store]`; the slots are in the
//! FRAM the board image names (`[storage.params] kind = "fram"`), found by
//! [`attach`]: slot 0 at the chip's first byte, slot 1 right after it,
//! as PX4 uses the whole FRAM of a Cube for its parameters. The `slots`
//! arguments (the MCU table's sectors, empty here) are not used.
//!
//! An FRAM needs no erase and stalls nothing, so [`request_save`] writes
//! the slot at once, on the I/O executor that asked, and then resets as
//! the F4 does (a table taken at boot, `BRD_*` of ADR-0045, applies after
//! the Save's restart). Nothing is carried across the reset: on the Cube
//! the board's own bootloader runs first after every reset and RAM is not
//! guaranteed to survive it (DL309; the carried request of DL307 was lost
//! that way on the bench), so [`commit_pending`] has nothing to do. The
//! control step is not touched: it runs in its timer interrupt above the
//! I/O executor and feeds the watchdog; SPI2 carries only the FRAM.
//! A save that fails returns its error and the board does not reset.
//!
//! [`attach`] reads both slots into a RAM copy ([`oxi_drivers::fram::
//! SlotStore`]); [`stored`] and [`stored_osd`] are slices of that copy,
//! read only at boot; a save rewrites it and resets.

use core::ptr::addr_of_mut;

use oxi_board::image::Bus;
pub use oxi_drivers::fram::SlotState;
use oxi_drivers::fram::{Chip, Fram, SlotStore, slot_state};
use oxi_params::store::{self, Carry, F15G_LAYOUT, Flash, Layout, Region};
pub use oxi_params::store::{Format, SaveError, Selection};

use platform_embassy::gpio::Pin;
use platform_embassy::spi::{SpiBus, SpiDev};

/// One flash sector of the store (the F4 module's type; on the H7 the
/// MCU table lists none and the store is the FRAM).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sector {
    /// Sector number for the erase command.
    pub number: u8,
    /// First byte's address.
    pub origin: usize,
    /// Bytes.
    pub length: usize,
}

/// Bytes kept for the core's table: 4096, not the F4 module's 5120 (DL-new):
/// the slots below sit at offsets of `SLOT_LEN`, so a change moves them.
pub const MAX_LEN: usize = 4096;
/// Bytes kept for the OSD settings record, right after the core's.
pub const OSD_MAX_LEN: usize = 512;
/// A slot's payload: both records.
pub const CAPACITY: usize = MAX_LEN + OSD_MAX_LEN;
/// Bytes of a slot (payload and trailer): 4656, two in a 32 KB FRAM.
pub const SLOT_LEN: usize = CAPACITY + store::TRAILER_LEN;
/// Where this firmware writes its records (as the F4 module).
#[allow(clippy::cast_possible_truncation, reason = "a few KB")]
pub const LAYOUT: Layout = [
    Region::new(0, MAX_LEN as u32),
    Region::new(MAX_LEN as u32, OSD_MAX_LEN as u32),
];

/// The fastest FRAM clock tried first (PX4 starts its FRAM at 30 MHz);
/// each failed identification halves it, down to [`SLOWEST_HZ`].
const FIRST_HZ: u32 = 30_000_000;
const SLOWEST_HZ: u32 = 3_000_000;

/// Why a save could not be requested.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// A record longer than its room ([`MAX_LEN`], [`OSD_MAX_LEN`]).
    TooLong,
    /// No FRAM was found at boot ([`attach`]).
    NoStore,
    /// An automatic save (not the operator's) would overwrite a slot that
    /// holds another program's data: only a deliberate Save does that.
    ForeignData,
    /// The write into the FRAM failed; the slot saved before is kept.
    SaveFailed(SaveError),
}

/// What [`attach`] found.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Attach {
    /// Not called (no `[storage]` in the board image).
    NotTried,
    /// The bus could not be set up (bad instance or pin in the image).
    BadBus,
    /// Nothing answered the id read as an FRAM: the first byte read that
    /// is not a continuation code.
    NoChip(u8),
    /// An FRAM too small for two slots (bytes, the smaller of the chip's
    /// and the board's size).
    TooSmall(u32),
    /// The id read worked but reading the slots did not.
    ReadFailed,
    /// In use: the chip and the clock it answered at.
    Ready(Chip, u32),
}

/// The FRAM and the RAM copy of its slots, set up once by [`attach`].
struct Store {
    copy: [[u8; SLOT_LEN]; 2],
    fram: Option<Fram<SpiDev>>,
    size: u32,
    state: Attach,
    /// What [`open`] chose: the slot, then offset and room of the core
    /// record and of the OSD record.
    current: [usize; 5],
    /// What each slot held at boot.
    slots: [SlotState; 2],
}

/// Written at boot ([`attach`], [`open`]), on the one thread there is
/// then, and by a save ([`request_save`], on the I/O executor, which
/// resets the board after it); read otherwise ([`stored`] and
/// [`stored_osd`] at boot, [`available`], [`describe`]).
static mut STORE: Store = Store {
    copy: [[0; SLOT_LEN]; 2],
    fram: None,
    size: 0,
    state: Attach::NotTried,
    current: [0; 5],
    slots: [SlotState::Empty; 2],
};

/// The save being written: the encoded records and their CRC (the F4
/// module's carry-over type, here only a buffer: nothing crosses the
/// reset, see the module text).
static mut PENDING: Carry<CAPACITY> = Carry::new();

/// The store, mutable.
///
/// # Safety
/// Only at boot, before any task or interrupt that reads the store
/// exists, or from a save on the I/O executor (see `STORE`); no other
/// reference to `STORE` may live meanwhile.
unsafe fn store_mut() -> &'static mut Store {
    // SAFETY: see the function's contract.
    unsafe { &mut *addr_of_mut!(STORE) }
}

/// The store, read-only (after the boot).
fn store_ref() -> &'static Store {
    // SAFETY: after the boot only a save writes STORE, on the I/O
    // executor, which is where its readers run too (see its note); a
    // reference from here does not live across a save.
    unsafe { &*addr_of_mut!(STORE) }
}

/// Finds the FRAM on `bus` with chip select `cs`, learns its size from
/// its id (`size` from the board image limits it when not 0) and reads
/// both slots. Call once at boot, after the clocks and the board's rails
/// are up and before [`commit_pending`]; without it the board has no
/// store and a Save is refused.
pub fn attach(bus: &Bus, cs: Pin, size: u32) -> Attach {
    // SAFETY: boot, before any reader of the store exists; the only
    // reference to STORE while it lives.
    let s = unsafe { store_mut() };
    s.state = attach_into(s, bus, cs, size);
    s.state
}

/// The board image names a store whose bus or chip select it does not
/// have: no store, said as [`Attach::BadBus`].
pub fn attach_failed() -> Attach {
    // SAFETY: as in `attach`.
    let s = unsafe { store_mut() };
    s.state = Attach::BadBus;
    s.state
}

fn attach_into(s: &mut Store, bus: &Bus, cs: Pin, size: u32) -> Attach {
    let mut hz = FIRST_HZ;
    let mut last = 0xFF;
    while hz >= SLOWEST_HZ {
        let Ok((spi, at)) = SpiBus::init_max_hz(bus, hz) else {
            return Attach::BadBus;
        };
        let mut fram = Fram::new(spi.device(cs));
        match fram.init() {
            Ok(chip) => {
                let room = if size == 0 {
                    chip.size
                } else {
                    size.min(chip.size)
                };
                let [c0, c1] = &mut s.copy;
                return match SlotStore::open(fram, room, [c0, c1]) {
                    Ok(st) => {
                        s.fram = Some(st.release());
                        s.size = room;
                        Attach::Ready(chip, at)
                    }
                    Err(oxi_drivers::DriverError::OutOfRange) => Attach::TooSmall(room),
                    Err(_) => Attach::ReadFailed,
                };
            }
            Err(oxi_drivers::DriverError::WhoAmI { got, .. }) => last = got,
            Err(_) => {}
        }
        hz /= 2;
    }
    Attach::NoChip(last)
}

/// Whether this board has a store a Save can write (an FRAM was found).
#[must_use]
pub fn available(_slots: &[Sector; 2]) -> bool {
    matches!(store_ref().state, Attach::Ready(..))
}

/// A line on the store for the status text (at most 50 bytes); `false`
/// when there is nothing to say.
pub fn describe(out: &mut impl core::fmt::Write) -> bool {
    let _ = match store_ref().state {
        Attach::NotTried => out.write_str("params: no store in the board image"),
        Attach::BadBus => out.write_str("params: FRAM bus not set up"),
        Attach::NoChip(b) => write!(out, "params: no FRAM found (id byte 0x{b:02X})"),
        Attach::TooSmall(n) => write!(out, "params: FRAM of {n} B too small"),
        Attach::ReadFailed => out.write_str("params: FRAM read failed"),
        Attach::Ready(c, hz) => {
            let s = store_ref().slots;
            write!(
                out,
                "params: FRAM {}KB {}MHz A:{} B:{}",
                c.size / 1024,
                hz / 1_000_000,
                Slot(s[0]),
                Slot(s[1])
            )
        }
    };
    true
}

/// A slot's state, short (`ok#3`, `old#2`, `empty`, `cut`, `other`).
struct Slot(SlotState);

impl core::fmt::Display for Slot {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self.0 {
            SlotState::Empty => f.write_str("empty"),
            SlotState::Loaded(n) => write!(f, "ok#{n}"),
            SlotState::NotLoaded(n) => write!(f, "old#{n}"),
            SlotState::Cut => f.write_str("cut"),
            SlotState::Other => f.write_str("other"),
        }
    }
}

/// A store with no slots (no FRAM): every slot reads empty, nothing is
/// written.
struct NoStore;

impl Flash for NoStore {
    fn unit(&self) -> usize {
        4
    }

    fn slot_len(&self, _slot: usize) -> usize {
        0
    }

    fn read(&self, _slot: usize) -> Option<&[u8]> {
        Some(&[])
    }

    fn erase(&mut self, _slot: usize) -> Result<(), store::FlashError> {
        Err(store::FlashError::Erase)
    }

    fn program(
        &mut self,
        _slot: usize,
        _offset: usize,
        _data: &[u8],
    ) -> Result<(), store::FlashError> {
        Err(store::FlashError::Program)
    }
}

/// Runs `f` on the FRAM's slots, or on [`NoStore`] when none was found.
///
/// # Safety
/// As [`store_mut`].
unsafe fn with_flash<R>(f: impl FnOnce(&mut dyn Flash) -> R) -> R {
    // SAFETY: see the function's contract.
    let s = unsafe { store_mut() };
    let size = s.size;
    let [c0, c1] = &mut s.copy;
    match s.fram.take() {
        Some(fram) => {
            // The copy already holds both slots: `open` reads them again
            // (cheap at boot, and the copy is then the chip's for sure).
            match SlotStore::open(fram, size, [c0, c1]) {
                Ok(mut st) => {
                    let r = f(&mut st);
                    s.fram = Some(st.release());
                    r
                }
                Err(_) => {
                    // The FRAM stopped answering: no store from here on.
                    c0.fill(0);
                    c1.fill(0);
                    s.state = Attach::ReadFailed;
                    f(&mut NoStore)
                }
            }
        }
        None => f(&mut NoStore),
    }
}

/// Has `encode` write the core's table into the save buffer, adds
/// `osd` and a CRC, writes both into the slot of the FRAM that is not
/// current (trailer last, every byte read back) and resets; the next
/// boot loads it. Runs on the I/O executor; the control step keeps
/// running above it (see the module text).
///
/// # Errors
/// [`FlashError::NoStore`] without an FRAM, [`FlashError::TooLong`],
/// [`FlashError::SaveFailed`] when the write failed (the slot saved
/// before is still current; no reset). On success it does not return.
pub fn request_save(
    encode: impl FnOnce(&mut [u8]) -> Option<usize>,
    osd: &[u8],
    deliberate: bool,
) -> Result<core::convert::Infallible, FlashError> {
    if !matches!(store_ref().state, Attach::Ready(..)) {
        return Err(FlashError::NoStore);
    }
    // The slot the store writes: the one not loaded, slot 0 when none is
    // (`oxi_params::store::save` for a store with no valid slot of ours).
    let slots = store_ref().slots;
    let target = match slots {
        [SlotState::Loaded(_), _] => 1,
        _ => 0,
    };
    if !deliberate && slots[target] == SlotState::Other {
        return Err(FlashError::ForeignData);
    }
    // SAFETY: the only reference to PENDING while it lives: its callers
    // (`params::save`, from the hover-save task and the MAVLink command
    // handler) all run on the one I/O executor and nothing here yields;
    // no interrupt handler touches PENDING.
    let pending = unsafe { &mut *addr_of_mut!(PENDING) };
    pending
        .put_encoded(encode, osd, LAYOUT, deliberate)
        .map_err(|_| FlashError::TooLong)?;
    // SAFETY: STORE is otherwise written only at boot; on this executor
    // nothing else holds a reference to it now (`stored` and
    // `stored_osd` are read at boot only), no interrupt touches it, and
    // on success the board resets before anything reads it again.
    let r = unsafe { with_flash(|f| pending.commit(f, F15G_LAYOUT)) };
    match r {
        Some(Ok(_)) => cortex_m::peripheral::SCB::sys_reset(),
        Some(Err(e)) => Err(FlashError::SaveFailed(e)),
        // `put_encoded` marked it pending; not reached.
        None => Err(FlashError::SaveFailed(SaveError::BadCarry)),
    }
}

/// Nothing is carried across a reset on this family (see the module
/// text): a save was written before its reset. Always `None`.
#[must_use]
pub fn commit_pending(_slots: &[Sector; 2]) -> Option<Result<Selection, SaveError>> {
    None
}

/// Picks the slot to read for [`stored`] and [`stored_osd`]. Call once at
/// boot, after [`commit_pending`].
pub fn open(_slots: &[Sector; 2]) -> Selection {
    // SAFETY: boot, one thread (see STORE).
    let sel = unsafe { with_flash(|f| store::select(f, F15G_LAYOUT)) };
    // SAFETY: as above; the reference above has ended.
    let s = unsafe { store_mut() };
    let r = sel.records;
    let chosen = |k: usize| sel.format == Format::Slot && sel.slot == k;
    s.slots = [
        slot_state(&s.copy[0], chosen(0)),
        slot_state(&s.copy[1], chosen(1)),
    ];
    s.current = [
        sel.slot,
        r[0].offset as usize,
        r[0].room as usize,
        r[1].offset as usize,
        r[1].room as usize,
    ];
    sel
}

/// Record `k` of the slot [`open`] chose.
fn current(k: usize) -> &'static [u8] {
    let s = store_ref();
    if !matches!(s.state, Attach::Ready(..)) {
        return &[];
    }
    let c = s.current;
    #[allow(clippy::cast_possible_truncation, reason = "offsets inside a slot")]
    let r = Region::new(c[1 + 2 * k] as u32, c[2 + 2 * k] as u32);
    s.copy.get(c[0]).map_or(&[], |slot| r.bytes(slot))
}

/// The core's stored table as bytes (empty without an FRAM).
#[must_use]
pub fn stored() -> &'static [u8] {
    current(0)
}

/// The stored OSD settings record as bytes (empty without an FRAM).
#[must_use]
pub fn stored_osd() -> &'static [u8] {
    current(1)
}

/// The boot line when the table loaded: the store's medium.
pub const LOADED_TEXT: &str = "params: loaded from FRAM";

/// Where the plans' area starts in the FRAM: right after the two
/// parameter slots (ADR-0057 NP1; the slots stay where they are).
const PLANS_AT: u32 = 2 * SLOT_LEN as u32;

/// Bytes of the FRAM after the parameter slots, where the plans are kept
/// (ADR-0057 NP1); 0 without an FRAM.
#[must_use]
pub fn plans_len() -> usize {
    let s = store_ref();
    if !matches!(s.state, Attach::Ready(..)) {
        return 0;
    }
    s.size.saturating_sub(PLANS_AT) as usize
}

/// Reads `buf.len()` bytes at `at` of the plans' area; `false` without
/// an FRAM, past the area or on a bus error. On the I/O executor (or at
/// boot), as a save.
pub fn plans_read(at: usize, buf: &mut [u8]) -> bool {
    // SAFETY: as `request_save`: the boot thread or the one I/O executor,
    // which does not yield inside this call; no interrupt touches STORE.
    unsafe { plans_io(at, buf.len(), |f, a| f.read(a, buf).is_ok()) }
}

/// Writes `data` at `at` of the plans' area (complete when this
/// returns); `false` as [`plans_read`]. The control step keeps running
/// above it: SPI2 carries only the FRAM (see the module text).
pub fn plans_write(at: usize, data: &[u8]) -> bool {
    // SAFETY: as in `plans_read`.
    unsafe { plans_io(at, data.len(), |f, a| f.write(a, data).is_ok()) }
}

/// Runs `op` on the FRAM at the area's byte `at` when `len` bytes from
/// there are inside it.
///
/// # Safety
/// As [`store_mut`].
unsafe fn plans_io(at: usize, len: usize, op: impl FnOnce(&mut Fram<SpiDev>, u32) -> bool) -> bool {
    if at.checked_add(len).is_none_or(|end| end > plans_len()) {
        return false;
    }
    // SAFETY: the function's contract.
    let s = unsafe { store_mut() };
    let (Some(f), Ok(a)) = (s.fram.as_mut(), u32::try_from(at)) else {
        return false;
    };
    op(f, PLANS_AT.saturating_add(a))
}

/// Whether the slot not loaded holds a save of ours that did not
/// complete (its open mark without the commit). Another program's data
/// there is not a cut save.
#[must_use]
pub fn other_cut(_found: &Selection) -> bool {
    store_ref().slots.contains(&SlotState::Cut)
}
