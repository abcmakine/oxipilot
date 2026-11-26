// SPDX-License-Identifier: BSD-3-Clause
//! Parameter store on the H7: the board's SPI FRAM (ADR-0034, DL289).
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
//! An FRAM needs no erase and stalls nothing, but the save still goes
//! across a reset as on the F4: [`request_save`] puts the records in RAM
//! that survives a reset and resets, and [`commit_pending`] writes them at
//! the next boot, before the watchdog, the control loop and any task
//! exist. So no FRAM access ever runs beside the control step, the
//! board behaves the same on both families, and a table taken at boot
//! (`BRD_*`, ADR-0045) applies after the Save's restart.
//!
//! [`attach`] reads both slots into a RAM copy ([`oxi_drivers::fram::
//! SlotStore`]); [`stored`] and [`stored_osd`] are slices of that copy,
//! which never changes after the boot.

use core::ptr::addr_of_mut;

use oxi_board::image::Bus;
use oxi_drivers::fram::{Chip, Fram, SlotStore};
use oxi_params::store::{self, Carry, F15G_LAYOUT, Flash, Layout, Region};
pub use oxi_params::store::{Format, SaveError, Selection};

use crate::gpio::Pin;
use crate::spi::{SpiBus, SpiDev};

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

/// Bytes kept for the core's table (as the F4 module).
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
}

/// Written only at boot ([`attach`], [`commit_pending`], [`open`]), on
/// the one thread there is then; read-only afterwards ([`stored`],
/// [`stored_osd`], [`available`], [`describe`]).
static mut STORE: Store = Store {
    copy: [[0; SLOT_LEN]; 2],
    fram: None,
    size: 0,
    state: Attach::NotTried,
    current: [0; 5],
};

/// The save request carried across the reset (as the F4 module).
#[unsafe(link_section = ".uninit.params")]
static mut PENDING: Carry<CAPACITY> = Carry::new();

/// The store, for the boot functions.
///
/// # Safety
/// Only at boot, before any task or interrupt that reads the store
/// exists, and no other reference to `STORE` may live meanwhile.
unsafe fn store_mut() -> &'static mut Store {
    // SAFETY: see the function's contract.
    unsafe { &mut *addr_of_mut!(STORE) }
}

/// The store, read-only (after the boot).
fn store_ref() -> &'static Store {
    // SAFETY: after the boot functions returned nothing writes STORE
    // again (see its note); before that, only they run.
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
                let room = if size == 0 { chip.size } else { size.min(chip.size) };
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

/// What [`attach`] found.
#[must_use]
pub fn attached() -> Attach {
    store_ref().state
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
        Attach::Ready(c, hz) => write!(
            out,
            "params: FRAM {} {} KB at {} MHz",
            c.maker_name(),
            c.size / 1024,
            hz / 1_000_000
        ),
    };
    true
}

/// A store with no slots (no FRAM): every slot reads empty, nothing is
/// written.
struct NoStore;

impl Flash for NoStore {
    fn read(&self, _slot: usize) -> &[u8] {
        &[]
    }

    fn erase(&mut self, _slot: usize) -> Result<(), store::FlashError> {
        Err(store::FlashError::Erase)
    }

    fn program(&mut self, _slot: usize, _offset: usize, _word: u32) -> Result<(), store::FlashError> {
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

/// Has `encode` write the core's table straight into the reset-surviving
/// buffer, adds `osd` and a CRC, and resets; the next boot writes both
/// into the FRAM (see the module text).
///
/// # Errors
/// [`FlashError::NoStore`] without an FRAM, [`FlashError::TooLong`]; on
/// success it does not return.
pub fn request_save(
    encode: impl FnOnce(&mut [u8]) -> Option<usize>,
    osd: &[u8],
    deliberate: bool,
) -> Result<core::convert::Infallible, FlashError> {
    if !matches!(store_ref().state, Attach::Ready(..)) {
        return Err(FlashError::NoStore);
    }
    // SAFETY: the only reference to PENDING while it lives; its callers
    // run on the I/O executor and nothing here yields before the reset
    // (as the F4 module); no interrupt handler touches PENDING.
    let pending = unsafe { &mut *addr_of_mut!(PENDING) };
    pending
        .put_encoded(encode, osd, LAYOUT, deliberate)
        .map_err(|_| FlashError::TooLong)?;
    cortex_m::peripheral::SCB::sys_reset()
}

/// Call at boot after [`attach`], before the watchdog starts: checks a
/// pending save and writes it into the slot that is not current. Without
/// an FRAM a pending save fails (`SaveError::Erase`) and is dropped.
pub fn commit_pending(_slots: &[Sector; 2]) -> Option<Result<Selection, SaveError>> {
    // SAFETY: boot, one thread; no interrupt uses PENDING or STORE, and
    // `request_save` runs much later.
    let pending = unsafe { &mut *addr_of_mut!(PENDING) };
    // SAFETY: as above.
    unsafe { with_flash(|f| pending.commit(f, F15G_LAYOUT)) }
}

/// Picks the slot to read for [`stored`] and [`stored_osd`]. Call once at
/// boot, after [`commit_pending`].
pub fn open(_slots: &[Sector; 2]) -> Selection {
    // SAFETY: boot, one thread (see STORE).
    let sel = unsafe { with_flash(|f| store::select(f, F15G_LAYOUT)) };
    // SAFETY: as above; the reference above has ended.
    let s = unsafe { store_mut() };
    let r = sel.records;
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
