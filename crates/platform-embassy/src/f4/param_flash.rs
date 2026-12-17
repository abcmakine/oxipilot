// SPDX-License-Identifier: BSD-3-Clause
//! Parameter storage in two flash sectors of the F405 (ADR-0034).
//!
//! The store logic (which slot is current, the trailer, the write order)
//! is `oxi_params::store`, tested on the host; this file is the F4 flash
//! behind its `Flash` trait. The sectors come from the MCU table
//! (`[param_store]`, written into the firmware's `layout.rs` by its
//! `build.rs`) and are passed in: no address is fixed here.
//!
//! The F405 has one flash bank: while a sector is erased (1 s typical,
//! 2 s max for 128 KB) no code runs from flash, so the 1 kHz loop would
//! stop and the watchdog reset the board mid-erase. Saving is therefore
//! done **across a reset**: the running firmware puts the encoded records
//! in RAM that survives a reset ([`request_save`]) and resets; first thing
//! at boot, before the watchdog and the control loop start,
//! [`commit_pending`] writes them into the slot that is not current. A
//! power cut at any point of that leaves the current slot as it was.
//! [`open`] then picks the slot to read, and [`stored`] / [`stored_osd`]
//! are plain memory-mapped slices of it.
//!
//! A slot's payload holds two records, as the single-slot store did: the
//! core's table at offset 0 and the OSD settings (ADR-0027) at
//! [`MAX_LEN`] ([`LAYOUT`]). One save writes both; a record left empty
//! stays erased and loads as defaults. The trailer at the end of the
//! sector says where the records are, so [`stored`] and [`stored_osd`]
//! read them from there, not from these constants (E1b).

use core::ptr::{addr_of_mut, read_volatile, write_volatile};
use core::sync::atomic::{AtomicUsize, Ordering};

use oxi_params::store::{self, Carry, F15G_LAYOUT, Flash, Layout, Region};
pub use oxi_params::store::{Format, SaveError, Selection};

/// One flash sector of the store (from the MCU table).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Sector {
    /// Sector number for the erase command.
    pub number: u8,
    /// First byte's address.
    pub origin: usize,
    /// Bytes.
    pub length: usize,
}

/// Bytes kept for the core's table: 5120 (DL-new), room for 243
/// parameters at 21 B each. 4096 (DL124, 194) was outgrown by a plane
/// image with the neural-network door (209). The room is not tied to the
/// sector (128 KB) but costs RAM: `PENDING` carries the whole payload
/// across the reset. A slot written with 4096 still loads, as its trailer
/// says where its records are. The H7's FRAM store
/// (`crates/firmware/src/targets/stm32/param_fram.rs`) keeps 4096: its
/// slots sit at fixed offsets of `SLOT_LEN`, so its value is not this one.
pub const MAX_LEN: usize = 5120;
/// Bytes kept for the OSD settings record, right after the core's.
pub const OSD_MAX_LEN: usize = 512;
/// A slot's payload: both records.
pub const CAPACITY: usize = MAX_LEN + OSD_MAX_LEN;
/// Bytes a sector must have to be a slot (payload and trailer).
pub const SLOT_LEN: usize = CAPACITY + store::TRAILER_LEN;
/// Where this firmware writes its records. A slot written before DL124
/// (records at 0 and 2048) still loads: its trailer says where its
/// records are. Firmware older than E1b, which reads the F15g places, does
/// not find the OSD record of a slot written by this one after a
/// downgrade.
#[allow(clippy::cast_possible_truncation, reason = "a few KB")]
pub const LAYOUT: Layout = [
    Region::new(0, MAX_LEN as u32),
    Region::new(MAX_LEN as u32, OSD_MAX_LEN as u32),
];

const FLASH: usize = 0x4002_3C00;
const KEYR: *mut u32 = (FLASH + 0x04) as *mut u32;
const SR: *mut u32 = (FLASH + 0x0C) as *mut u32;
const CR: *mut u32 = (FLASH + 0x10) as *mut u32;
const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;
const CR_PG: u32 = 1 << 0;
const CR_SER: u32 = 1 << 1;
const CR_PSIZE_X32: u32 = 0b10 << 8;
const CR_STRT: u32 = 1 << 16;
const CR_LOCK: u32 = 1 << 31;
const SR_BSY: u32 = 1 << 16;
/// WRPERR | PGAERR | PGPERR | PGSERR.
const SR_ERRORS: u32 = 0xF0;

/// The save request carried across the reset: the payload, its layout,
/// whether the operator asked, and a CRC over it (`store::Carry`).
/// Survives a reset (not zeroed by the runtime); every bit pattern is a
/// valid value, and only a checked one is saved.
#[unsafe(link_section = ".uninit.params")]
static mut PENDING: Carry<CAPACITY> = Carry::new();

/// What [`open`] chose: the slot's origin and length, then offset and
/// room of the core record and of the OSD record; origin 0 before it ran.
static CURRENT: [AtomicUsize; 6] = [const { AtomicUsize::new(0) }; 6];

/// Why a save could not be requested.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// A record longer than its room ([`MAX_LEN`], [`OSD_MAX_LEN`]).
    TooLong,
    /// A save written at once failed (the H7's FRAM); never on this
    /// family, whose save is written at the next boot.
    SaveFailed(SaveError),
}

/// The F4 flash registers behind the store's trait.
struct F4 {
    slots: [Sector; 2],
}

impl F4 {
    /// Unlocks, clears old error flags, runs `op` (which starts one
    /// operation), waits for it and locks again; `Err` on an error flag.
    fn run(op: impl FnOnce()) -> Result<(), ()> {
        // SAFETY: the documented F4 sequence on the flash registers of
        // this MCU (RM0090 "Flash memory interface"); runs only from
        // `commit_pending`, before the control loop, USB or any other
        // flash user exists. The CPU stalls on fetches while it runs,
        // which is harmless here.
        unsafe {
            if read_volatile(CR) & CR_LOCK != 0 {
                write_volatile(KEYR, KEY1);
                write_volatile(KEYR, KEY2);
            }
            let _ = wait_idle();
            write_volatile(SR, SR_ERRORS);
            op();
            let bad = wait_idle() & SR_ERRORS != 0;
            write_volatile(CR, CR_LOCK);
            if bad { Err(()) } else { Ok(()) }
        }
    }
}

/// The bytes of a store sector, memory-mapped.
fn sector_bytes(origin: usize, length: usize) -> &'static [u8] {
    if origin == 0 {
        return &[];
    }
    // SAFETY: `origin`/`length` are a sector of this MCU's memory-mapped
    // flash (the MCU table's `[flash]` list, via `layout.rs`); only
    // `commit_pending` changes it, before any reader exists, and it holds
    // no reference into it while it erases or programs.
    unsafe { core::slice::from_raw_parts(origin as *const u8, length) }
}

impl Flash for F4 {
    /// x32 parallelism: one word per program (`program_bytes` 4 in the
    /// MCU table).
    fn unit(&self) -> usize {
        4
    }

    fn slot_len(&self, slot: usize) -> usize {
        self.slots.get(slot).map_or(0, |s| s.length)
    }

    fn read(&self, slot: usize) -> Option<&[u8]> {
        Some(
            self.slots
                .get(slot)
                .map_or(&[], |s| sector_bytes(s.origin, s.length)),
        )
    }

    fn erase(&mut self, slot: usize) -> Result<(), store::FlashError> {
        let s = self.slots.get(slot).ok_or(store::FlashError::Erase)?;
        let snb = u32::from(s.number) << 3;
        Self::run(|| {
            // SAFETY: sector erase of a store sector (see `run`).
            unsafe {
                write_volatile(CR, CR_PSIZE_X32 | CR_SER | snb);
                write_volatile(CR, CR_PSIZE_X32 | CR_SER | snb | CR_STRT);
            }
        })
        .map_err(|()| store::FlashError::Erase)
    }

    fn program(
        &mut self,
        slot: usize,
        offset: usize,
        data: &[u8],
    ) -> Result<(), store::FlashError> {
        let s = self.slots.get(slot).ok_or(store::FlashError::Program)?;
        let &[b0, b1, b2, b3] = data else {
            return Err(store::FlashError::Program);
        };
        let word = u32::from_le_bytes([b0, b1, b2, b3]);
        if !offset.is_multiple_of(4) || offset + 4 > s.length {
            return Err(store::FlashError::Program);
        }
        let at = (s.origin + offset) as *mut u32;
        Self::run(|| {
            // SAFETY: a 32-bit program of an aligned word inside a store
            // sector (checked above), with PG set (see `run`).
            unsafe {
                write_volatile(CR, CR_PSIZE_X32 | CR_PG);
                write_volatile(at, word);
            }
        })
        .map_err(|()| store::FlashError::Program)
    }
}

fn wait_idle() -> u32 {
    // SAFETY: a read of the flash status register.
    unsafe {
        while read_volatile(SR) & SR_BSY != 0 {}
        read_volatile(SR)
    }
}

/// Has `encode` write the core's table straight into the reset-surviving
/// buffer (it gets the record's room, [`MAX_LEN`] bytes, and returns the
/// length it wrote, `None` if it could not), adds `osd` (the OSD
/// settings) and a CRC, and resets; the next boot writes both. No copy of
/// the image is made on a stack. `deliberate`: the operator asked (a slot
/// of a newer format is replaced only then).
///
/// # Errors
/// [`FlashError::TooLong`]; on success it does not return.
pub fn request_save(
    encode: impl FnOnce(&mut [u8]) -> Option<usize>,
    osd: &[u8],
    deliberate: bool,
) -> Result<core::convert::Infallible, FlashError> {
    // A save asked for while another is being written to flash cannot
    // happen: the flash is written only at the next boot (`commit_pending`,
    // before any task exists), and a request that succeeds never returns.
    // A request that fails (`TooLong`) clears the mark first, so no older
    // image is left half replaced; nothing is pending at run time anyway
    // (the boot's commit cleared it).
    //
    // SAFETY: the only reference to PENDING while it lives. Its callers
    // (`params::save`, from the hover-save task and the MAVLink command
    // handler) all run on the I/O executor and nothing here yields before
    // the reset, so two cannot hold it at once; no interrupt handler
    // touches PENDING, and `encode` does not call back here.
    let pending = unsafe { &mut *addr_of_mut!(PENDING) };
    pending
        .put_encoded(encode, osd, LAYOUT, deliberate)
        .map_err(|_| FlashError::TooLong)?;
    cortex_m::peripheral::SCB::sys_reset()
}

/// Call early at boot, before the watchdog starts: checks a pending save
/// and writes it into the slot that is not current. Returns
/// `Some(result)` when one was pending (a buffer that fails its CRC is
/// `SaveError::BadCarry`, nothing erased).
pub fn commit_pending(slots: &[Sector; 2]) -> Option<Result<Selection, SaveError>> {
    // SAFETY: boot, one thread, no interrupt uses PENDING; `request_save`,
    // its only other user, runs much later and never while this reference
    // lives (it ends with this function).
    let pending = unsafe { &mut *addr_of_mut!(PENDING) };
    let mut flash = F4 { slots: *slots };
    pending.commit(&mut flash, F15G_LAYOUT)
}

/// Picks the slot to read (the newest one whose core record decodes, an
/// old single-slot store in slot 0 when it is newer or nothing else is
/// there) for [`stored`] and [`stored_osd`]. Call once at boot, after
/// [`commit_pending`].
pub fn open(slots: &[Sector; 2]) -> Selection {
    let flash = F4 { slots: *slots };
    let sel = store::select(&flash, F15G_LAYOUT);
    if let Some(s) = slots.get(sel.slot) {
        let r = sel.records;
        let words = [
            s.origin,
            s.length,
            r[0].offset as usize,
            r[0].room as usize,
            r[1].offset as usize,
            r[1].room as usize,
        ];
        for (c, w) in CURRENT.iter().zip(words) {
            c.store(w, Ordering::Relaxed);
        }
    }
    sel
}

/// Whether this MCU table gives the board a store a Save can write (two
/// sectors; the H7 module answers for its FRAM).
#[must_use]
pub fn available(slots: &[Sector; 2]) -> bool {
    slots[0].length != 0
}

/// A line on the store for the status text: nothing on this family (the
/// boot line says it all), so `false`. The H7 module names its FRAM.
pub fn describe(_out: &mut impl core::fmt::Write) -> bool {
    false
}

/// Record `k` of the slot [`open`] chose, as the trailer placed it.
fn current(k: usize) -> &'static [u8] {
    let w = |i: usize| CURRENT[i].load(Ordering::Relaxed);
    #[allow(clippy::cast_possible_truncation, reason = "offsets inside a sector")]
    let r = Region::new(w(2 + 2 * k) as u32, w(3 + 2 * k) as u32);
    r.bytes(sector_bytes(w(0), w(1)))
}

/// The core's stored table as bytes (erased flash reads 0xFF; empty
/// before [`open`]).
#[must_use]
pub fn stored() -> &'static [u8] {
    current(0)
}

/// The stored OSD settings record as bytes (erased flash reads 0xFF).
#[must_use]
pub fn stored_osd() -> &'static [u8] {
    current(1)
}

/// The boot line when the table loaded: the store's medium.
pub const LOADED_TEXT: &str = "params: loaded from flash";

/// Bytes where the plans can be kept (ADR-0057 NP1): none on this family
/// yet. The store is in the code's bank, whose erase stalls every fetch
/// for up to 2 s (module text), so a plan cannot be written while the
/// loop runs; the plans last until the next power cycle.
#[must_use]
pub const fn plans_len() -> usize {
    0
}

/// Reads the plans' area: never (see [`plans_len`]).
pub const fn plans_read(_at: usize, _buf: &mut [u8]) -> bool {
    false
}

/// Writes the plans' area: never (see [`plans_len`]).
pub const fn plans_write(_at: usize, _data: &[u8]) -> bool {
    false
}

/// Whether the slot not loaded holds a save that did not complete
/// (the store's own answer on this family).
#[must_use]
pub fn other_cut(found: &Selection) -> bool {
    found.other_incomplete
}
