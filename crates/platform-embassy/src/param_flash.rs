// SPDX-License-Identifier: GPL-3.0-or-later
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
//! [`MAX_LEN`]. One save writes both; a record left empty stays erased
//! and loads as defaults.

use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};
use core::sync::atomic::{AtomicUsize, Ordering};

use oxi_params::store::{self, Flash};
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

/// Bytes kept for the core's table (the table needs a few hundred).
pub const MAX_LEN: usize = 2048;
/// Bytes kept for the OSD settings record, right after the core's.
pub const OSD_MAX_LEN: usize = 512;
/// A slot's payload: both records.
pub const CAPACITY: usize = MAX_LEN + OSD_MAX_LEN;
/// Bytes a sector must have to be a slot (payload and trailer).
pub const SLOT_LEN: usize = store::slot_len(CAPACITY);
const WORDS: usize = CAPACITY / 4;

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

/// "PSV!" in ASCII: a save is pending.
const PENDING_MAGIC: u32 = 0x5053_5621;

/// Survives a reset (not zeroed by the runtime).
#[repr(C)]
struct Pending {
    magic: u32,
    /// Whole payload words in `data` (always [`WORDS`] when written).
    words: u32,
    data: [u32; WORDS],
}

#[unsafe(link_section = ".uninit.params")]
static mut PENDING: Pending = Pending {
    magic: 0,
    words: 0,
    data: [0; WORDS],
};

/// The origin of the slot [`open`] chose; 0 before it ran.
static CURRENT: AtomicUsize = AtomicUsize::new(0);

/// Why a save could not be requested.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// A record longer than its room ([`MAX_LEN`], [`OSD_MAX_LEN`]).
    TooLong,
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

impl Flash for F4 {
    fn read(&self, slot: usize) -> &[u8] {
        self.slots
            .get(slot)
            // SAFETY: a sector of this MCU's memory-mapped flash (the MCU
            // table's `[flash]` list); only `commit_pending` changes it,
            // and it holds no reference into it while it does.
            .map_or(&[], |s| unsafe {
                core::slice::from_raw_parts(s.origin as *const u8, s.length)
            })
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

    fn program(&mut self, slot: usize, offset: usize, word: u32) -> Result<(), store::FlashError> {
        let s = self.slots.get(slot).ok_or(store::FlashError::Program)?;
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

/// Puts `blob` (the core's table) and `osd` (the OSD settings) in
/// reset-surviving RAM and resets; the next boot writes both.
///
/// # Errors
/// [`FlashError::TooLong`]; on success it does not return.
pub fn request_save(blob: &[u8], osd: &[u8]) -> Result<core::convert::Infallible, FlashError> {
    if blob.len() > MAX_LEN || osd.len() > OSD_MAX_LEN {
        return Err(FlashError::TooLong);
    }
    let word = |i: usize| -> u32 {
        let (rec, at) = if i < MAX_LEN / 4 {
            (blob, 4 * i)
        } else {
            (osd, 4 * i - MAX_LEN)
        };
        let mut w = [0xFF; 4];
        for (k, b) in w.iter_mut().enumerate() {
            if let Some(&x) = rec.get(at + k) {
                *b = x;
            }
        }
        u32::from_le_bytes(w)
    };
    // SAFETY: single writer (the I/O task), interrupts about to stop with
    // the reset; the struct is only read again at the next boot.
    unsafe {
        let p = addr_of_mut!(PENDING);
        for i in 0..WORDS {
            write_volatile(addr_of_mut!((*p).data[i]), word(i));
        }
        write_volatile(addr_of_mut!((*p).words), WORDS as u32);
        write_volatile(addr_of_mut!((*p).magic), PENDING_MAGIC);
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// Call early at boot, before the watchdog starts: writes a pending save
/// into the slot that is not current. Returns `Some(result)` when one was
/// pending.
pub fn commit_pending(slots: &[Sector; 2]) -> Option<Result<Selection, SaveError>> {
    // SAFETY: read once at boot before anything else touches PENDING.
    let (magic, words) = unsafe {
        let p = addr_of!(PENDING);
        (
            read_volatile(addr_of!((*p).magic)),
            read_volatile(addr_of!((*p).words)),
        )
    };
    if magic != PENDING_MAGIC {
        return None;
    }
    // SAFETY: clear first, so a failure cannot repeat on every boot.
    unsafe { write_volatile(addr_of_mut!((*addr_of_mut!(PENDING)).magic), 0) };
    if words as usize != WORDS {
        return Some(Err(SaveError::TooLong));
    }
    // SAFETY: boot, one thread, no interrupt uses PENDING; `request_save`,
    // its only writer, runs much later and never while this reference
    // lives (it ends with this function).
    let data: &[u32; WORDS] = unsafe { &*addr_of!((*addr_of!(PENDING)).data) };
    let mut flash = F4 { slots: *slots };
    Some(store::save(&mut flash, CAPACITY, data))
}

/// Picks the slot to read (the newest valid one, or an old single-slot
/// store in slot 0) for [`stored`] and [`stored_osd`]. Call once at boot,
/// after [`commit_pending`].
pub fn open(slots: &[Sector; 2]) -> Selection {
    let flash = F4 { slots: *slots };
    let sel = store::select(&flash, CAPACITY);
    let origin = slots.get(sel.slot).map_or(0, |s| s.origin);
    CURRENT.store(origin, Ordering::Relaxed);
    sel
}

fn current(at: usize, len: usize) -> &'static [u8] {
    match CURRENT.load(Ordering::Relaxed) {
        0 => &[],
        // SAFETY: inside a store sector of memory-mapped flash (`open`
        // took it from the MCU table, and a slot holds `SLOT_LEN` bytes,
        // checked at build time by the firmware); nothing writes flash
        // after `commit_pending`, which runs before any reader.
        origin => unsafe { core::slice::from_raw_parts((origin + at) as *const u8, len) },
    }
}

/// The core's stored table as bytes (erased flash reads 0xFF; empty
/// before [`open`]).
#[must_use]
pub fn stored() -> &'static [u8] {
    current(0, MAX_LEN)
}

/// The stored OSD settings record as bytes (erased flash reads 0xFF).
#[must_use]
pub fn stored_osd() -> &'static [u8] {
    current(MAX_LEN, OSD_MAX_LEN)
}
