// SPDX-License-Identifier: GPL-3.0-or-later
//! Parameter storage in flash sector 10 (0x080C0000, 128 KB) of the F405.
//!
//! The F405 has one flash bank: while a sector is erased (1-2 s) no code
//! runs from flash, so the 1 kHz loop would stop and the watchdog reset the
//! board mid-erase. Saving is therefore done **across a reset**: the
//! running firmware puts the encoded blob in RAM that survives a reset
//! ([`request_save`]) and resets; first thing at boot, before the watchdog
//! and the control loop start, [`commit_pending`] erases the sector and
//! writes the blob. Reading is a plain memory-mapped slice ([`stored`]).
//! The blob format (magic, count, entries, CRC-32) is `oxi-params`'.
//!
//! The sector holds two records: the core's table at [`BASE`] and the OSD
//! settings (ADR-0027, a table of the platform's own) at [`OSD_BASE`]. One
//! erase covers both, so every save writes both; a record left empty
//! stays erased and loads as defaults.

use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

/// Start of the parameter sector.
pub const BASE: usize = 0x080C_0000;
/// Sector number for the erase command.
const SECTOR: u32 = 10;
/// Bytes kept for the blob (the table needs a few hundred).
pub const MAX_LEN: usize = 2048;
/// Start of the OSD settings record, right after the core's.
pub const OSD_BASE: usize = BASE + MAX_LEN;
/// Bytes kept for the OSD settings record.
pub const OSD_MAX_LEN: usize = 512;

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
    len: u32,
    data: [u32; MAX_LEN / 4],
    osd_len: u32,
    osd: [u32; OSD_MAX_LEN / 4],
}

#[unsafe(link_section = ".uninit.params")]
static mut PENDING: Pending = Pending {
    magic: 0,
    len: 0,
    data: [0; MAX_LEN / 4],
    osd_len: 0,
    osd: [0; OSD_MAX_LEN / 4],
};

/// Why a save could not be done.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// Blob longer than [`MAX_LEN`].
    TooLong,
    /// The sector erase failed: nothing was programmed, the sector may
    /// hold the old table, a partly erased one or nothing.
    Erase,
    /// Programming failed after the erase: the old table is gone and the
    /// new one is incomplete (its CRC fails, the next load gives defaults).
    Program,
}

/// The stored region as bytes (erased flash reads 0xFF).
#[must_use]
pub fn stored() -> &'static [u8] {
    // SAFETY: the sector is memory-mapped read-only flash of this MCU;
    // nothing writes it while the firmware runs (only `commit_pending`,
    // before any reader exists).
    unsafe { core::slice::from_raw_parts(BASE as *const u8, MAX_LEN) }
}

/// The stored OSD settings record as bytes (erased flash reads 0xFF).
#[must_use]
pub fn stored_osd() -> &'static [u8] {
    // SAFETY: as `stored`, the next bytes of the same sector.
    unsafe { core::slice::from_raw_parts(OSD_BASE as *const u8, OSD_MAX_LEN) }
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
    // SAFETY: single writer (the I/O task), interrupts about to stop with
    // the reset; the struct is only read again at the next boot.
    unsafe {
        let p = addr_of_mut!(PENDING);
        for (i, chunk) in blob.chunks(4).enumerate() {
            let mut w = [0xFF; 4];
            w[..chunk.len()].copy_from_slice(chunk);
            write_volatile(addr_of_mut!((*p).data[i]), u32::from_le_bytes(w));
        }
        for (i, chunk) in osd.chunks(4).enumerate() {
            let mut w = [0xFF; 4];
            w[..chunk.len()].copy_from_slice(chunk);
            write_volatile(addr_of_mut!((*p).osd[i]), u32::from_le_bytes(w));
        }
        write_volatile(addr_of_mut!((*p).len), blob.len() as u32);
        write_volatile(addr_of_mut!((*p).osd_len), osd.len() as u32);
        write_volatile(addr_of_mut!((*p).magic), PENDING_MAGIC);
    }
    cortex_m::peripheral::SCB::sys_reset()
}

/// Call early at boot, before the watchdog starts: writes a pending save.
/// Returns `Some(result)` when one was pending.
pub fn commit_pending() -> Option<Result<(), FlashError>> {
    // SAFETY: read once at boot before anything else touches PENDING.
    let (magic, len, osd_len) = unsafe {
        let p = addr_of!(PENDING);
        (
            read_volatile(addr_of!((*p).magic)),
            read_volatile(addr_of!((*p).len)),
            read_volatile(addr_of!((*p).osd_len)),
        )
    };
    if magic != PENDING_MAGIC {
        return None;
    }
    // SAFETY: clear first, so a failure cannot repeat on every boot.
    unsafe { write_volatile(addr_of_mut!((*addr_of_mut!(PENDING)).magic), 0) };
    let words = (len as usize).div_ceil(4);
    let osd_words = (osd_len as usize).div_ceil(4);
    if words > MAX_LEN / 4 || osd_words > OSD_MAX_LEN / 4 {
        return Some(Err(FlashError::TooLong));
    }
    Some(write_sector(words, osd_words))
}

fn wait_idle() -> u32 {
    // SAFETY: flash status register.
    unsafe {
        while read_volatile(SR) & SR_BSY != 0 {}
        read_volatile(SR)
    }
}

fn write_sector(words: usize, osd_words: usize) -> Result<(), FlashError> {
    // SAFETY: the documented F4 sequence: unlock, clear old error flags,
    // sector erase, then 32-bit programming word by word, lock again.
    // Runs before the control loop and USB exist; the CPU stalls on flash
    // fetches during the erase, which is harmless here.
    unsafe {
        if read_volatile(CR) & CR_LOCK != 0 {
            write_volatile(KEYR, KEY1);
            write_volatile(KEYR, KEY2);
        }
        let _ = wait_idle();
        write_volatile(SR, SR_ERRORS);
        write_volatile(CR, CR_PSIZE_X32 | CR_SER | (SECTOR << 3));
        write_volatile(CR, CR_PSIZE_X32 | CR_SER | (SECTOR << 3) | CR_STRT);
        if wait_idle() & SR_ERRORS != 0 {
            write_volatile(CR, CR_LOCK);
            return Err(FlashError::Erase);
        }
        let mut bad = false;
        write_volatile(CR, CR_PSIZE_X32 | CR_PG);
        let p = addr_of!(PENDING);
        for i in 0..words {
            if bad {
                break;
            }
            let w = read_volatile(addr_of!((*p).data[i]));
            write_volatile((BASE + 4 * i) as *mut u32, w);
            bad = wait_idle() & SR_ERRORS != 0;
        }
        for i in 0..osd_words {
            if bad {
                break;
            }
            let w = read_volatile(addr_of!((*p).osd[i]));
            write_volatile((OSD_BASE + 4 * i) as *mut u32, w);
            bad = wait_idle() & SR_ERRORS != 0;
        }
        write_volatile(CR, CR_LOCK);
        if bad {
            Err(FlashError::Program)
        } else {
            Ok(())
        }
    }
}
