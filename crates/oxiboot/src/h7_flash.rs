// SPDX-License-Identifier: BSD-3-Clause
//! The STM32H7 family's flash rules (ADR-0042, "H7 family"), as plain data
//! and functions tested on the host; `src/stm32h7_flash.rs` only touches
//! the registers.
//!
//! - [`place`]: a layout sector as the flash controller names it (bank,
//!   sector within the bank), from the MCU table's sector list.
//! - [`words_ok`]: a program request is whole flash words inside one bank.
//! - [`outcome`]: a bank's status register after an erase or a program,
//!   read as success or a [`FlashError`]; a double ECC error is a refusal
//!   ([`FlashError::Ecc`]), a corrected single error is not.
//! - [`hardware_watchdog`]: whether the option bytes start IWDG1.
//! - [`BUFFER`]: the write path's buffer on the H7.
//!
//! **Source** (docs/clean-room-policy.md): register offsets and bit
//! positions from stm32-metapac 21.0.0 (`flash_h7`), which embassy-stm32
//! 0.6.0 is built on. The reset values and the option bit's sense are as
//! RM0433 describes them from the author's reading, **not yet compared
//! with the document** (ADR-0042 "H7 family", unverified list).

use crate::layout::Chip;

// --- flash geometry -----------------------------------------------------------

/// The flash's base address (bank 1, sector 0).
pub const FLASH_BASE: u32 = 0x0800_0000;
/// One bank's address span: bank 2 starts here above the base on every
/// RM0433 part (the H743's two 1 MB banks).
pub const BANK_BYTES: u32 = 0x10_0000;
/// The most sectors a bank can have (FLASH_CR.SNB is three bits).
pub const SECTORS_PER_BANK: u32 = 8;
/// The flash word of the RM0433, RM0399 and RM0468 chips: 256 bits with
/// their ECC (the table's `program_bytes`; the fail-address register
/// counts in it).
pub const WORD: u32 = 32;
/// The write path's buffer on the H7 (`Writer<_, BUFFER>`): the firmware's
/// header is one vector-table alignment, 1024 bytes, so its vectors lie
/// past the default 1024-byte chunk and the first check needs two.
pub const BUFFER: usize = 2 * crate::writer::CHUNK;

/// A sector as the flash controller names it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Place {
    /// 0: bank 1, 1: bank 2 (the register block's index).
    pub bank: u8,
    /// The sector within its bank (FLASH_CR.SNB).
    pub snb: u8,
}

/// The bank holding `addr`, or `None` outside the flash.
#[must_use]
pub const fn bank_of(addr: u32) -> Option<u8> {
    if addr < FLASH_BASE {
        return None;
    }
    match (addr - FLASH_BASE) / BANK_BYTES {
        0 => Some(0),
        1 => Some(1),
        _ => None,
    }
}

/// Sector `n` of the chip's layout list, as the controller names it: its
/// bank, and its number counted from the bank's first sector in the
/// table's list. The geometry is the MCU table's (`[flash] sectors`), so
/// any RM0433, RM0399 or RM0468 chip (two banks or one, any size) needs
/// no code here. `None`: no such sector, a sector that does not follow
/// the one before it in its bank, or more sectors than SNB can name (a
/// table error the erase must not guess around).
#[must_use]
pub fn place(chip: &Chip, n: usize) -> Option<Place> {
    let s = chip.sectors.get(n)?;
    let bank = bank_of(s.origin)?;
    if s.length == 0 || bank_of(s.origin + (s.length - 1)) != Some(bank) {
        return None;
    }
    let mut snb = 0u32;
    let mut next = FLASH_BASE + u32::from(bank) * BANK_BYTES;
    for t in &chip.sectors[..n] {
        if bank_of(t.origin) == Some(bank) {
            if t.origin != next {
                return None;
            }
            next = t.origin + t.length;
            snb += 1;
        }
    }
    if s.origin != next || snb >= SECTORS_PER_BANK {
        return None;
    }
    Some(Place {
        bank,
        snb: snb as u8,
    })
}

/// A program request is whole flash words of `unit` bytes (the table's
/// `program_bytes`), on a word boundary, inside one bank: the controller
/// fills one word at a time and a word never spans two banks.
#[must_use]
pub fn words_ok(addr: u32, len: usize, unit: u32) -> bool {
    let Ok(len) = u32::try_from(len) else {
        return false;
    };
    if unit == 0 || len == 0 || !addr.is_multiple_of(unit) || !len.is_multiple_of(unit) {
        return false;
    }
    match (bank_of(addr), addr.checked_add(len - 1).and_then(bank_of)) {
        (Some(a), Some(b)) => a == b,
        _ => false,
    }
}

// --- flash registers ------------------------------------------------------------

/// The flash interface's base.
pub const FLASH: u32 = 0x5200_2000;
/// FLASH_ACR (both banks): read latency and signal delay.
pub const FLASH_ACR: u32 = FLASH;
/// FLASH_OPTSR_CUR: the option status in force.
pub const FLASH_OPTSR_CUR: u32 = FLASH + 0x1C;
/// Offset of a bank's register block: bank 1 at 0x04, bank 2 at 0x104.
pub const BANK_STRIDE: u32 = 0x100;
/// FLASH_KEYRx within a bank block.
pub const KEYR: u32 = 0x00;
/// FLASH_CRx within a bank block.
pub const CR: u32 = 0x08;
/// FLASH_SRx within a bank block.
pub const SR: u32 = 0x0C;
/// FLASH_CCRx (flag clear) within a bank block.
pub const CCR: u32 = 0x10;
/// FLASH_FARx (the ECC fail address) within a bank block.
pub const FAR: u32 = 0x5C;

/// A bank register's address.
#[must_use]
pub const fn bank_reg(bank: u8, off: u32) -> u32 {
    FLASH + 0x04 + BANK_STRIDE * bank as u32 + off
}

/// The unlock sequence written to FLASH_KEYRx.
pub const KEYS: [u32; 2] = [0x4567_0123, 0xCDEF_89AB];

/// CR: the bank's registers are locked.
pub const CR_LOCK: u32 = 1 << 0;
/// CR: program.
pub const CR_PG: u32 = 1 << 1;
/// CR: sector erase.
pub const CR_SER: u32 = 1 << 2;
/// CR: parallelism field.
pub const CR_PSIZE: u32 = 0b11 << 4;
/// CR: x32 parallelism (what embassy-stm32 uses; works over the whole
/// 1.62-3.6 V range).
pub const CR_PSIZE_X32: u32 = 0b10 << 4;
/// CR: start an erase.
pub const CR_START: u32 = 1 << 7;
/// CR: sector number field's shift (three bits).
pub const CR_SNB_SHIFT: u32 = 8;
/// CR at reset: locked, x64 parallelism.
pub const CR_RESET: u32 = CR_LOCK | (0b11 << 4);

/// SR: an operation is running.
pub const SR_BSY: u32 = 1 << 0;
/// SR: the write buffer holds part of a word.
pub const SR_WBNE: u32 = 1 << 1;
/// SR: a word is queued for programming.
pub const SR_QW: u32 = 1 << 2;
/// SR: end of operation.
pub const SR_EOP: u32 = 1 << 16;
/// SR: write protection.
pub const SR_WRPERR: u32 = 1 << 17;
/// SR: programming sequence.
pub const SR_PGSERR: u32 = 1 << 18;
/// SR: strobe (a word written twice before it was programmed).
pub const SR_STRBERR: u32 = 1 << 19;
/// SR: inconsistency (a word's writes not consecutive).
pub const SR_INCERR: u32 = 1 << 21;
/// SR: the operation failed.
pub const SR_OPERR: u32 = 1 << 22;
/// SR: read protection.
pub const SR_RDPERR: u32 = 1 << 23;
/// SR: secure-area read.
pub const SR_RDSERR: u32 = 1 << 24;
/// SR: a single ECC error, corrected.
pub const SR_SNECCERR: u32 = 1 << 25;
/// SR: a double ECC error, not correctable.
pub const SR_DBECCERR: u32 = 1 << 26;
/// SR: CRC done.
pub const SR_CRCEND: u32 = 1 << 27;
/// SR: CRC read error.
pub const SR_CRCRDERR: u32 = 1 << 28;
/// CCR: every clear bit (the same positions as SR's flags).
pub const CCR_ALL: u32 = SR_EOP
    | SR_WRPERR
    | SR_PGSERR
    | SR_STRBERR
    | SR_INCERR
    | SR_OPERR
    | SR_RDPERR
    | SR_RDSERR
    | SR_SNECCERR
    | SR_DBECCERR
    | SR_CRCEND
    | SR_CRCRDERR;
/// ACR at reset: seven wait states, the longest signal delay. Raising the
/// latency is safe at any clock, so the hand-over writes it at once.
pub const ACR_RESET: u32 = 0x37;
/// OPTSR: IWDG1 under software control (clear: started at every reset).
pub const OPTSR_IWDG1_SW: u32 = 1 << 4;

/// Why a flash operation failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FlashError {
    /// The controller had not finished (BSY, QW or WBNE still set).
    Busy,
    /// Write or read protection: the option bytes protect the sector.
    Protected,
    /// A programming-sequence, strobe or inconsistency error: the write
    /// was not whole words in order.
    Sequence,
    /// The operation itself failed.
    Operation,
    /// A double ECC error: a word that cannot be read back.
    Ecc,
}

/// A bank's status after an erase or a program (flags cleared before it
/// started). A corrected single ECC error is not a failure; a double one
/// is ([`FlashError::Ecc`]): the write path then refuses the download.
///
/// # Errors
/// See [`FlashError`]; the first match in that order.
pub const fn outcome(sr: u32) -> Result<(), FlashError> {
    if sr & (SR_BSY | SR_QW | SR_WBNE) != 0 {
        Err(FlashError::Busy)
    } else if sr & (SR_WRPERR | SR_RDPERR | SR_RDSERR) != 0 {
        Err(FlashError::Protected)
    } else if sr & (SR_PGSERR | SR_STRBERR | SR_INCERR) != 0 {
        Err(FlashError::Sequence)
    } else if sr & SR_OPERR != 0 {
        Err(FlashError::Operation)
    } else if sr & SR_DBECCERR != 0 {
        Err(FlashError::Ecc)
    } else {
        Ok(())
    }
}

/// The controller is idle: nothing running, nothing queued.
#[must_use]
pub const fn idle(sr: u32) -> bool {
    sr & (SR_BSY | SR_QW | SR_WBNE) == 0
}

/// The CR value that starts erasing sector `snb`.
#[must_use]
pub const fn erase_cr(snb: u8) -> u32 {
    CR_SER | CR_PSIZE_X32 | ((snb as u32 & 0x7) << CR_SNB_SHIFT)
}

/// The CR value held while words are written.
pub const PROGRAM_CR: u32 = CR_PG | CR_PSIZE_X32;

/// Whether the option bytes start IWDG1 at every reset. Only then does
/// OxiBoot stretch and feed it (a sector erase would outlast its reset
/// timeout), as on the F4.
#[must_use]
pub const fn hardware_watchdog(optsr: u32) -> bool {
    optsr & OPTSR_IWDG1_SW == 0
}

#[cfg(test)]
pub(crate) mod tests;
