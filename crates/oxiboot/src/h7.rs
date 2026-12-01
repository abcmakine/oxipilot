// SPDX-License-Identifier: BSD-3-Clause
//! The STM32H7 family's rules (ADR-0042, "H7 family"), as plain data and
//! functions tested on the host; `src/h7_chip.rs` only touches the
//! registers.
//!
//! - [`place`]: a layout sector as the flash controller names it (bank,
//!   sector within the bank), and [`words_ok`]: a program request is whole
//!   32-byte flash words inside one bank.
//! - [`outcome`]: a bank's status register after an erase or a program,
//!   read as success or a [`FlashError`]; a double ECC error is a refusal
//!   ([`FlashError::Ecc`]), a corrected single error is not.
//! - [`fault_mark`] and [`skip`]: a read of a half-written flash word
//!   (a power cut during a program) raises a double ECC error, which is a
//!   bus fault on the H7. The fault handler records which region faulted
//!   in RTC backup register 1 and resets; the next start skips that region
//!   (the board image: the chip's defaults; slot A: no firmware, so USB
//!   DFU) until a download rewrites it ([`after_download`]).
//! - [`hardware_watchdog`]: whether the option bytes start IWDG1.
//! - [`PLAN`]: the H7 hand-over plan, run between the core's
//!   [`QUIET`](crate::handover::QUIET) and
//!   [`CLEAR`](crate::handover::CLEAR): caches off, the peripherals
//!   OxiBoot used reset and unclocked, the clock tree back on the HSI with
//!   HSI48 off, the flash controller locked at its reset latency.
//!
//! **Source** (docs/clean-room-policy.md): register offsets and bit
//! positions from stm32-metapac 21.0.0 (`flash_h7`, `rcc_h7rm0433`,
//! `pwr_h7rm0433`, `crs_v1`; the STM32H743 chip's peripheral bases), which
//! embassy-stm32 0.6.0 is built on. The reset values, the double-ECC bus
//! fault, the fail-address register's unit and the option bit's sense are
//! as RM0433 describes them from the author's reading, **not yet compared
//! with the document** (ADR-0042 "H7 family", unverified list).

use crate::layout::Chip;
use crate::writer::Target;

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
/// FAR: the failing flash word's index within its bank.
pub const FAR_WORD: u32 = 0x7FFF;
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

// --- the ECC-fault mark ---------------------------------------------------------

/// The RTC backup register holding the mark (register 0 is the request
/// word; the firmware uses no other).
pub const MARK_REGISTER: usize = 1;
/// The mark's upper half; the lower bits name the regions.
pub const MARK_MAGIC: u32 = 0xECC0_0000;
/// Mask of the magic.
pub const MARK_MAGIC_MASK: u32 = 0xFFFF_0000;
/// Mark bit: the board image faulted.
pub const MARK_BOARD: u32 = 1 << 0;
/// Mark bit: slot A faulted.
pub const MARK_SLOT: u32 = 1 << 1;

/// The regions a start does not read.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Skip {
    /// Use the chip's defaults instead of reading the board image.
    pub board_image: bool,
    /// Treat slot A as empty (USB DFU, no timeout).
    pub slot_a: bool,
}

/// The address a bank's fail-address register names, if its double-ECC
/// flag is set.
#[must_use]
pub const fn ecc_address(bank: u8, sr: u32, far: u32) -> Option<u32> {
    if sr & SR_DBECCERR == 0 || bank > 1 {
        return None;
    }
    Some(FLASH_BASE + bank as u32 * BANK_BYTES + (far & FAR_WORD) * WORD)
}

/// The mark after a fault: `old` (the register as found; kept only if it
/// is a mark) with the region of each bank's double-ECC address added.
/// `sr` and `far` are banks 1 and 2. A fault that names no region of the
/// layout (OxiBoot's own code, the parameters) adds nothing: OxiBoot then
/// only resets.
#[must_use]
pub fn fault_mark(old: u32, sr: [u32; 2], far: [u32; 2], chip: &Chip) -> u32 {
    let mut bits = if old & MARK_MAGIC_MASK == MARK_MAGIC {
        old & (MARK_BOARD | MARK_SLOT)
    } else {
        0
    };
    for bank in 0..2u8 {
        let i = usize::from(bank);
        if let Some(a) = ecc_address(bank, sr[i], far[i]) {
            if a >= chip.board_image.origin && a < chip.board_image.end() {
                bits |= MARK_BOARD;
            }
            if a >= chip.slot_a.origin && a < chip.slot_a.end() {
                bits |= MARK_SLOT;
            }
        }
    }
    if bits == 0 { old } else { MARK_MAGIC | bits }
}

/// What a start skips for the mark it found.
#[must_use]
pub const fn skip(mark: u32) -> Skip {
    if mark & MARK_MAGIC_MASK != MARK_MAGIC {
        return Skip {
            board_image: false,
            slot_a: false,
        };
    }
    Skip {
        board_image: mark & MARK_BOARD != 0,
        slot_a: mark & MARK_SLOT != 0,
    }
}

/// The mark after a download to `t` ended well: that region is whole
/// again. The last bit cleared clears the register.
#[must_use]
pub const fn after_download(mark: u32, t: Target) -> u32 {
    if mark & MARK_MAGIC_MASK != MARK_MAGIC {
        return 0;
    }
    let bits = mark
        & (MARK_BOARD | MARK_SLOT)
        & !match t {
            Target::Board => MARK_BOARD,
            Target::Firmware => MARK_SLOT,
            Target::OxiBoot => 0,
        };
    if bits == 0 { 0 } else { MARK_MAGIC | bits }
}

// --- clocks ---------------------------------------------------------------------

/// The core clock OxiBoot runs on: the HSI at its reset frequency, no PLL.
/// USB takes HSI48, trimmed by the CRS from the host's start-of-frame, so
/// no crystal is measured or needed (the board image's crystal is not
/// read on the H7).
pub const SYS_HZ: u32 = 64_000_000;

// --- the hand-over plan ---------------------------------------------------------

use crate::handover::Op;

/// SCB_CCR: the configuration and control register (cache enables).
pub const SCB_CCR: u32 = 0xE000_ED14;
/// CCR: data cache enable.
pub const CCR_DC: u32 = 1 << 16;
/// CCR: instruction cache enable.
pub const CCR_IC: u32 = 1 << 17;
/// ICIALLU: invalidate the whole instruction cache (write any value).
pub const SCB_ICIALLU: u32 = 0xE000_EF50;

const RCC: u32 = 0x5802_4400;
/// RCC_CR: oscillators and PLLs.
pub const RCC_CR: u32 = RCC;
/// RCC_CFGR: the system clock switch.
pub const RCC_CFGR: u32 = RCC + 0x10;
/// RCC_D1CFGR: D1 prescalers.
pub const RCC_D1CFGR: u32 = RCC + 0x18;
/// RCC_D2CFGR: D2 prescalers.
pub const RCC_D2CFGR: u32 = RCC + 0x1C;
/// RCC_D3CFGR: D3 prescalers.
pub const RCC_D3CFGR: u32 = RCC + 0x20;
/// RCC_D2CCIP2R: kernel clock selection, USB among them.
pub const RCC_D2CCIP2R: u32 = RCC + 0x54;
/// RCC_RSR: the reset flags (kept for the firmware).
pub const RCC_RSR: u32 = RCC + 0xD0;
/// RCC_AHB1RSTR.
pub const RCC_AHB1RSTR: u32 = RCC + 0x80;
/// RCC_AHB4RSTR.
pub const RCC_AHB4RSTR: u32 = RCC + 0x88;
/// RCC_APB1HRSTR.
pub const RCC_APB1HRSTR: u32 = RCC + 0x94;
/// RCC_APB4RSTR.
pub const RCC_APB4RSTR: u32 = RCC + 0x9C;
/// RCC_AHB1ENR.
pub const RCC_AHB1ENR: u32 = RCC + 0xD8;
/// RCC_AHB4ENR.
pub const RCC_AHB4ENR: u32 = RCC + 0xE0;
/// RCC_APB1HENR.
pub const RCC_APB1HENR: u32 = RCC + 0xEC;
/// RCC_APB4ENR.
pub const RCC_APB4ENR: u32 = RCC + 0xF4;

/// CR: HSI on.
pub const CR_HSION: u32 = 1 << 0;
/// CR: HSI ready.
pub const CR_HSIRDY: u32 = 1 << 2;
/// CR: CSI on.
pub const CR_CSION: u32 = 1 << 7;
/// CR: CSI ready.
pub const CR_CSIRDY: u32 = 1 << 8;
/// CR: HSI48 on.
pub const CR_HSI48ON: u32 = 1 << 12;
/// CR: HSI48 ready.
pub const CR_HSI48RDY: u32 = 1 << 13;
/// CR: HSE on.
pub const CR_HSEON: u32 = 1 << 16;
/// CR: HSE ready.
pub const CR_HSERDY: u32 = 1 << 17;
/// CR: PLL1, PLL2, PLL3 on (bits 24, 26, 28).
pub const CR_PLLON: u32 = (1 << 24) | (1 << 26) | (1 << 28);
/// CR: PLL1, PLL2, PLL3 ready (bits 25, 27, 29).
pub const CR_PLLRDY: u32 = (1 << 25) | (1 << 27) | (1 << 29);
/// CFGR: the switch's status field (SWS, bits 5:3).
pub const CFGR_SWS: u32 = 0b111 << 3;
/// D2CCIP2R: USBSEL (bits 21:20; 0 at reset: no USB kernel clock).
pub const D2CCIP2R_USBSEL: u32 = 0b11 << 20;

/// What OxiBoot clocks and configures through embassy-stm32: USB OTG FS
/// (AHB1 bit 27), the GPIO ports A..K (AHB4 bits 0..10), the CRS (APB1H
/// bit 1), SYSCFG (APB4 bit 1). Only these are reset and unclocked: a
/// wider pulse would reset what OxiBoot never touched, and the H7's
/// reserved bits are kept at their reset values.
pub const USED: [(u32, u32, u32); 4] = [
    (RCC_AHB1RSTR, RCC_AHB1ENR, 1 << 27),
    (RCC_AHB4RSTR, RCC_AHB4ENR, 0x7FF),
    (RCC_APB1HRSTR, RCC_APB1HENR, 1 << 1),
    (RCC_APB4RSTR, RCC_APB4ENR, 1 << 1),
];

/// PWR_CR1.
pub const PWR_CR1: u32 = 0x5802_4800;
/// PWR_CR1: backup domain write access (set to write the request word).
pub const PWR_DBP: u32 = 1 << 8;

const fn set(addr: u32, bits: u32) -> Op {
    Op::Modify {
        addr,
        clear: 0,
        set: bits,
    }
}

const fn clear(addr: u32, bits: u32) -> Op {
    Op::Modify {
        addr,
        clear: bits,
        set: 0,
    }
}

const fn write(addr: u32, value: u32) -> Op {
    Op::Write { addr, value }
}

const fn wait(addr: u32, mask: u32, want: u32) -> Op {
    Op::Wait { addr, mask, want }
}

/// The H7 plan, in order.
///
/// 1. Caches: both enables cleared, then the instruction cache
///    invalidated. OxiBoot never turns the data cache on, so there is no
///    dirty line to clean first; clearing it is a guard.
/// 2. The peripherals of [`USED`] pulsed through their reset lines, then
///    their clocks gated. The backup domain (the request word, the mark)
///    and IWDG1 are on none of these lines.
/// 3. Backup-domain write access off again.
/// 4. The core on the HSI: HSI on and ready, then selected; the
///    prescalers to /1; the USB kernel clock deselected; then HSI48, CSI,
///    the crystal and the PLLs off and stopped (OxiBoot starts only
///    HSI48; the rest is a guard).
/// 5. Flash: the reset latency, every flag cleared, both banks back to
///    x64 parallelism and locked.
///
/// Kept on purpose (book, "Hand-over contract"): the supply setting in
/// PWR_CR3 (written once per power-up, the same LDO setting the firmware
/// writes), the USB voltage detector, the voltage scale (scale 3, its
/// reset value), the RTC's bus clock.
pub const PLAN: &[Op] = &[
    clear(SCB_CCR, CCR_IC | CCR_DC),
    write(SCB_ICIALLU, 0),
    set(USED[0].0, USED[0].2),
    clear(USED[0].0, USED[0].2),
    set(USED[1].0, USED[1].2),
    clear(USED[1].0, USED[1].2),
    set(USED[2].0, USED[2].2),
    clear(USED[2].0, USED[2].2),
    set(USED[3].0, USED[3].2),
    clear(USED[3].0, USED[3].2),
    clear(USED[0].1, USED[0].2),
    clear(USED[1].1, USED[1].2),
    clear(USED[2].1, USED[2].2),
    clear(USED[3].1, USED[3].2),
    clear(PWR_CR1, PWR_DBP),
    set(RCC_CR, CR_HSION),
    wait(RCC_CR, CR_HSIRDY, CR_HSIRDY),
    write(RCC_CFGR, 0),
    wait(RCC_CFGR, CFGR_SWS, 0),
    write(RCC_D1CFGR, 0),
    write(RCC_D2CFGR, 0),
    write(RCC_D3CFGR, 0),
    clear(RCC_D2CCIP2R, D2CCIP2R_USBSEL),
    clear(RCC_CR, CR_HSI48ON | CR_CSION | CR_HSEON | CR_PLLON),
    wait(RCC_CR, CR_HSI48RDY | CR_CSIRDY | CR_HSERDY | CR_PLLRDY, 0),
    write(FLASH_ACR, ACR_RESET),
    write(bank_reg(0, CCR), CCR_ALL),
    write(bank_reg(1, CCR), CCR_ALL),
    Op::Modify {
        addr: bank_reg(0, CR),
        clear: !CR_LOCK,
        set: 0b11 << 4,
    },
    Op::Modify {
        addr: bank_reg(1, CR),
        clear: !CR_LOCK,
        set: 0b11 << 4,
    },
    set(bank_reg(0, CR), CR_LOCK),
    set(bank_reg(1, CR), CR_LOCK),
];

#[cfg(test)]
mod tests;
