// SPDX-License-Identifier: BSD-3-Clause
//! The STM32H7 hand-over plan (ADR-0042, "H7 family"), run between the
//! core's [`QUIET`](super::QUIET) and [`CLEAR`](super::CLEAR): caches off,
//! the peripherals OxiBoot used reset and unclocked, the clock tree back
//! on the HSI with HSI48 off, the flash controller locked at its reset
//! latency.
//!
//! **Source:** register offsets and bit positions from stm32-metapac
//! 21.0.0 (`rcc_h7rm0433`, `pwr_h7rm0433`, `flash_h7`); the reset values
//! as RM0433 describes them from the author's reading, not yet compared
//! with the document.

use super::Op;
use crate::h7_flash::{ACR_RESET, CCR, CCR_ALL, CR, CR_LOCK, FLASH_ACR, bank_reg};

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
