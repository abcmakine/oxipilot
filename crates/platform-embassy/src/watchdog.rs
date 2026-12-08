// SPDX-License-Identifier: BSD-3-Clause
//! STM32F4 independent watchdog (IWDG) and reset flags (RCC_CSR).
//!
//! The IWDG runs from the internal LSI oscillator (32 kHz nominal, 17-47 kHz
//! over temperature and parts), so the timeout is approximate: 50 ms nominal
//! is 34-94 ms in practice, far above the 1-2 ms between control steps.
//! A system reset stops it, so the DFU reboot path is unaffected.

use core::ptr::{read_volatile, write_volatile};
use oxi_hal::watchdog::{ResetCause, Watchdog};

const IWDG: usize = crate::family::IWDG_BASE;
const IWDG_KR: *mut u32 = IWDG as *mut u32;
const IWDG_PR: *mut u32 = (IWDG + 0x04) as *mut u32;
const IWDG_RLR: *mut u32 = (IWDG + 0x08) as *mut u32;
const IWDG_SR: *const u32 = (IWDG + 0x0C) as *const u32;
const KEY_START: u32 = 0xCCCC;
const KEY_UNLOCK: u32 = 0x5555;
const KEY_FEED: u32 = 0xAAAA;

// The reset status register and its flags (the MCU table's `[reset]`;
// RCC_CSR on the F4, RCC_RSR on the H7).
const RCC_CSR: *mut u32 = crate::family::RESET_REGISTER as *mut u32;
const CSR_RMVF: u32 = crate::family::RESET_CLEAR;
const CSR_BORRSTF: u32 = crate::family::RESET_BROWNOUT;
const CSR_PINRSTF: u32 = crate::family::RESET_PIN;
const CSR_PORRSTF: u32 = crate::family::RESET_POWER_ON;
const CSR_SFTRSTF: u32 = crate::family::RESET_SOFTWARE;
const CSR_IWDGRSTF: u32 = crate::family::RESET_WATCHDOG;
const CSR_WWDGRSTF: u32 = crate::family::RESET_WINDOW_WATCHDOG;
const CSR_LPWRRSTF: u32 = crate::family::RESET_LOW_POWER;

/// Nominal timeout, ms (LSI / 32 = 1 kHz tick).
pub const TIMEOUT_MS: u32 = 50;

/// Reads why the MCU started and clears the flags, so the next reset
/// reports only itself. Call once, early in boot.
pub fn take_reset_cause() -> ResetCause {
    // SAFETY: RCC_CSR is a documented register; read once, then RMVF set
    // (write-1-to-clear the flags) before anything else uses RCC_CSR.
    let csr = unsafe { read_volatile(RCC_CSR) };
    unsafe { write_volatile(RCC_CSR, csr | CSR_RMVF) };
    decode(csr)
}

/// Flag priority: a watchdog reset also sets PINRSTF (the reset drives the
/// pin), and a power-on also sets BORRSTF, so the specific flags win.
const fn decode(csr: u32) -> ResetCause {
    if csr & (CSR_IWDGRSTF | CSR_WWDGRSTF) != 0 {
        ResetCause::Watchdog
    } else if csr & CSR_PORRSTF != 0 {
        ResetCause::PowerOn
    } else if csr & CSR_BORRSTF != 0 {
        ResetCause::Brownout
    } else if csr & CSR_SFTRSTF != 0 {
        ResetCause::Software
    } else if csr & CSR_LPWRRSTF != 0 {
        ResetCause::Unknown
    } else if csr & CSR_PINRSTF != 0 {
        ResetCause::Pin
    } else {
        ResetCause::Unknown
    }
}

/// The started IWDG. Only one exists (the hardware has one); the firmware
/// keeps it with the control loop state.
pub struct Iwdg(());

/// The control loop's watchdog on this family (`Ctrl::wdg`).
pub type Loop = Iwdg;

impl Iwdg {
    /// Starts the watchdog with [`TIMEOUT_MS`]. Irreversible until reset.
    #[must_use]
    pub fn start() -> Self {
        // SAFETY: the documented IWDG sequence: start (also enables LSI),
        // unlock PR/RLR, set prescaler /32 (PR=3) and reload, wait for the
        // update flags to clear, then feed.
        unsafe {
            write_volatile(IWDG_KR, KEY_START);
            write_volatile(IWDG_KR, KEY_UNLOCK);
            write_volatile(IWDG_PR, 3);
            write_volatile(IWDG_RLR, TIMEOUT_MS);
            while read_volatile(IWDG_SR) & 0b11 != 0 {}
            write_volatile(IWDG_KR, KEY_FEED);
        }
        Self(())
    }
}

impl Watchdog for Iwdg {
    fn feed(&mut self) {
        // SAFETY: writing the feed key has no other effect.
        unsafe { write_volatile(IWDG_KR, KEY_FEED) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_watchdog_reset_is_not_mistaken_for_the_pin() {
        assert_eq!(decode(CSR_IWDGRSTF | CSR_PINRSTF), ResetCause::Watchdog);
    }

    #[test]
    fn power_on_wins_over_its_brownout_flag() {
        assert_eq!(
            decode(CSR_PORRSTF | CSR_BORRSTF | CSR_PINRSTF),
            ResetCause::PowerOn
        );
        assert_eq!(decode(CSR_BORRSTF | CSR_PINRSTF), ResetCause::Brownout);
        assert_eq!(decode(CSR_SFTRSTF | CSR_PINRSTF), ResetCause::Software);
        assert_eq!(decode(0), ResetCause::Unknown);
    }
}
