// SPDX-License-Identifier: BSD-3-Clause
//! The request word to the bootloader (ADR-0042 part 3, DL132): RTC
//! backup register 0, which keeps its value across a system reset.
//!
//! The firmware writes it and resets to ask OxiBoot (or, on a board still
//! under its shipped bootloader, that bootloader) for something: stay on
//! USB, start the firmware at once, start nothing. OxiBoot writes a trial
//! mark before each start; the firmware clears it once it runs
//! ([`confirm`]), so OxiBoot's "three unconfirmed starts" rule only trips
//! on a firmware that keeps failing before it gets there. The values are
//! `oxi_board::boot_request`'s.
//!
//! The backup domain is not reset here: the clock setup keeps embassy's
//! default low-speed configuration, the same as OxiBoot's, so neither
//! resets the domain at start and the word survives.

use embassy_stm32::pac;
use oxi_board::boot_request::Request;

/// Opens the backup domain for writing (PWR's DBP bit; on the F4 the PWR
/// clock first, on the H7 the RTC's APB clock).
fn unlock() {
    #[cfg(feature = "stm32f4")]
    {
        pac::RCC.apb1enr().modify(|w| w.set_pwren(true));
        pac::PWR.cr1().modify(|w| w.set_dbp(true));
    }
    #[cfg(feature = "stm32h7")]
    {
        pac::PWR.cr1().modify(|w| w.set_dbp(true));
        pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
    }
    // The write takes effect a few APB cycles later; read it back.
    let _ = pac::PWR.cr1().read();
}

/// The word as it is now.
#[must_use]
pub fn read() -> u32 {
    #[cfg(feature = "stm32h7")]
    pac::RCC.apb4enr().modify(|w| w.set_rtcapben(true));
    pac::RTC.bkpr(0).read().bkp()
}

/// Writes the word.
pub fn write(word: u32) {
    unlock();
    pac::RTC.bkpr(0).write(|w| w.set_bkp(word));
}

/// Writes `word` and resets; does not return.
pub fn reset_with(word: u32) -> ! {
    write(word);
    cortex_m::peripheral::SCB::sys_reset()
}

/// The firmware runs: a trial mark OxiBoot left is cleared (the word
/// becomes 0, "nothing pending"). Any other word is left as it is. Whether
/// there was a mark to clear.
pub fn confirm() -> bool {
    if matches!(Request::decode(read()), Request::Trial(_)) {
        write(0);
        true
    } else {
        false
    }
}
