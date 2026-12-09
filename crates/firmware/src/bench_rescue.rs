// SPDX-License-Identifier: BSD-3-Clause
//! Bench build only (feature `bench-rescue`, never in a flight image): a
//! firmware that fails on a board under its shipped bootloader goes back to
//! that bootloader by itself, so the next image can be loaded without
//! unplugging the board.
//!
//! That bootloader stays on USB only after a power-up or when the hold
//! word asks it to; after a fault loop or a watchdog reset it starts the
//! firmware again at once, and a firmware that never reaches USB leaves the
//! board out of reach (the Cube Orange+, 2026-12-09). So, with this
//! feature, a HardFault, a panic, and a boot that finds the last run ended
//! by a watchdog all write the hold word (`[boot.interim] stay_value`) and
//! reset. Off, the binary is the one without it.

use cortex_m_rt::{ExceptionFrame, exception};
use embassy_stm32::pac;

/// Resets into the board's bootloader, which then stays on USB.
pub fn to_bootloader() -> ! {
    platform_embassy::boot_request::reset_with(crate::layout::STAY_WORD)
}

/// First thing in `main`: the last run ended by a watchdog (independent or
/// window): back to the bootloader. Clears the reset flags, so a deliberate
/// restart from the bootloader starts the firmware normally.
pub fn early() {
    let rsr = pac::RCC.rsr().read();
    let watchdog = rsr.iwdg1rstf() || rsr.wwdg1rstf();
    pac::RCC.rsr().modify(|w| w.set_rmvf(true));
    if watchdog {
        to_bootloader();
    }
}

// SAFETY: the handler only resets (through the bootloader's hold word); it
// reads no state the fault may have broken. `cortex-m-rt` requires the
// `unsafe fn` form for this exception.
#[exception]
unsafe fn HardFault(_ef: &ExceptionFrame) -> ! {
    to_bootloader()
}
