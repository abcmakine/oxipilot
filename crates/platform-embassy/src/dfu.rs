// SPDX-License-Identifier: BSD-3-Clause
//! Reboot into the chip's ROM loader (the STM32 system bootloader, USB
//! DFU) without the BOOT button.
//!
//! Since OxiBoot (ADR-0042 OB3) this is not the way to a new firmware: a
//! reboot to the bootloader writes the request word
//! ([`crate::boot_request`]) and OxiBoot stays on USB. The ROM loader can
//! erase and overwrite OxiBoot itself, so the firmware enters it only on
//! an explicit second command (`main.rs`: `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`
//! param 1 = 3 with param 2 = the ROM loader value), for OxiBoot's first
//! install or a recovery; on a board not on a layout (no OxiBoot), the one
//! reboot-to-bootloader command still comes here.
//!
//! A magic word in RAM that survives a reset (not zeroed by the runtime) is
//! set and the MCU resets; first thing at boot, [`check`] finds the word and
//! jumps to the bootloader in system memory.
//!
//! Where that memory starts is the MCU table's `[rom_loader] address`
//! (`mcu/<chip>.toml`); the firmware's `build.rs` writes it into its
//! generated `layout.rs` and passes it to [`check`]. No address is held
//! here: one platform build serves every chip of a family.

use core::ptr::{addr_of_mut, read_volatile, write_volatile};

/// "DFU!" in ASCII.
const MAGIC: u32 = 0x4446_5521;

#[unsafe(link_section = ".uninit.dfu")]
static mut REQUEST: u32 = 0;

/// Requests the bootloader and resets; does not return.
pub fn reboot_to_rom_loader() -> ! {
    // SAFETY: a single aligned word written before reset; nothing else
    // touches it concurrently (interrupts are about to stop anyway).
    unsafe { write_volatile(addr_of_mut!(REQUEST), MAGIC) };
    cortex_m::peripheral::SCB::sys_reset()
}

/// Call first in `main`: jumps to the ROM loader if it was requested.
///
/// `system_memory` is the start of the chip's system memory, the MCU
/// table's `[rom_loader] address`; `None` (a table without a ROM loader)
/// clears a request and boots the firmware as after a plain reset.
pub fn check(system_memory: Option<u32>) {
    // SAFETY: see `reboot_to_rom_loader`; read once at boot.
    let requested = unsafe { read_volatile(addr_of_mut!(REQUEST)) } == MAGIC;
    if !requested {
        return;
    }
    // SAFETY: clear the request so the next reset boots the firmware.
    unsafe { write_volatile(addr_of_mut!(REQUEST), 0) };
    let Some(system_memory) = system_memory else {
        return;
    };
    // SAFETY: the system memory starts with the bootloader's vector table
    // (initial stack pointer, reset handler); this is the documented way
    // to enter it with all peripherals still at their reset state. The
    // address is the MCU table's, checked there to lie outside the main
    // flash (`oxi_board::mcu::check_table`).
    unsafe { cortex_m::asm::bootload(system_memory as *const u32) }
}
