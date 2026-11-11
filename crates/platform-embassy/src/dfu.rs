// SPDX-License-Identifier: GPL-3.0-or-later
//! Reboot into the STM32 system bootloader (USB DFU) without the BOOT
//! button, so a new firmware or board image can be flashed from the host.
//!
//! A magic word in RAM that survives a reset (not zeroed by the runtime) is
//! set and the MCU resets; first thing at boot, [`check`] finds the word and
//! jumps to the bootloader in system memory.

use core::ptr::{addr_of_mut, read_volatile, write_volatile};

/// "DFU!" in ASCII.
const MAGIC: u32 = 0x4446_5521;
/// System memory (bootloader) of the STM32F405.
const SYSTEM_MEMORY: u32 = 0x1FFF_0000;

#[unsafe(link_section = ".uninit.dfu")]
static mut REQUEST: u32 = 0;

/// Requests the bootloader and resets; does not return.
pub fn reboot_to_bootloader() -> ! {
    // SAFETY: a single aligned word written before reset; nothing else
    // touches it concurrently (interrupts are about to stop anyway).
    unsafe { write_volatile(addr_of_mut!(REQUEST), MAGIC) };
    cortex_m::peripheral::SCB::sys_reset()
}

/// Call first in `main`: jumps to the bootloader if it was requested.
pub fn check() {
    // SAFETY: see `reboot_to_bootloader`; read once at boot.
    let requested = unsafe { read_volatile(addr_of_mut!(REQUEST)) } == MAGIC;
    if !requested {
        return;
    }
    // SAFETY: clear the request so the next reset boots the firmware.
    unsafe { write_volatile(addr_of_mut!(REQUEST), 0) };
    // SAFETY: the system memory starts with the bootloader's vector table
    // (initial stack pointer, reset handler); this is the documented way
    // to enter it with all peripherals still at their reset state.
    unsafe { cortex_m::asm::bootload(SYSTEM_MEMORY as *const u32) }
}
