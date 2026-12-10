// SPDX-License-Identifier: BSD-3-Clause
//! Resets by command on the STM32 families: the reboot into the firmware,
//! the bootloader or the ROM loader, and the USB detach of the replug
//! test. Moved here from `commands.rs` unchanged (ADR-0059 K2); the K3
//! family's answer is `targets/k3/reset.rs`.

use embassy_stm32::pac;

use crate::boot::Starter;
use crate::layout;
use crate::shared::{TO_BOOTLOADER, TO_ROM_LOADER};

/// The firmware restarts its own core: reboot commands are carried out.
pub(crate) const RESET_BY_COMMAND: bool = true;

/// Carries out an accepted reboot ([`WANT_DFU`], else a plain one).
/// Under OxiBoot it writes the request word first (`STAY` to stay on USB,
/// `BOOT` so a plain reboot starts the firmware without OxiBoot's USB
/// wait); under an interim bootloader its stay value; on a board without a
/// layout the ROM loader is the bootloader.
pub(crate) fn reboot(dfu: u8) -> ! {
    use platform_embassy::boot_request;
    match (dfu, layout::STARTER) {
        (TO_ROM_LOADER, _) | (TO_BOOTLOADER, Starter::Direct) => {
            platform_embassy::dfu::reboot_to_rom_loader()
        }
        (TO_BOOTLOADER, _) => boot_request::reset_with(layout::STAY_WORD),
        (_, Starter::OxiBoot) => boot_request::reset_with(oxi_board::boot_request::BOOT),
        _ => cortex_m::peripheral::SCB::sys_reset(),
    }
}

/// Detaches from the USB bus (`false`) or attaches again (`true`): the
/// replug test's cable pull.
pub(crate) fn usb_attach(on: bool) {
    pac::USB_OTG_FS.dctl().modify(|w| w.set_sdis(!on));
}
