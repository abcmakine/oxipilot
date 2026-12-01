// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot's binary: the chip-family part (`f4`, `stm32h7`, `esp32`) on the MCU,
//! nothing on the host (the logic is the library, tested there).
#![cfg_attr(target_os = "none", no_std, no_main)]

#[cfg(all(target_os = "none", target_arch = "arm"))]
mod arm;
#[cfg(all(target_os = "none", oxi_family = "esp32"))]
mod esp32;
#[cfg(all(target_os = "none", oxi_family = "esp32"))]
mod esp32_flash;
#[cfg(all(target_os = "none", oxi_family = "stm32f4"))]
mod f4;
#[cfg(all(target_os = "none", oxi_family = "stm32h7"))]
mod stm32h7;
#[cfg(all(target_os = "none", oxi_family = "stm32h7"))]
mod stm32h7_flash;
#[cfg(all(target_os = "none", oxi_family = "stm32h7"))]
mod stm32h7_time;
#[cfg(all(target_os = "none", oxi_family = "stm32h7"))]
mod stm32h7_usb;

#[cfg(not(target_os = "none"))]
fn main() {}
