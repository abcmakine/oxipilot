// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot's logic (ADR-0042): everything that decides or sequences, as
//! plain `no_std` code tested on the host. The chip-family binary
//! (`src/main.rs`, `src/f4.rs`, `src/esp32.rs`) only reads pins and registers, drives the
//! flash and USB, and calls into this library.
//!
//! - [`decide`]: the boot decision table (request word, button, VBUS,
//!   firmware valid) and the trial mark.
//! - [`bootdata`]: the board-image reader, with the chip's defaults when
//!   no image is present.
//! - [`check`]: what makes an image acceptable (header, identity, vectors)
//!   at boot and before a download erases anything.
//! - [`writer`]: the write path behind every transport (DFU today): one
//!   region per target, identity before any erase, the first word last.
//! - [`clock`]: the crystal estimate and the PLL for USB.
//! - [`ident`]: the identity string the host reads before a download.
//! - [`handover`]: the state the firmware starts in, as an ordered plan.
//! - [`esp`]: the ESP32 family's payload check and load plan (segments
//!   copied to RAM, flash pages mapped through the cache).
//! - [`esp_flash`]: the ESP32's SPI flash set-up rules (dummy cycles,
//!   drive, the flash chips' quad-enable bits).
//! - [`h7_flash`]: the STM32H7 family's flash rules (sector names,
//!   flash words, the status rule, the IWDG1 option).
//! - [`h7_mark`]: the H7's ECC-fault mark (a damaged region skipped at
//!   the next start).
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod bootdata;
pub mod check;
pub mod clock;
pub mod decide;
// Only where it runs (and in the tests): the STM32 binaries stay byte for
// byte as they were.
#[cfg(any(test, oxi_family = "esp32"))]
pub mod esp;
#[cfg(any(test, oxi_family = "esp32"))]
pub mod esp_flash;
// The H7 family's rules (ADR-0042 "H7 family"), likewise only where they run.
#[cfg(any(test, oxi_family = "stm32h7"))]
pub mod h7_flash;
#[cfg(any(test, oxi_family = "stm32h7"))]
pub mod h7_mark;
pub mod handover;
pub mod ident;
pub mod layout;
pub mod writer;

/// The chip this build is for (generated from its MCU table by build.rs).
pub mod chip {
    include!(concat!(env!("OUT_DIR"), "/chip.rs"));
}
