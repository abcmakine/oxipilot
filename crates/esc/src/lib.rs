// SPDX-License-Identifier: BSD-3-Clause
//! ESC link over the motor signal wire (ADR-0018), read-only (roadmap E14).
//!
//! The BLHeli family of ESC bootloaders (BLHeli_S and Bluejay on SiLabs
//! EFM8, BLHeli on Atmel, AM32 and BLHeli_32 on ARM) speaks a small
//! command protocol over the motor signal wire: a half-duplex one-wire
//! UART at 19200 baud, 8N1, idle high. This crate holds everything about
//! that protocol that does not touch hardware:
//!
//! - [`crc`]: CRC-16/ARC, as the bootloaders use it;
//! - [`frame`]: the requests the client may send (connect, set address,
//!   read, keep-alive, run) and the parsing of their replies. **Erase and
//!   write requests do not exist here**: this crate cannot encode them;
//! - [`ident`]: device class from the signature, where the settings block
//!   is, and what the block says (family, version, layout, MCU, name), with
//!   a one-line text;
//! - [`client`]: a sans-I/O state machine that runs one ESC's session
//!   (connect, read the settings block, RUN) with timeouts and bounded
//!   retries. It is given received bytes and the time in microseconds and
//!   yields frames to send; it never reads a clock and never blocks;
//! - [`sim`]: a simulated bootloader for tests, driven byte by byte with
//!   simulated time.
//!
//! Written from protocol behaviour noted under the clean-room policy
//! (`docs/temiz-oda-politikasi.md`, 2026-11-17 "ESC passthrough
//! research"); no code was copied.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod client;
pub mod crc;
pub mod frame;
pub mod ident;
pub mod sim;

#[cfg(test)]
mod tests;

pub use client::{Client, Step};
pub use ident::{Identity, Outcome};
