// SPDX-License-Identifier: BSD-3-Clause
//! Crazyflie links (ADR-0024): the syslink framing between the STM32 and
//! the nRF51, and the CRTP packets it carries.
//!
//! - [`syslink`]: frames `BC CF type len data ck_a ck_b` on the 1 Mbaud
//!   UART between the two MCUs; a byte-at-a-time [`syslink::Parser`] that
//!   survives garbage, split reads and bad checksums, and an encoder.
//! - [`crtp`]: the CRTP packet (one header byte, port and channel, up to
//!   30 data bytes) that a `RADIO_RAW` syslink frame carries, whether the
//!   peer is a Crazyradio or BLE.
//! - [`commander`]: the stock commander setpoint (roll, pitch, yaw rate,
//!   thrust) and the generic "stop" setpoint, decoded into a neutral
//!   struct; the mapping to RC-style sticks is the platform's.
//! - [`pm`]: the nRF51's battery and RSSI reports.
//! - [`link`]: the STM32's side of the syslink conversation (flow
//!   control, reports, one downlink packet per uplink packet, link alive)
//!   as a pure state machine.
//! - [`tunnel`]: MAVLink 2 as a byte stream in 18-byte CRTP pieces.
//!
//! Nothing here touches hardware, reads a clock or allocates; every input
//! is untrusted and no function panics.
//!
//! Written from Bitcraze's public protocol documentation and behaviour
//! facts noted under the clean-room policy (`docs/temiz-oda-politikasi.md`,
//! 2026-11-18); no code was copied.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

pub mod commander;
pub mod crtp;
pub mod link;
pub mod pm;
pub mod syslink;
pub mod tunnel;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_link;

pub use commander::{Message, Setpoint};
pub use crtp::Packet as CrtpPacket;
pub use syslink::{Frame, Parser};
