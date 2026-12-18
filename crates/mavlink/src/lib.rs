// SPDX-License-Identifier: BSD-3-Clause
//! MAVLink 2 (plan §5.7: the primary protocol; compatibility with the
//! QGroundControl, Mission Planner and MAVSDK ecosystem).
//!
//! Written from the specification (mavlink.io "Packet Serialization" and the
//! `common.xml` message definitions, MIT); no generated code and no other
//! autopilot's MAVLink layer was used. Only the messages Oxipilot needs are
//! present.
//!
//! # Frame (v2, unsigned)
//!
//! ```text
//! 0xFD | len | incompat | compat | seq | sysid | compid | msgid (3, LE) | payload | CRC (2, LE)
//! ```
//!
//! CRC: CRC-16/MCRF4XX (X.25), from `len` to the end of the payload, followed
//! by the message's `CRC_EXTRA` byte. The trailing zero bytes of the payload
//! are truncated (at least 1 byte is left); the receiver fills the missing
//! bytes with zeros.
//!
//! The `CRC_EXTRA` values were not written from memory: they are computed from
//! the field definitions with the algorithm in the specification, and their
//! equality with the constants is tested ([`crc_extra`]).
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

/// The MAVLink 2 start byte.
pub const STX_V2: u8 = 0xFD;
/// The MAVLink 1 start byte (read only by [`TrafficParser`]).
pub const STX_V1: u8 = 0xFE;
/// MAVLink 1 header length (STX included): STX, len, seq, sysid, compid, msgid.
const HEADER_LEN_V1: usize = 6;
/// Header length (STX included).
pub const HEADER_LEN: usize = 10;
/// The largest frame (unsigned): header + 255 payload + CRC.
pub const MAX_FRAME_LEN: usize = HEADER_LEN + 255 + 2;
/// The signature flag (`incompat_flags`); signed frames carry 13 more bytes.
pub const INCOMPAT_SIGNED: u8 = 0x01;

mod crc;
pub use crc::{crc, crc_accumulate, crc_extra};
mod encode;
pub use encode::{Endpoint, Message, encode};
mod parser;
pub use parser::{Frame, Parser, TrafficParser, known_crc_extra};
#[macro_use]
mod wire;
pub(crate) use wire::{R, W};
mod messages;
pub use messages::*;
mod enums;
pub use enums::{
    cmd, custom_mode, frame, mission_result, mission_type, mode_flag, param_type, result, severity,
    state,
};

/// The guided commands (ADR-0057 NP4): `DO_REPOSITION`, `DO_CHANGE_ALTITUDE`.
pub mod guided;
pub mod hil;
pub use hil::{
    Controls16, HIL_CONTROLS, HilActuatorControls, HilGps, HilSensor, hil_sensor_updated,
};
pub mod logging;
#[cfg(feature = "nn")]
pub mod nn;
#[cfg(feature = "nn")]
pub use nn::{OxiNnResult, OxiNnSnapshot};
mod traffic;
pub use traffic::{
    AdsbVehicle, Callsign, Heard, MAV_TYPE_ADSB, PRESENCE_TIMEOUT_MS, Presence, Receiver,
    adsb_flags,
};

#[cfg(test)]
mod tests;
