// SPDX-License-Identifier: BSD-3-Clause
//! What the vehicle says about itself: status text, component metadata,
//! autopilot version and capabilities.

use crate::{Message, R, W};

/// A fixed 50-byte, NUL-padded text (`char[50]`, STATUSTEXT).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Text50(pub [u8; 50]);

impl Default for Text50 {
    fn default() -> Self {
        Self([0; 50])
    }
}

impl Text50 {
    /// From ASCII text; longer text is cut at 50 bytes.
    #[must_use]
    pub fn from_text(text: &str) -> Self {
        let mut b = [0u8; 50];
        for (d, s) in b.iter_mut().zip(text.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The text without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(50);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    const fn to_le_bytes(self) -> [u8; 50] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 50]) -> Self {
        Self(b)
    }
}

msg!(
    /// STATUSTEXT (#253): human-readable message to the ground station
    /// (extensions omitted).
    StatusText, id = 253, crc = 83, len = 51, {
        /// `MAV_SEVERITY` ([`severity`]).
        severity: u8,
        /// Text.
        text: Text50,
    }
);

/// A fixed 100-byte, NUL-padded text (`char[100]`, a URI).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Text100(pub [u8; 100]);

impl Default for Text100 {
    fn default() -> Self {
        Self([0; 100])
    }
}

impl Text100 {
    /// From ASCII text; longer text is cut at 100 bytes.
    #[must_use]
    pub fn from_text(text: &str) -> Self {
        let mut b = [0u8; 100];
        for (d, s) in b.iter_mut().zip(text.bytes()) {
            *d = s;
        }
        Self(b)
    }

    /// The text without padding; `None` if not UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        let end = self.0.iter().position(|&c| c == 0).unwrap_or(100);
        core::str::from_utf8(&self.0[..end]).ok()
    }

    const fn to_le_bytes(self) -> [u8; 100] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 100]) -> Self {
        Self(b)
    }
}

msg!(
    /// COMPONENT_METADATA (#397): where the component's general metadata
    /// file is and its CRC-32 (ADR-0043 6.2, ADR-0048 AO1); sent when
    /// `MAV_CMD_REQUEST_MESSAGE` asks for it.
    ComponentMetadata, id = 397, crc = 182, len = 108, {
        /// Time since boot, ms.
        time_boot_ms: u32,
        /// CRC-32 of the general metadata file.
        file_crc: u32,
        /// The general metadata file's URI.
        uri: Text100,
    }
);

/// A fixed 8-byte field (`uint8_t[8]`, the custom version hashes).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Bytes8(pub [u8; 8]);

impl Bytes8 {
    const fn to_le_bytes(self) -> [u8; 8] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 8]) -> Self {
        Self(b)
    }
}

/// A fixed 18-byte field (`uint8_t[18]`, `AUTOPILOT_VERSION.uid2`).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Bytes18(pub [u8; 18]);

impl Bytes18 {
    const fn to_le_bytes(self) -> [u8; 18] {
        self.0
    }
    const fn from_le_bytes(b: [u8; 18]) -> Self {
        Self(b)
    }
}

msg!(
    /// AUTOPILOT_VERSION (#148): the firmware's version, build hash,
    /// capabilities and the board's unique id; sent on
    /// `MAV_CMD_REQUEST_MESSAGE` (param1 148) and
    /// `MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES`.
    AutopilotVersion, id = 148, crc = 178, len = 78, {
        /// `MAV_PROTOCOL_CAPABILITY` bits ([`capability`]).
        capabilities: u64,
        /// The board's unique id (0: unknown).
        uid: u64,
        /// Firmware version ([`sw_version`]).
        flight_sw_version: u32,
        /// Middleware version (0: none).
        middleware_sw_version: u32,
        /// Operating system version (0: none).
        os_sw_version: u32,
        /// Hardware version (0: not given).
        board_version: u32,
        /// USB vendor id (0: not given).
        vendor_id: u16,
        /// USB product id (0: not given).
        product_id: u16,
        /// The firmware's build hash: the first 8 characters of the git
        /// commit, as ASCII.
        flight_custom_version: Bytes8,
        /// Middleware build hash.
        middleware_custom_version: Bytes8,
        /// Operating system build hash.
        os_custom_version: Bytes8,
        /// The full unique id, zero-padded (extension).
        uid2: Bytes18,
    }
);

/// `FIRMWARE_VERSION_TYPE` values.
pub mod version_type {
    /// Development build.
    pub const DEV: u8 = 0;
    /// Official release.
    pub const OFFICIAL: u8 = 255;
}

/// The standard `flight_sw_version` encoding:
/// `major << 24 | minor << 16 | patch << 8 | FIRMWARE_VERSION_TYPE`.
#[must_use]
pub const fn sw_version(major: u8, minor: u8, patch: u8, kind: u8) -> u32 {
    (major as u32) << 24 | (minor as u32) << 16 | (patch as u32) << 8 | kind as u32
}

/// `MAV_PROTOCOL_CAPABILITY` bits.
pub mod capability {
    /// Parameters as float (`PARAM_VALUE`'s `REAL32`).
    pub const PARAM_FLOAT: u64 = 2;
    /// The mission protocol with `MISSION_ITEM_INT` (ADR-0057 NP1).
    pub const MISSION_INT: u64 = 4;
    /// Fence plans over the mission protocol (`MAV_MISSION_TYPE_FENCE`).
    pub const MISSION_FENCE: u64 = 16384;
    /// Rally plans over the mission protocol (`MAV_MISSION_TYPE_RALLY`).
    pub const MISSION_RALLY: u64 = 32768;
    /// Integer parameters C-cast into the float field.
    pub const PARAM_ENCODE_C_CAST: u64 = 4096;
    /// MAVLink 2.
    pub const MAVLINK2: u64 = 8192;
}
