// SPDX-License-Identifier: BSD-3-Clause
//! The project's two USB identities (ADR-0042 Decision 3): one vendor and
//! product id pair for OxiBoot, one for the firmware, the same on every
//! board, so the host tool finds every board by two pairs.
//!
//! **Not yet assigned by a registry.** The owner applies for them (an open
//! registry that gives product ids to open projects); until then both pairs
//! are placeholders with [`UsbId::assigned`] `false`, and nothing uses them
//! on a device. A device must not enumerate with an unassigned pair.
//! Moving to the assigned ids changes these two constants and the host
//! tool's match list, nothing else.

/// A USB vendor and product id pair.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct UsbId {
    /// Vendor id.
    pub vid: u16,
    /// Product id.
    pub pid: u16,
    /// `false`: a placeholder, not an id a registry gave the project.
    pub assigned: bool,
}

/// OxiBoot's pair (DFU). Placeholder: not yet assigned by a registry.
pub const OXIBOOT: UsbId = UsbId {
    vid: 0x0000,
    pid: 0x0000,
    assigned: false,
};

/// The firmware's pair (CDC, MAVLink). Placeholder: not yet assigned by a
/// registry.
pub const FIRMWARE: UsbId = UsbId {
    vid: 0x0000,
    pid: 0x0001,
    assigned: false,
};

// Both pairs say they are placeholders, and they differ (checked at build).
const _: () = assert!(!OXIBOOT.assigned && !FIRMWARE.assigned);
const _: () = assert!(OXIBOOT.pid != FIRMWARE.pid || OXIBOOT.vid != FIRMWARE.vid);
