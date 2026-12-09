// SPDX-License-Identifier: BSD-3-Clause
//! The chip's unique id on the K3 family (ADR-0059): the SoC exposes no die
//! id to the R5F; the per-device value is the factory MAC address in eFuse
//! (embassy-k3 `uid`). The 12 bytes are that MAC, then the part's JTAG id
//! (family, variant, revision; little-endian), then two zero bytes.

/// The 12 bytes of the device id.
#[must_use]
pub fn uid() -> [u8; 12] {
    let mut id = [0u8; 12];
    id[..6].copy_from_slice(&embassy_k3::uid::uid());
    id[6..10].copy_from_slice(&embassy_k3::uid::jtag_id().to_le_bytes());
    id
}
