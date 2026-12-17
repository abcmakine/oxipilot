// SPDX-License-Identifier: BSD-3-Clause
//! The host packer: a built firmware wrapped in the header and the TLVs.

use super::{
    HEADER_LEN, IMAGE_MAGIC, Identity, Signature, TLV_BOARD_CLASS, TLV_DEV_ID, TLV_ED25519,
    TLV_INFO_MAGIC, TLV_KEYHASH, TLV_LAYOUT_ID, TLV_MIN_OXIBOOT, TLV_PROT_INFO_MAGIC, TLV_SHA256,
    TLV_VEHICLES, Version, u32_at,
};

/// What [`pack`] writes besides the firmware.
#[cfg(feature = "std")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pack {
    /// `ih_load_addr`: slot A's start.
    pub load_addr: u32,
    /// `ih_hdr_size`: at least [`HEADER_LEN`]; the packer uses the vector
    /// table's alignment so the firmware's vectors stay aligned.
    pub hdr_size: u16,
    /// `ih_ver`.
    pub version: Version,
    /// The protected identity TLVs (absent ones are not written).
    pub identity: Identity,
    /// A signature to carry (the packer signs nothing yet).
    pub signature: Option<Signature>,
}

/// Why [`pack`] refused.
#[cfg(feature = "std")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PackError {
    /// `hdr_size` below [`HEADER_LEN`].
    HeaderTooSmall,
    /// The firmware is longer than `u32`, or a TLV area than `u16`.
    TooLarge,
    /// The firmware starts with [`IMAGE_MAGIC`]: it is packed already.
    AlreadyPacked,
}

/// Wraps a built firmware (its own stamp already filled) in the header and
/// the TLVs.
///
/// # Errors
/// See [`PackError`].
#[cfg(feature = "std")]
pub fn pack(firmware: &[u8], p: &Pack) -> Result<std::vec::Vec<u8>, PackError> {
    use std::vec::Vec;
    if usize::from(p.hdr_size) < HEADER_LEN {
        return Err(PackError::HeaderTooSmall);
    }
    if u32_at(firmware, 0) == Some(IMAGE_MAGIC) {
        return Err(PackError::AlreadyPacked);
    }
    let img_size = u32::try_from(firmware.len()).map_err(|_| PackError::TooLarge)?;
    let tlv = |out: &mut Vec<u8>, t: u16, d: &[u8]| {
        out.extend_from_slice(&t.to_le_bytes());
        out.extend_from_slice(&u16::try_from(d.len()).unwrap_or(u16::MAX).to_le_bytes());
        out.extend_from_slice(d);
    };
    let mut prot = Vec::new();
    let id = &p.identity;
    for (t, v) in [
        (TLV_DEV_ID, id.dev_id),
        (TLV_LAYOUT_ID, id.layout_id),
        (TLV_BOARD_CLASS, id.board_class),
        (TLV_VEHICLES, id.vehicles),
        (TLV_MIN_OXIBOOT, id.min_oxiboot),
    ] {
        if let Some(v) = v {
            tlv(&mut prot, t, &v.to_le_bytes());
        }
    }
    let protect_tlv_size = if prot.is_empty() {
        0
    } else {
        u16::try_from(prot.len() + 4).map_err(|_| PackError::TooLarge)?
    };
    let mut out = Vec::with_capacity(usize::from(p.hdr_size) + firmware.len() + 256);
    out.extend_from_slice(&IMAGE_MAGIC.to_le_bytes());
    out.extend_from_slice(&p.load_addr.to_le_bytes());
    out.extend_from_slice(&p.hdr_size.to_le_bytes());
    out.extend_from_slice(&protect_tlv_size.to_le_bytes());
    out.extend_from_slice(&img_size.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.push(p.version.major);
    out.push(p.version.minor);
    out.extend_from_slice(&p.version.revision.to_le_bytes());
    out.extend_from_slice(&p.version.build.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    let mut prot_area = Vec::new();
    if protect_tlv_size != 0 {
        prot_area.extend_from_slice(&TLV_PROT_INFO_MAGIC.to_le_bytes());
        prot_area.extend_from_slice(&protect_tlv_size.to_le_bytes());
        prot_area.extend_from_slice(&prot);
    }
    // The identity preview: the protected area again in the padding, when
    // it fits (it does with a vector-table-aligned header).
    if !prot_area.is_empty() && HEADER_LEN + prot_area.len() <= usize::from(p.hdr_size) {
        out.extend_from_slice(&prot_area);
    }
    out.resize(usize::from(p.hdr_size), 0);
    out.extend_from_slice(firmware);
    out.extend_from_slice(&prot_area);
    let hash = crate::sha256::digest(&out);
    let mut area = Vec::new();
    tlv(&mut area, TLV_SHA256, &hash);
    if let Some(s) = &p.signature {
        tlv(&mut area, TLV_KEYHASH, &s.key_hash);
        tlv(&mut area, TLV_ED25519, &s.ed25519);
    }
    let tot = u16::try_from(area.len() + 4).map_err(|_| PackError::TooLarge)?;
    out.extend_from_slice(&TLV_INFO_MAGIC.to_le_bytes());
    out.extend_from_slice(&tot.to_le_bytes());
    out.extend_from_slice(&area);
    Ok(out)
}
