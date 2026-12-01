// SPDX-License-Identifier: BSD-3-Clause
//! What makes an image acceptable (ADR-0042 part 6, S1 and S2).
//!
//! The same rules serve two moments: at boot, over the whole slot
//! ([`firmware`]), and during a download, over the first block only
//! ([`admit`]), so that an image for another chip, another layout or
//! another region is refused before anything is erased.
//!
//! An image is one of two kinds, told apart by its load address:
//!
//! - **firmware**: `load_addr` is slot A's start; the header lies there,
//!   the vector table at `load_addr + hdr_size` (on the vector-table
//!   alignment), the reset vector inside the firmware.
//! - **OxiBoot** (its own update, ADR-0042 part 9.4): `load_addr` is
//!   OxiBoot's region; the image is staged with its header elsewhere, and
//!   only its payload is ever installed at `load_addr`, so the vectors
//!   point into OxiBoot's region.

use oxi_board::fwstamp::mcuboot::{self, Header, Identity};

use crate::layout::{Chip, Region};

/// The smallest unprotected TLV area: its info and the SHA-256 TLV.
pub const MIN_TLV_AREA: u32 = 4 + 4 + 32;

/// Which kind of image a region takes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Kind {
    /// The firmware (slot A).
    Firmware,
    /// OxiBoot itself (staged, installed later).
    OxiBoot,
}

/// Why an image was refused.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Refusal {
    /// Not a packed image, or its format is broken.
    Format(mcuboot::Error),
    /// No device id or layout id in the protected TLVs.
    NoIdentity,
    /// Built for another chip (device id).
    OtherChip,
    /// Built for another flash layout.
    OtherLayout,
    /// Needs a newer OxiBoot.
    OxiBootTooOld,
    /// Its load address is not this region's (another region's image, or
    /// another layout's).
    LoadAddress,
    /// Header size not on the vector-table alignment, or flags set.
    Header,
    /// Larger than the region.
    TooLarge,
    /// An implausible entry: the stack pointer or reset vector (Cortex-M),
    /// or an ESP32 payload whose segments are broken, load outside the
    /// allowed RAM, break the flash cache's page rule or hold no entry
    /// point (`esp::plan`).
    Vectors,
    /// The identity preview and the protected TLVs differ.
    PreviewMismatch,
    /// Not a board image for this chip.
    BoardImage,
}

/// Where a valid firmware starts.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Entry {
    /// The vector table (VTOR).
    pub vtor: u32,
    /// Initial stack pointer.
    pub sp: u32,
    /// Reset vector.
    pub reset: u32,
}

fn word(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

/// The identity TLVs against this chip and this OxiBoot.
///
/// # Errors
/// [`Refusal::NoIdentity`], [`Refusal::OtherChip`],
/// [`Refusal::OtherLayout`], [`Refusal::OxiBootTooOld`].
pub fn identity(id: &Identity, chip: &Chip, version: u32) -> Result<(), Refusal> {
    let (Some(dev), Some(layout)) = (id.dev_id, id.layout_id) else {
        return Err(Refusal::NoIdentity);
    };
    if dev != chip.dev_id {
        return Err(Refusal::OtherChip);
    }
    if layout != chip.layout_id {
        return Err(Refusal::OtherLayout);
    }
    if id.min_oxiboot.is_some_and(|m| m > version) {
        return Err(Refusal::OxiBootTooOld);
    }
    Ok(())
}

/// The header against the region it is written to (`region`: slot A, or
/// the staging region for [`Kind::OxiBoot`]).
///
/// # Errors
/// [`Refusal::LoadAddress`], [`Refusal::Header`], [`Refusal::TooLarge`].
pub fn header(h: &Header, kind: Kind, region: &Region, chip: &Chip) -> Result<(), Refusal> {
    let (load, limit) = match kind {
        Kind::Firmware => (chip.slot_a.origin, region.length),
        Kind::OxiBoot => (chip.oxiboot.origin, chip.oxiboot.length),
    };
    if h.load_addr != load {
        return Err(Refusal::LoadAddress);
    }
    let align = chip.vector_align.max(4);
    if h.flags != 0 || !u32::from(h.hdr_size).is_multiple_of(align) {
        return Err(Refusal::Header);
    }
    let hdr = u32::from(h.hdr_size);
    let body = match kind {
        Kind::Firmware => hdr.checked_add(h.img_size),
        Kind::OxiBoot => Some(h.img_size),
    };
    let packed = hdr
        .checked_add(h.img_size)
        .and_then(|t| t.checked_add(u32::from(h.protect_tlv_size)))
        .and_then(|t| t.checked_add(MIN_TLV_AREA));
    match (body, packed) {
        (Some(b), Some(p)) if b <= limit && p <= region.length => Ok(()),
        _ => Err(Refusal::TooLarge),
    }
}

/// The vector table at `hdr_size` in `b` (the image's first bytes).
///
/// # Errors
/// [`Refusal::Vectors`].
pub fn vectors(b: &[u8], h: &Header, kind: Kind, chip: &Chip) -> Result<Entry, Refusal> {
    let at = usize::from(h.hdr_size);
    let (Some(sp), Some(reset)) = (word(b, at), word(b, at + 4)) else {
        return Err(Refusal::Vectors);
    };
    let code = match kind {
        Kind::Firmware => h.load_addr.saturating_add(u32::from(h.hdr_size)),
        Kind::OxiBoot => h.load_addr,
    };
    let pc = reset & !1;
    let inside = pc >= code && pc - code < h.img_size;
    if !chip.stack_ok(sp) || reset & 1 == 0 || !inside {
        return Err(Refusal::Vectors);
    }
    Ok(Entry {
        vtor: code,
        sp,
        reset,
    })
}

/// The first block of a download (at least `hdr_size + 8` bytes): header,
/// identity preview, vectors. Nothing of the region is touched before this
/// passes.
///
/// # Errors
/// See [`Refusal`].
pub fn admit(
    head: &[u8],
    kind: Kind,
    region: &Region,
    chip: &Chip,
    version: u32,
) -> Result<Header, Refusal> {
    let (h, id) = mcuboot::preview(head).map_err(Refusal::Format)?;
    identity(&id, chip, version)?;
    header(&h, kind, region, chip)?;
    vectors(head, &h, kind, chip)?;
    Ok(h)
}

/// A whole image in `b` (its first word written, or not yet: `sealed`).
///
/// # Errors
/// See [`Refusal`].
pub fn image(
    b: &[u8],
    kind: Kind,
    region: &Region,
    chip: &Chip,
    version: u32,
    sealed: bool,
) -> Result<Entry, Refusal> {
    let img = if sealed {
        mcuboot::parse(b)
    } else {
        mcuboot::parse_unsealed(b)
    }
    .map_err(Refusal::Format)?;
    identity(&img.identity, chip, version)?;
    header(&img.header, kind, region, chip)?;
    if img.len > region.length as usize {
        return Err(Refusal::TooLarge);
    }
    if !mcuboot::preview_matches(b, &img.header) {
        return Err(Refusal::PreviewMismatch);
    }
    vectors(b, &img.header, kind, chip)
}

/// [`image`] for an image whose first program unit is not written yet and
/// is held in `head` (the H7: a whole 32-byte flash word, which cannot be
/// programmed twice, so the magic alone cannot be held back). The same
/// rules, read through `head` for the header and the hash. Only in the H7
/// build (and the tests), so the F4 binary does not move.
///
/// # Errors
/// See [`Refusal`].
#[cfg(any(test, oxi_family = "stm32h7"))]
pub fn image_held(
    b: &[u8],
    head: &[u8],
    kind: Kind,
    region: &Region,
    chip: &Chip,
    version: u32,
) -> Result<Entry, Refusal> {
    let img = mcuboot::parse_held(b, head).map_err(Refusal::Format)?;
    identity(&img.identity, chip, version)?;
    header(&img.header, kind, region, chip)?;
    if img.len > region.length as usize {
        return Err(Refusal::TooLarge);
    }
    if !mcuboot::preview_matches(b, &img.header) {
        return Err(Refusal::PreviewMismatch);
    }
    vectors(b, &img.header, kind, chip)
}

/// The rules of [`image`] but the vector table (format, hash, identity,
/// header, size, preview), returning the header: the ESP32 family checks
/// its payload's segments instead (`esp::firmware`). A sibling of
/// [`image`] rather than a part of it, so the STM32 binary does not move.
///
/// # Errors
/// See [`Refusal`].
pub fn container(
    b: &[u8],
    kind: Kind,
    region: &Region,
    chip: &Chip,
    version: u32,
    sealed: bool,
) -> Result<Header, Refusal> {
    let img = if sealed {
        mcuboot::parse(b)
    } else {
        mcuboot::parse_unsealed(b)
    }
    .map_err(Refusal::Format)?;
    identity(&img.identity, chip, version)?;
    header(&img.header, kind, region, chip)?;
    if img.len > region.length as usize {
        return Err(Refusal::TooLarge);
    }
    if !mcuboot::preview_matches(b, &img.header) {
        return Err(Refusal::PreviewMismatch);
    }
    Ok(img.header)
}

/// The firmware in slot A, at boot.
///
/// # Errors
/// See [`Refusal`].
pub fn firmware(slot: &[u8], chip: &Chip, version: u32) -> Result<Entry, Refusal> {
    image(slot, Kind::Firmware, &chip.slot_a, chip, version, true)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::layout::tests::L1;
    use mcuboot::{BOARD_CLASS_ANY, Pack, Version};

    pub(crate) const V: u32 = 0x0001_0000;

    /// A firmware body with a plausible vector table, `len` bytes.
    pub(crate) fn body(code_at: u32, len: usize) -> Vec<u8> {
        let mut f: Vec<u8> = (0..len).map(|i| (i * 7 + 3) as u8).collect();
        f[..4].copy_from_slice(&0x2002_0000u32.to_le_bytes());
        f[4..8].copy_from_slice(&(code_at + 0x201).to_le_bytes());
        f
    }

    pub(crate) fn identity_l1() -> Identity {
        Identity {
            dev_id: Some(0x413),
            layout_id: Some(L1.layout_id),
            board_class: Some(BOARD_CLASS_ANY),
            vehicles: Some(1),
            min_oxiboot: Some(V),
        }
    }

    pub(crate) fn packed(load: u32, body: &[u8], id: Identity) -> Vec<u8> {
        mcuboot::pack(
            body,
            &Pack {
                load_addr: load,
                hdr_size: 0x200,
                version: Version::parse("0.1.0").unwrap(),
                identity: id,
                signature: None,
            },
        )
        .unwrap()
    }

    /// A packed firmware for L1's slot A.
    pub(crate) fn firmware_l1(len: usize) -> Vec<u8> {
        packed(0x0801_0000, &body(0x0801_0200, len), identity_l1())
    }

    #[test]
    fn a_firmware_for_this_chip_and_layout_is_accepted() {
        let img = firmware_l1(4000);
        let e = firmware(&img, &L1, V).unwrap();
        assert_eq!(e.vtor, 0x0801_0200);
        assert_eq!(e.sp, 0x2002_0000);
        assert_eq!(e.reset, 0x0801_0401);
        assert!(admit(&img[..1024], Kind::Firmware, &L1.slot_a, &L1, V).is_ok());
    }

    #[test]
    fn foreign_images_are_refused_from_the_first_block() {
        let fw = body(0x0801_0200, 4000);
        let cases: [(Vec<u8>, Refusal); 7] = [
            (
                packed(
                    0x0801_0000,
                    &fw,
                    Identity {
                        dev_id: Some(0x450),
                        ..identity_l1()
                    },
                ),
                Refusal::OtherChip,
            ),
            (
                packed(
                    0x0801_0000,
                    &fw,
                    Identity {
                        layout_id: Some(1),
                        ..identity_l1()
                    },
                ),
                Refusal::OtherLayout,
            ),
            (
                packed(
                    0x0801_0000,
                    &fw,
                    Identity {
                        dev_id: None,
                        ..identity_l1()
                    },
                ),
                Refusal::NoIdentity,
            ),
            (
                packed(
                    0x0801_0000,
                    &fw,
                    Identity {
                        min_oxiboot: Some(V + 1),
                        ..identity_l1()
                    },
                ),
                Refusal::OxiBootTooOld,
            ),
            // The H7's slot A address: another layout's image.
            (
                packed(0x0802_0000, &fw, identity_l1()),
                Refusal::LoadAddress,
            ),
            // An OxiBoot image sent to the firmware region.
            (
                packed(0x0800_0000, &fw, identity_l1()),
                Refusal::LoadAddress,
            ),
            // A raw binary (the old way of flashing).
            (fw.clone(), Refusal::Format(mcuboot::Error::BadMagic)),
        ];
        for (img, want) in cases {
            assert_eq!(
                admit(&img[..1024], Kind::Firmware, &L1.slot_a, &L1, V),
                Err(want)
            );
        }
    }

    #[test]
    fn implausible_vectors_are_refused() {
        let mut fw = body(0x0801_0200, 4000);
        fw[..4].copy_from_slice(&0x3000_0000u32.to_le_bytes());
        let img = packed(0x0801_0000, &fw, identity_l1());
        assert_eq!(
            admit(&img[..1024], Kind::Firmware, &L1.slot_a, &L1, V),
            Err(Refusal::Vectors)
        );
        let mut fw = body(0x0801_0200, 4000);
        fw[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes()); // into OxiBoot
        let img = packed(0x0801_0000, &fw, identity_l1());
        assert_eq!(
            admit(&img[..1024], Kind::Firmware, &L1.slot_a, &L1, V),
            Err(Refusal::Vectors)
        );
        let mut fw = body(0x0801_0200, 4000);
        fw[4..8].copy_from_slice(&0x0801_0400u32.to_le_bytes()); // not Thumb
        let img = packed(0x0801_0000, &fw, identity_l1());
        assert_eq!(
            admit(&img[..1024], Kind::Firmware, &L1.slot_a, &L1, V),
            Err(Refusal::Vectors)
        );
    }

    #[test]
    fn an_image_larger_than_the_slot_is_refused() {
        let mut img = firmware_l1(4000);
        // Claim 600 KB of firmware in the 576 KB slot.
        img[12..16].copy_from_slice(&(600 * 1024u32).to_le_bytes());
        assert_eq!(
            admit(&img[..1024], Kind::Firmware, &L1.slot_a, &L1, V),
            Err(Refusal::TooLarge)
        );
    }

    #[test]
    fn an_oxiboot_image_fits_its_region_and_points_into_it() {
        let staging = L1.staging.unwrap();
        let ob = packed(0x0800_0000, &body(0x0800_0000, 20_000), identity_l1());
        assert!(admit(&ob[..1024], Kind::OxiBoot, &staging, &L1, V).is_ok());
        let e = image(&ob, Kind::OxiBoot, &staging, &L1, V, true).unwrap();
        assert_eq!(e.vtor, 0x0800_0000);
        // Larger than OxiBoot's 32 KB region.
        let big = packed(0x0800_0000, &body(0x0800_0000, 40_000), identity_l1());
        assert_eq!(
            admit(&big[..1024], Kind::OxiBoot, &staging, &L1, V),
            Err(Refusal::TooLarge)
        );
        // A firmware sent to the OxiBoot region.
        let fw = firmware_l1(4000);
        assert_eq!(
            admit(&fw[..1024], Kind::OxiBoot, &staging, &L1, V),
            Err(Refusal::LoadAddress)
        );
    }

    #[test]
    fn a_preview_that_differs_from_the_real_identity_is_refused() {
        let mut img = firmware_l1(4000);
        // Rewrite the real dev id TLV to the H7's and re-hash: the preview
        // still says F405.
        let at = 0x200 + 4000 + 4 + 4;
        img[at..at + 4].copy_from_slice(&0x450u32.to_le_bytes());
        let r = mcuboot::parse(&img);
        assert_eq!(r, Err(mcuboot::Error::HashMismatch));
        assert_eq!(
            firmware(&img, &L1, V),
            Err(Refusal::Format(mcuboot::Error::HashMismatch))
        );
    }

    #[test]
    fn every_prefix_and_flipped_byte_of_a_firmware_is_refused_without_a_panic() {
        let img = firmware_l1(3000);
        for n in 0..img.len() {
            assert!(firmware(&img[..n], &L1, V).is_err(), "prefix {n}");
        }
        for at in (0..img.len()).step_by(97) {
            let mut bad = img.clone();
            bad[at] ^= 0x10;
            assert!(firmware(&bad, &L1, V).is_err(), "byte {at}");
        }
    }

    /// The MCU table this build is for, as the firmware's build script
    /// reads it.
    fn table() -> oxi_board::mcu::McuDef {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        oxi_board::mcu::load(&root.join(std::format!("mcu/{}.toml", crate::chip::CHIP.mcu)))
            .unwrap()
    }

    #[test]
    fn a_firmware_linked_and_packed_by_the_layout_rule_is_started_where_it_is_linked() {
        // ADR-0042 OB3: the firmware's link address and the packer's header
        // come from `oxi_board::layout::firmware_link`; OxiBoot's chip
        // facts from the same table. All three must agree.
        let chip = &crate::chip::CHIP;
        let link = oxi_board::layout::firmware_link(&table(), None)
            .unwrap()
            .unwrap();
        let img = mcuboot::pack(
            &body(link.origin, 4000),
            &Pack {
                load_addr: link.slot_origin,
                hdr_size: u16::try_from(link.hdr_size).unwrap(),
                version: Version::parse("0.1.0").unwrap(),
                identity: Identity {
                    dev_id: Some(chip.dev_id),
                    layout_id: Some(link.layout_id),
                    board_class: Some(BOARD_CLASS_ANY),
                    vehicles: Some(1),
                    min_oxiboot: None,
                },
                signature: None,
            },
        )
        .unwrap();
        let e = firmware(&img, chip, crate::chip::VERSION).unwrap();
        assert_eq!(e.vtor, link.origin);
        assert_eq!(link.slot_origin, chip.slot_a.origin);
        assert_eq!(link.board_image, chip.board_image.origin);
        assert_eq!(link.layout_id, chip.layout_id);
    }

    /// `OXIBOOT_IMAGE=<packed.img> cargo test built_image`: a firmware
    /// packed by `fwstamp pack` is checked as OxiBoot checks slot A at boot
    /// (skipped without the variable).
    #[test]
    fn built_image_passes_the_boot_check() {
        let Ok(path) = std::env::var("OXIBOOT_IMAGE") else {
            return;
        };
        let img = std::fs::read(&path).unwrap();
        let e = firmware(&img, &crate::chip::CHIP, crate::chip::VERSION);
        std::println!("{path}: {e:?}");
        assert!(e.is_ok(), "{path}: {e:?}");
    }
}
