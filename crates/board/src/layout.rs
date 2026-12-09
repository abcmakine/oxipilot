// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot's flash layout (ADR-0042 part 5): the MCU table's
//! `[boot_layout]` resolved against its `[flash]` sector list, and checked.
//!
//! Every region is a list of sector numbers, so it starts and ends on a
//! sector boundary by construction. [`resolve`] checks the rest:
//!
//! - every sector exists, a region's sectors follow each other;
//! - OxiBoot starts at the first sector (the chip boots there);
//! - no sector is in two regions; a parameter slot is never inside a
//!   firmware slot (said by name, it is the mistake that loses a user's
//!   settings on an update);
//! - slot A starts on the vector table's alignment;
//! - slot B, when present, holds slot A plus one sector (MCUboot's swap
//!   with rollback needs the extra sector);
//! - every sector is in a region or listed as `spare`: a layout says what
//!   each sector is for.
//!
//! The parameter slots are the chip's `[param_store]` when it has one
//! (ADR-0034); `[boot_layout] params` then repeats it or is left out.
//!
//! [`Layout::id`] is a CRC-32 over the layout's name and its regions: a
//! firmware carries it in a protected TLV ([`crate::fwstamp::mcuboot`]),
//! and the host and OxiBoot refuse a firmware built for another layout.

use std::format;
use std::string::String;
use std::vec::Vec;

use crate::mcu::{FlashSector, McuDef};

/// One resolved region.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Region {
    /// The `[boot_layout]` key (`slot_a`, `params[0]`).
    pub name: String,
    /// Sector numbers, in order.
    pub sectors: Vec<u8>,
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
}

/// A checked layout.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Layout {
    /// `[boot_layout] name`.
    pub name: String,
    /// CRC-32 of the name and every region ([`Layout::id`]).
    pub id: u32,
    /// OxiBoot's region.
    pub oxiboot: Region,
    /// Firmware slot A (the firmware runs here).
    pub slot_a: Region,
    /// Firmware slot B, on two-slot chips.
    pub slot_b: Option<Region>,
    /// The board image.
    pub board_image: Region,
    /// The boot record.
    pub boot_record: Region,
    /// Parameter slots 0 and 1.
    pub params: [Region; 2],
    /// Sectors left free.
    pub spare: Vec<Region>,
}

impl Layout {
    /// Every region in a fixed order (the order of [`Layout::id`]).
    pub fn regions(&self) -> impl Iterator<Item = &Region> {
        [&self.oxiboot, &self.slot_a]
            .into_iter()
            .chain(self.slot_b.as_ref())
            .chain([&self.board_image, &self.boot_record])
            .chain(self.params.iter())
            .chain(self.spare.iter())
    }

    fn compute_id(&self) -> u32 {
        let mut b: Vec<u8> = self.name.bytes().collect();
        for r in self.regions() {
            b.extend_from_slice(r.name.as_bytes());
            b.extend_from_slice(&r.origin.to_le_bytes());
            b.extend_from_slice(&r.length.to_le_bytes());
        }
        crate::image::crc32(&b)
    }
}

fn region(name: &str, sectors: &[u8], all: &[FlashSector], e: &mut Vec<String>) -> Option<Region> {
    if sectors.is_empty() {
        e.push(format!("[boot_layout] {name}: no sector"));
        return None;
    }
    let mut origin = None;
    let mut length = 0u32;
    let mut prev: Option<(u8, u32)> = None;
    for &n in sectors {
        let Some(s) = all.get(usize::from(n)) else {
            e.push(format!("[boot_layout] {name}: no sector {n} in [flash]"));
            return None;
        };
        if let Some((p, end)) = prev
            && (n != p + 1 || s.origin != end)
        {
            e.push(format!(
                "[boot_layout] {name}: sector {n} does not follow sector {p} (a region is one run of sectors)"
            ));
            return None;
        }
        origin.get_or_insert(s.origin);
        length = length.checked_add(s.length)?;
        prev = Some((n, s.origin.wrapping_add(s.length)));
    }
    Some(Region {
        name: name.into(),
        sectors: sectors.to_vec(),
        origin: origin?,
        length,
    })
}

/// The chip's layout, resolved and checked. `Ok(None)`: the table has no
/// `[boot_layout]`.
///
/// # Errors
/// Every finding, one message each (boardlint prefixes the file name).
pub fn resolve(mcu: &McuDef) -> Result<Option<Layout>, Vec<String>> {
    let Some(def) = &mcu.boot_layout else {
        return Ok(None);
    };
    let mut e = Vec::new();
    let Some(flash) = &mcu.flash else {
        return Err(std::vec![
            "[boot_layout] needs a [flash] sector list".into()
        ]);
    };
    let all = &flash.sectors[..];
    if def.name.is_empty() || def.name.len() > 16 || !def.name.bytes().all(|b| b.is_ascii_graphic())
    {
        e.push(format!(
            "[boot_layout] name = \"{}\": 1 to 16 printable ASCII characters",
            def.name
        ));
    }
    let params: &[u8] = match (&mcu.param_store, def.params.is_empty()) {
        (Some(p), true) => &p.sectors,
        (Some(p), false) => {
            if p.sectors != def.params {
                e.push(format!(
                    "[boot_layout] params = {:?} differs from [param_store] sectors = {:?} (leave it out)",
                    def.params, p.sectors
                ));
            }
            &p.sectors
        }
        (None, _) => &def.params,
    };
    if params.len() != 2 {
        e.push(format!(
            "[boot_layout] params: {} parameter slots, two are needed (or a [param_store])",
            params.len()
        ));
    }
    let r = |name: &str, s: &[u8], e: &mut Vec<String>| region(name, s, all, e);
    let oxiboot = r("oxiboot", &def.oxiboot, &mut e);
    let slot_a = r("slot_a", &def.slot_a, &mut e);
    let slot_b = if def.slot_b.is_empty() {
        None
    } else {
        r("slot_b", &def.slot_b, &mut e)
    };
    let board_image = r("board_image", &def.board_image, &mut e);
    let boot_record = r("boot_record", &def.boot_record, &mut e);
    let p: Vec<Option<Region>> = params
        .iter()
        .enumerate()
        .map(|(i, &n)| r(&format!("params[{i}]"), &[n], &mut e))
        .collect();
    let spare: Vec<Option<Region>> = def
        .spare
        .iter()
        .map(|&n| r(&format!("spare[{n}]"), &[n], &mut e))
        .collect();

    // Which region holds each sector: overlaps and gaps.
    let mut owner: Vec<Option<String>> = std::vec![None; all.len()];
    let named: Vec<&Region> = [&oxiboot, &slot_a, &slot_b, &board_image, &boot_record]
        .into_iter()
        .chain(p.iter())
        .chain(spare.iter())
        .filter_map(Option::as_ref)
        .collect();
    for reg in &named {
        for &n in &reg.sectors {
            let slot = &mut owner[usize::from(n)];
            match slot {
                Some(first) => {
                    let msg = if reg.name.starts_with("params") && first.starts_with("slot") {
                        format!(
                            "[boot_layout] {}: parameter sector {n} is inside {first} (an update would erase the parameters)",
                            reg.name
                        )
                    } else {
                        format!(
                            "[boot_layout] {}: sector {n} is already in {first}",
                            reg.name
                        )
                    };
                    e.push(msg);
                }
                None => *slot = Some(reg.name.clone()),
            }
        }
    }
    for (n, o) in owner.iter().enumerate() {
        if o.is_none() {
            e.push(format!(
                "[boot_layout]: sector {n} is in no region (list it in `spare` if it is left free)"
            ));
        }
    }
    if let Some(o) = &oxiboot
        && o.sectors.first() != Some(&0)
    {
        e.push("[boot_layout] oxiboot: must start at sector 0 (the chip boots there)".into());
    }
    if let Some(a) = &slot_a
        && a.origin % mcu.vector_table_align() != 0
    {
        e.push(format!(
            "[boot_layout] slot_a: {:#x} is not on the vector table's alignment {:#x}",
            a.origin,
            mcu.vector_table_align()
        ));
    }
    if let (Some(a), Some(b)) = (&slot_a, &slot_b) {
        let step = a
            .sectors
            .iter()
            .map(|&n| all[usize::from(n)].length)
            .max()
            .unwrap_or(0);
        if u64::from(b.length) < u64::from(a.length) + u64::from(step) {
            e.push(format!(
                "[boot_layout] slot_b: {:#x} bytes, a swap needs slot A ({:#x}) plus one sector ({:#x})",
                b.length, a.length, step
            ));
        }
    }
    if !e.is_empty() {
        return Err(e);
    }
    let (Some(oxiboot), Some(slot_a), Some(board_image), Some(boot_record)) =
        (oxiboot, slot_a, board_image, boot_record)
    else {
        return Err(std::vec!["[boot_layout]: unresolved region".into()]);
    };
    let mut p = p.into_iter().flatten();
    let (Some(p0), Some(p1)) = (p.next(), p.next()) else {
        return Err(std::vec!["[boot_layout]: unresolved parameter slot".into()]);
    };
    let mut l = Layout {
        name: def.name.clone(),
        id: 0,
        oxiboot,
        slot_a,
        slot_b,
        board_image,
        boot_record,
        params: [p0, p1],
        spare: spare.into_iter().flatten().collect(),
    };
    l.id = l.compute_id();
    Ok(Some(l))
}

/// Bytes kept free at the end of slot A for the TLVs the packer appends
/// after the firmware (the hash, the signature later): the firmware's link
/// region stops this much before the slot's end, and `fwstamp pack`
/// refuses a firmware that would not leave it.
pub const TLV_ROOM: u32 = 1024;

/// What starts the firmware, so where it is linked (ADR-0042 OB3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Starter {
    /// OxiBoot: the image in slot A starts with the MCUboot header, the
    /// vector table follows it at `hdr_size`.
    OxiBoot,
    /// A shipped bootloader the board is still loaded through
    /// (`[boot.interim]`, part 9.2 stage 1): it jumps to slot A's start,
    /// so the vector table is there and the image has no header.
    Interim,
}

/// The firmware's place in flash, from the layout.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FirmwareLink {
    /// The layout's name (`L1`).
    pub layout: String,
    /// The layout's id.
    pub layout_id: u32,
    /// Who starts the firmware.
    pub starter: Starter,
    /// Slot A's start: the image's load address.
    pub slot_origin: u32,
    /// Slot A's length.
    pub slot_length: u32,
    /// The MCUboot header's size (`ih_hdr_size`): the vector table's
    /// alignment under OxiBoot, 0 under an interim bootloader.
    pub hdr_size: u32,
    /// The vector table: the linker's FLASH origin and the VTOR value.
    pub origin: u32,
    /// The linker's FLASH length: the slot less the header and
    /// [`TLV_ROOM`] (under OxiBoot), the whole slot (interim).
    pub length: u32,
    /// The board image's address (the layout's `board_image`).
    pub board_image: u32,
}

/// Where the firmware links on this chip for this board (`board`: the
/// board file's `[boot]` and `board.app_offset`, `None` for a build
/// without `OXI_BOARD`).
///
/// `Ok(None)`: the firmware does not start from the layout. The chip has
/// no `[boot_layout]`, or the board keeps a foreign bootloader below the
/// firmware through `board.app_offset` (the Crazyflie until its deferred
/// package); the caller then links as before OB3.
///
/// # Errors
/// The layout's findings ([`resolve`]); an interim stay register this
/// firmware cannot write.
pub fn firmware_link(
    mcu: &McuDef,
    board: Option<&crate::board::BoardDef>,
) -> Result<Option<FirmwareLink>, String> {
    if board.is_some_and(|b| b.board.app_offset.unwrap_or(0) != 0) {
        return Ok(None);
    }
    let Some(l) = resolve(mcu).map_err(|e| e.join("; "))? else {
        return Ok(None);
    };
    let interim = board
        .and_then(|b| b.boot.as_ref())
        .and_then(|b| b.interim.as_ref());
    let (starter, hdr_size, tail) = match interim {
        Some(_) => (Starter::Interim, 0, 0),
        None => (
            Starter::OxiBoot,
            mcu.vector_table_align()
                .max(u32::try_from(crate::fwstamp::mcuboot::HEADER_LEN).unwrap_or(u32::MAX)),
            TLV_ROOM,
        ),
    };
    let length = l
        .slot_a
        .length
        .checked_sub(hdr_size + tail)
        .ok_or_else(|| {
            format!(
                "slot A ({:#x} bytes) is smaller than its header",
                l.slot_a.length
            )
        })?;
    Ok(Some(FirmwareLink {
        layout: l.name.clone(),
        layout_id: l.id,
        starter,
        slot_origin: l.slot_a.origin,
        slot_length: l.slot_a.length,
        hdr_size,
        origin: l.slot_a.origin + hdr_size,
        length,
        board_image: l.board_image.origin,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table(name: &str) -> McuDef {
        crate::mcu::load(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join(format!("../../mcu/{name}.toml")),
        )
        .unwrap()
    }

    /// A chip of eight 16 KB sectors with a layout given in `layout`.
    fn chip(layout: &str) -> Result<Option<Layout>, Vec<String>> {
        let mut s = String::from("[mcu]\nname = \"x\"\nsource = \"test\"\n[flash]\nsectors = [\n");
        for i in 0..8u32 {
            s += &format!(
                "{{ origin = {:#x}, length = 0x4000 }},\n",
                0x0800_0000 + i * 0x4000
            );
        }
        s += "]\n[boot_layout]\nname = \"T\"\n";
        s += layout;
        resolve(&crate::mcu::parse(&s).unwrap())
    }

    fn finds(layout: &str, want: &str) {
        let e = chip(layout).unwrap_err();
        assert!(e.iter().any(|m| m.contains(want)), "{want}: {e:?}");
    }

    const GOOD: &str = "oxiboot = [0]\nslot_a = [1, 2]\nslot_b = [3, 4, 5]\nboard_image = [6]\nboot_record = [7]\nparams = []\n";

    #[test]
    fn the_f405_resolves_to_layout_l1() {
        let l = resolve(&table("stm32f405")).unwrap().unwrap();
        let got: Vec<(&str, u32, u32)> = l
            .regions()
            .map(|r| (r.name.as_str(), r.origin, r.length))
            .collect();
        assert_eq!(
            got,
            [
                ("oxiboot", 0x0800_0000, 0x8000),
                ("slot_a", 0x0801_0000, 0x9_0000),
                ("board_image", 0x0800_8000, 0x4000),
                ("boot_record", 0x0800_C000, 0x4000),
                ("params[0]", 0x080C_0000, 0x2_0000),
                ("params[1]", 0x080A_0000, 0x2_0000),
                ("spare[11]", 0x080E_0000, 0x2_0000),
            ]
        );
        assert_eq!(l.name, "L1");
        assert!(l.slot_b.is_none());
    }

    #[test]
    fn the_h743_has_two_slots_with_one_sector_to_spare_for_the_swap() {
        let l = resolve(&table("stm32h743")).unwrap().unwrap();
        assert_eq!((l.slot_a.origin, l.slot_a.length), (0x0802_0000, 0xA_0000));
        let b = l.slot_b.as_ref().unwrap();
        assert_eq!((b.origin, b.length), (0x0810_0000, 0xC_0000));
        assert_eq!(l.board_image.origin, 0x080C_0000);
        assert_eq!(l.boot_record.origin, 0x080E_0000);
        assert_eq!(
            (l.params[0].origin, l.params[1].origin),
            (0x081E_0000, 0x081C_0000)
        );
        assert_eq!(l.oxiboot.length, 0x2_0000);
    }

    #[test]
    fn the_two_layouts_have_different_ids() {
        let a = resolve(&table("stm32f405")).unwrap().unwrap();
        let b = resolve(&table("stm32h743")).unwrap().unwrap();
        assert_ne!(a.id, b.id);
        assert_eq!(a.id, a.compute_id());
    }

    #[test]
    fn a_table_without_a_layout_has_none() {
        let mut t = table("stm32h757");
        t.boot_layout = None;
        assert_eq!(resolve(&t), Ok(None));
    }

    #[test]
    fn a_good_layout_resolves() {
        // GOOD lacks parameter slots on purpose: two are always needed.
        assert!(
            chip(GOOD)
                .unwrap_err()
                .iter()
                .any(|m| m.contains("two are needed"))
        );
        let ok = chip("oxiboot = [0]\nslot_a = [1, 2]\nboard_image = [3]\nboot_record = [4]\nparams = [6, 5]\nspare = [7]\n")
            .unwrap()
            .unwrap();
        assert_eq!(
            (ok.params[0].origin, ok.params[1].origin),
            (0x0801_8000, 0x0801_4000)
        );
    }

    #[test]
    fn overlapping_regions_are_refused() {
        finds(
            "oxiboot = [0]\nslot_a = [1, 2]\nboard_image = [2]\nboot_record = [3]\nparams = [4, 5]\nspare = [6, 7]\n",
            "board_image: sector 2 is already in slot_a",
        );
    }

    #[test]
    fn a_parameter_sector_inside_a_slot_is_refused() {
        finds(
            "oxiboot = [0]\nslot_a = [1, 2, 3]\nboard_image = [4]\nboot_record = [5]\nparams = [3, 6]\nspare = [7]\n",
            "parameter sector 3 is inside slot_a",
        );
    }

    #[test]
    fn a_region_with_a_hole_or_an_unknown_sector_is_refused() {
        finds(
            "oxiboot = [0]\nslot_a = [1, 3]\nboard_image = [2]\nboot_record = [4]\nparams = [5, 6]\nspare = [7]\n",
            "sector 3 does not follow sector 1",
        );
        finds(
            "oxiboot = [0]\nslot_a = [1, 9]\nboard_image = [2]\nboot_record = [4]\nparams = [5, 6]\nspare = [7]\n",
            "no sector 9",
        );
    }

    #[test]
    fn a_sector_left_unsaid_is_refused() {
        finds(
            "oxiboot = [0]\nslot_a = [1, 2]\nboard_image = [3]\nboot_record = [4]\nparams = [5, 6]\n",
            "sector 7 is in no region",
        );
    }

    #[test]
    fn oxiboot_must_start_at_the_first_sector() {
        finds(
            "oxiboot = [1]\nslot_a = [2, 3]\nboard_image = [0]\nboot_record = [4]\nparams = [5, 6]\nspare = [7]\n",
            "must start at sector 0",
        );
    }

    #[test]
    fn slot_b_must_hold_slot_a_plus_one_sector() {
        finds(
            "oxiboot = [0]\nslot_a = [1, 2]\nslot_b = [3, 4]\nboard_image = [5]\nboot_record = [6]\nparams = [7, 7]\n",
            "a swap needs slot A",
        );
    }

    #[test]
    fn a_misaligned_slot_a_is_refused() {
        // A sector list whose second sector starts off the 512-byte grid.
        let s = "[mcu]\nname = \"x\"\nsource = \"t\"\nvector_table_align = 512\n[flash]\nsectors = [\
                 { origin = 0x0, length = 0x100 }, { origin = 0x100, length = 0x100 }, \
                 { origin = 0x200, length = 0x200 }, { origin = 0x400, length = 0x200 }, \
                 { origin = 0x600, length = 0x200 }]\n\
                 [boot_layout]\nname = \"T\"\noxiboot = [0]\nslot_a = [1, 2]\nboard_image = [3]\n\
                 boot_record = [4]\nparams = []\n";
        let e = resolve(&crate::mcu::parse(s).unwrap()).unwrap_err();
        assert!(
            e.iter().any(|m| m.contains("vector table's alignment")),
            "{e:?}"
        );
    }

    #[test]
    fn params_that_contradict_the_param_store_are_refused() {
        let mut t = table("stm32f405");
        if let Some(b) = t.boot_layout.as_mut() {
            b.params = std::vec![9, 10];
        }
        let e = resolve(&t).unwrap_err();
        assert!(
            e.iter().any(|m| m.contains("differs from [param_store]")),
            "{e:?}"
        );
    }

    fn board(name: &str) -> crate::board::BoardDef {
        let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join(format!("../../boards/{name}.toml"));
        crate::board::parse(&std::fs::read_to_string(p).unwrap()).unwrap()
    }

    #[test]
    fn the_f405_firmware_links_after_the_header_in_slot_a_of_l1() {
        let t = table("stm32f405");
        for b in [
            Some(board("geprc-f405-hd")),
            Some(board("example-f405")),
            None,
        ] {
            let f = firmware_link(&t, b.as_ref()).unwrap().unwrap();
            assert_eq!(f.starter, Starter::OxiBoot);
            assert_eq!(f.layout, "L1");
            assert_eq!((f.slot_origin, f.hdr_size), (0x0801_0000, 0x200));
            assert_eq!(f.origin, 0x0801_0200, "the vector table, VTOR");
            assert_eq!(f.origin % t.vector_table_align(), 0);
            assert_eq!(f.length, 0x9_0000 - 0x200 - TLV_ROOM);
            assert_eq!(f.board_image, 0x0800_8000);
        }
    }

    #[test]
    fn the_cube_under_its_shipped_bootloader_links_at_slot_a_without_a_header() {
        let t = table("stm32h743");
        let f = firmware_link(&t, Some(&board("cube-orange")))
            .unwrap()
            .unwrap();
        assert_eq!(f.starter, Starter::Interim);
        assert_eq!((f.origin, f.hdr_size, f.length), (0x0802_0000, 0, 0xA_0000));
        assert_eq!(f.board_image, 0x080C_0000);
    }

    #[test]
    fn the_h743_under_oxiboot_links_after_its_1024_byte_header() {
        let f = firmware_link(&table("stm32h743"), None).unwrap().unwrap();
        assert_eq!(f.starter, Starter::OxiBoot);
        assert_eq!(
            (f.slot_origin, f.hdr_size, f.origin),
            (0x0802_0000, 0x400, 0x0802_0400)
        );
        assert_eq!(f.length, 0xA_0000 - 0x400 - TLV_ROOM);
    }

    #[test]
    fn a_board_with_its_own_bootloader_offset_is_not_on_the_layout() {
        let t = table("stm32f405");
        assert_eq!(firmware_link(&t, Some(&board("crazyflie-2-1"))), Ok(None));
        let mut h7 = table("stm32h757");
        h7.boot_layout = None;
        assert_eq!(firmware_link(&h7, None), Ok(None));
    }

    #[test]
    fn the_packed_header_agrees_with_the_link() {
        use crate::fwstamp::mcuboot;
        for (chip, b) in [("stm32f405", None), ("stm32h743", None)] {
            let f = firmware_link(&table(chip), b).unwrap().unwrap();
            let img = mcuboot::pack(
                &[0u8; 64],
                &mcuboot::Pack {
                    load_addr: f.slot_origin,
                    hdr_size: u16::try_from(f.hdr_size).unwrap(),
                    version: mcuboot::Version::default(),
                    identity: mcuboot::Identity::default(),
                    signature: None,
                },
            )
            .unwrap();
            let h = mcuboot::header(&img).unwrap();
            assert_eq!(h.load_addr + u32::from(h.hdr_size), f.origin, "{chip}");
        }
    }
}
