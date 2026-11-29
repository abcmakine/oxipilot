// SPDX-License-Identifier: BSD-3-Clause
//! The ESP32 family's firmware check and load plan (ADR-0042 "ESP32
//! family").
//!
//! The firmware is the same MCUboot container as on the STM32, checked by
//! [`check::container`]; its payload is an ESP app image
//! ([`oxi_board::fwstamp::esp`]). Instead of a vector table OxiBoot reads
//! the payload's segments and turns them into a [`Plan`]:
//!
//! - a RAM segment is copied; it must lie wholly inside one of the
//!   table's RAM regions (the RAM a firmware may load into) and outside
//!   OxiBoot's own RAM (`own`, from its link), and start and end on a word
//!   (IRAM takes word stores only);
//! - an IROM or DROM segment is mapped through the flash cache; its flash
//!   address must be congruent to its load address modulo 64 KB, and all
//!   segments of one bus must form one run of pages (one mapping per
//!   bus);
//! - a padding segment (load address 0) is skipped;
//! - the entry point must be inside a code segment (IRAM or IROM).
//!
//! Nothing here touches the chip: the binary (`src/esp32.rs`) runs the
//! plan.

use oxi_board::fwstamp::esp::{self, MAX_SEGMENTS, PAGE, Segment, Window};
use oxi_board::fwstamp::mcuboot::Header;

use crate::check::{self, Kind, Refusal};
use crate::layout::Chip;

/// One RAM segment to copy.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Copy {
    /// Where it goes.
    pub dst: u32,
    /// Its data's offset from slot A's start.
    pub src: u32,
    /// Bytes.
    pub len: u32,
}

/// One run of flash pages mapped into a bus window.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Map {
    /// First virtual address (on a page).
    pub vaddr: u32,
    /// First flash address (on a page).
    pub paddr: u32,
    /// Number of 64 KB pages.
    pub pages: u32,
}

/// What the binary does to start a firmware.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Plan {
    /// Where the CPU starts.
    pub entry: u32,
    /// The RAM segments, `copies[..count]`.
    pub copies: [Copy; MAX_SEGMENTS],
    /// How many copies.
    pub count: usize,
    /// The instruction bus's mapping.
    pub irom: Option<Map>,
    /// The data bus's mapping.
    pub drom: Option<Map>,
    /// The firmware's ESP header bytes 2 and 3 (flash mode; size and
    /// clock): the mode the firmware asks the flash to run in
    /// ([`crate::esp_flash::Setup::from_header`]).
    pub flash: (u8, u8),
}

/// Code runs from the instruction bus (`0x4000_0000..0x5000_0000`).
fn code_bus(addr: u32) -> bool {
    (0x4000_0000..0x5000_0000).contains(&addr)
}

fn inside(a: u32, len: u32, (o, l): (u32, u32)) -> bool {
    a >= o && u64::from(a) + u64::from(len) <= u64::from(o) + u64::from(l)
}

fn overlaps(a: u32, len: u32, (o, l): (u32, u32)) -> bool {
    u64::from(a) < u64::from(o) + u64::from(l) && u64::from(o) < u64::from(a) + u64::from(len)
}

/// Grows `run` by one mapped segment (`flash`: its data's flash address).
fn extend(run: &mut Option<(u32, u32, u32)>, s: &Segment, flash: u32) -> Result<(), Refusal> {
    let vaddr = s.load_addr & !(PAGE - 1);
    let paddr = flash & !(PAGE - 1);
    let end = s.load_addr.checked_add(s.len).ok_or(Refusal::Vectors)?;
    match run {
        None => *run = Some((vaddr, paddr, end)),
        Some((v, p, e)) => {
            // One run per bus: the same distance between flash and
            // virtual pages for every segment.
            if vaddr.wrapping_sub(*v) != paddr.wrapping_sub(*p) || vaddr < *v {
                return Err(Refusal::Vectors);
            }
            *e = (*e).max(end);
        }
    }
    Ok(())
}

fn map(run: Option<(u32, u32, u32)>) -> Option<Map> {
    run.map(|(vaddr, paddr, end)| Map {
        vaddr,
        paddr,
        pages: (end - vaddr).div_ceil(PAGE),
    })
}

/// The load plan of the payload of the checked container `h` in `slot`
/// (slot A's bytes, `slot_origin` its flash address). `own`: OxiBoot's
/// RAM, which no segment may touch.
///
/// # Errors
/// [`Refusal::Vectors`], or [`Refusal::Vectors`] for an entry point
/// outside every code segment.
pub fn plan(
    slot: &[u8],
    slot_origin: u32,
    h: &Header,
    chip: &Chip,
    own: &[(u32, u32)],
) -> Result<Plan, Refusal> {
    let start = usize::from(h.hdr_size);
    let payload = start
        .checked_add(h.img_size as usize)
        .and_then(|end| slot.get(start..end))
        .ok_or(Refusal::Vectors)?;
    let mut segs = [Segment {
        load_addr: 0,
        offset: 0,
        len: 0,
    }; MAX_SEGMENTS];
    let (eh, _) = esp::segments(payload, &mut segs).map_err(|_| Refusal::Vectors)?;
    let base = slot_origin
        .checked_add(u32::from(h.hdr_size))
        .ok_or(Refusal::Vectors)?;
    let mut p = Plan {
        entry: eh.entry,
        copies: [Copy::default(); MAX_SEGMENTS],
        count: 0,
        irom: None,
        drom: None,
        flash: (eh.flash_mode, eh.flash_size_freq),
    };
    let (mut irom, mut drom) = (None, None);
    let mut entry_ok = false;
    for s in &segs[..usize::from(eh.segments)] {
        let w = Window::of(s.load_addr);
        if w == Window::Padding || s.len == 0 {
            continue;
        }
        let flash = base.checked_add(s.offset).ok_or(Refusal::Vectors)?;
        match w {
            Window::Ram => {
                let allowed = chip.ram.iter().any(|&r| inside(s.load_addr, s.len, r));
                let own_hit = own.iter().any(|&r| overlaps(s.load_addr, s.len, r));
                let src = u32::from(h.hdr_size) + s.offset;
                let words = s.load_addr % 4 == 0 && s.len % 4 == 0 && src % 4 == 0;
                if !allowed || own_hit || !words {
                    return Err(Refusal::Vectors);
                }
                p.copies[p.count] = Copy {
                    dst: s.load_addr,
                    src,
                    len: s.len,
                };
                p.count += 1;
            }
            Window::Irom | Window::Drom => {
                let window = if w == Window::Irom {
                    esp::IROM
                } else {
                    esp::DROM
                };
                if flash % PAGE != s.load_addr % PAGE
                    || !inside(s.load_addr, s.len, (window.0, window.1 - window.0))
                {
                    return Err(Refusal::Vectors);
                }
                extend(
                    if w == Window::Irom {
                        &mut irom
                    } else {
                        &mut drom
                    },
                    s,
                    flash,
                )?;
            }
            Window::Padding => {}
        }
        let code = code_bus(s.load_addr);
        if code && eh.entry >= s.load_addr && eh.entry - s.load_addr < s.len {
            entry_ok = true;
        }
    }
    if !entry_ok {
        return Err(Refusal::Vectors);
    }
    p.irom = map(irom);
    p.drom = map(drom);
    Ok(p)
}

/// The firmware in slot A, at boot: the container, then its plan.
///
/// # Errors
/// See [`Refusal`].
pub fn firmware(
    slot: &[u8],
    chip: &Chip,
    version: u32,
    own: &[(u32, u32)],
) -> Result<Plan, Refusal> {
    let h = check::container(slot, Kind::Firmware, &chip.slot_a, chip, version, true)?;
    plan(slot, chip.slot_a.origin, &h, chip, own)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::layout::{Region, Sector};
    use oxi_board::fwstamp::mcuboot::{self, BOARD_CLASS_ANY, Identity, Pack, Version};

    const V: u32 = 0x0001_0000;
    const OWN: &[(u32, u32)] = &[(0x4007_8000, 0x8000), (0x3FFF_0000, 0x1_0000)];

    const LE1: Chip = Chip {
        mcu: "esp32",
        dev_id: 0,
        dev_id_register: 0,
        layout_name: "LE1",
        layout_id: 0x1234_5678,
        sectors: &[
            Sector {
                origin: 0x1000,
                length: 0xF000,
            },
            Sector {
                origin: 0x1_0000,
                length: 0x3A_0000,
            },
        ],
        oxiboot: Region {
            origin: 0x1000,
            length: 0xF000,
            first: 0,
            count: 1,
        },
        slot_a: Region {
            origin: 0x1_0000,
            length: 0x3A_0000,
            first: 1,
            count: 1,
        },
        board_image: Region {
            origin: 0x3C_0000,
            length: 0x1_0000,
            first: 2,
            count: 1,
        },
        staging: None,
        program_bytes: 4,
        vector_align: 0x100,
        ram: &[
            (0x4008_0000, 0x2_0000),
            (0x3FFB_0000, 0x3_0000),
            (0x400C_0000, 0x2000),
        ],
        vbus: 0xFF,
    };

    fn identity() -> Identity {
        Identity {
            dev_id: Some(0),
            layout_id: Some(LE1.layout_id),
            board_class: Some(BOARD_CLASS_ANY),
            vehicles: Some(1),
            min_oxiboot: Some(V),
        }
    }

    /// An `espflash`-like image with these segments, re-laid by the packer
    /// and wrapped in the container, as `fwstamp pack` does.
    fn firmware_with(entry: u32, segs: &[(u32, usize)]) -> Vec<u8> {
        let mut b = vec![esp::MAGIC, segs.len() as u8, 2, 0x20];
        b.extend_from_slice(&entry.to_le_bytes());
        b.extend_from_slice(&[0xEE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
        for (i, &(addr, len)) in segs.iter().enumerate() {
            b.extend_from_slice(&addr.to_le_bytes());
            b.extend_from_slice(&(len as u32).to_le_bytes());
            b.extend((0..len).map(|j| (i * 13 + j) as u8));
        }
        let payload = esp::relayout(&b, LE1.slot_a.origin + 0x100).unwrap();
        mcuboot::pack(
            &payload,
            &Pack {
                load_addr: LE1.slot_a.origin,
                hdr_size: 0x100,
                version: Version::parse("0.1.0").unwrap(),
                identity: identity(),
                signature: None,
            },
        )
        .unwrap()
    }

    fn sih_like() -> Vec<u8> {
        firmware_with(
            0x4008_0400,
            &[
                (0x3F40_0020, 0x8000),
                (0x3FFB_0000, 0x200),
                (0x4008_0000, 0x1000),
                (0x400D_0020, 0x2_3000),
            ],
        )
    }

    #[test]
    fn a_packed_esp_firmware_gives_its_copies_and_one_mapping_per_bus() {
        let img = sih_like();
        let p = firmware(&img, &LE1, V, OWN).unwrap();
        assert_eq!(p.entry, 0x4008_0400);
        assert_eq!(p.flash, (2, 0x20), "the firmware's own header bytes");
        assert_eq!(p.count, 2);
        assert_eq!((p.copies[0].dst, p.copies[0].len), (0x3FFB_0000, 0x200));
        assert_eq!((p.copies[1].dst, p.copies[1].len), (0x4008_0000, 0x1000));
        // The copy's source is where the data really is in the slot.
        let c = p.copies[1];
        let (_, segs) = {
            let mut s = [Segment {
                load_addr: 0,
                offset: 0,
                len: 0,
            }; MAX_SEGMENTS];
            let r = esp::segments(&img[0x100..], &mut s).unwrap();
            (r, s)
        };
        let seg = segs.iter().find(|s| s.load_addr == 0x4008_0000).unwrap();
        assert_eq!(c.src, 0x100 + seg.offset);
        let d = p.drom.unwrap();
        assert_eq!((d.vaddr, d.pages), (0x3F40_0000, 1));
        assert_eq!(d.paddr % PAGE, 0);
        let i = p.irom.unwrap();
        assert_eq!((i.vaddr, i.pages), (0x400D_0000, 3));
        assert!(i.paddr >= LE1.slot_a.origin && i.paddr < LE1.slot_a.end());
    }

    #[test]
    fn a_segment_into_oxiboots_own_ram_is_refused() {
        let img = firmware_with(0x4008_0000, &[(0x4008_0000, 16), (0x3FFF_0100, 16)]);
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
    }

    #[test]
    fn a_segment_outside_the_load_ram_is_refused() {
        // The ROM's stacks are not a load region.
        let img = firmware_with(0x4008_0000, &[(0x4008_0000, 16), (0x3FFE_1400, 16)]);
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
        // Not on a word.
        let img = firmware_with(0x4008_0000, &[(0x4008_0000, 16), (0x3FFB_0002, 4)]);
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
        // Running past the end of IRAM.
        let img = firmware_with(0x4009_FFF0, &[(0x4009_FFF0, 0x20)]);
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
    }

    #[test]
    fn an_entry_outside_every_code_segment_is_refused() {
        let img = firmware_with(0x3FFB_0000, &[(0x4008_0000, 16), (0x3FFB_0000, 16)]);
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
    }

    #[test]
    fn a_payload_not_relaid_for_its_place_is_refused() {
        // espflash's own layout (for a start on a page) under the header.
        let mut b = vec![esp::MAGIC, 2, 2, 0x20];
        b.extend_from_slice(&0x4008_0000u32.to_le_bytes());
        b.extend_from_slice(&[0; 16]);
        for &(addr, len) in &[(0x4008_0000u32, 16usize), (0x400D_0020, 32)] {
            b.extend_from_slice(&addr.to_le_bytes());
            b.extend_from_slice(&(len as u32).to_le_bytes());
            b.extend(core::iter::repeat_n(0xA5, len));
        }
        let img = mcuboot::pack(
            &b,
            &Pack {
                load_addr: LE1.slot_a.origin,
                hdr_size: 0x100,
                version: Version::parse("0.1.0").unwrap(),
                identity: identity(),
                signature: None,
            },
        )
        .unwrap();
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
    }

    #[test]
    fn the_container_rules_still_hold_a_flipped_byte_is_refused() {
        let mut img = sih_like();
        img[0x300] ^= 1;
        assert!(matches!(
            firmware(&img, &LE1, V, OWN),
            Err(Refusal::Format(_))
        ));
    }

    /// A real packed image against the chip this build is for, as OxiBoot
    /// reads it on the board (slot A erased after it):
    /// `OXIBOOT_ESP_IMAGE=../../target/esp32/sih.img cargo test
    /// --no-default-features --features xtensa-esp32 -- --ignored --nocapture`.
    #[test]
    #[ignore = "needs a packed image (OXIBOOT_ESP_IMAGE)"]
    fn a_real_packed_image_passes_this_chips_check() {
        use crate::chip::{CHIP, OWN_RAM, VERSION};
        let path = std::env::var("OXIBOOT_ESP_IMAGE").expect("OXIBOOT_ESP_IMAGE");
        let mut slot = std::fs::read(path).unwrap();
        slot.resize(CHIP.slot_a.length as usize, 0xFF);
        let p = firmware(&slot, &CHIP, VERSION, OWN_RAM).unwrap();
        println!("entry {:#010x}", p.entry);
        for c in &p.copies[..p.count] {
            println!(
                "copy {:#010x} <- slot+{:#x}, {:#x} bytes",
                c.dst, c.src, c.len
            );
        }
        println!("irom {:x?}\ndrom {:x?}", p.irom, p.drom);
    }

    #[test]
    fn a_non_esp_payload_is_refused() {
        let img = mcuboot::pack(
            &[0u8; 64],
            &Pack {
                load_addr: LE1.slot_a.origin,
                hdr_size: 0x100,
                version: Version::parse("0.1.0").unwrap(),
                identity: identity(),
                signature: None,
            },
        )
        .unwrap();
        assert_eq!(firmware(&img, &LE1, V, OWN), Err(Refusal::Vectors));
    }
}
