// SPDX-License-Identifier: BSD-3-Clause
//! `fwstamp`: the firmware's integrity stamp and the image packer.
//!
//! - `fwstamp <firmware.bin>`: fills the firmware's 16-byte stamp in place
//!   (image length and CRC-32), as before, so the board can check its own
//!   flash at boot.
//! - `fwstamp pack --mcu <mcu/chip.toml> [--version V] [--vehicles LIST]
//!   [--board-class N] [--min-oxiboot V] <firmware.bin> <out.img>`: stamps
//!   the firmware, then wraps it in the MCUboot-format header and TLVs of
//!   ADR-0042 (`oxi_board::fwstamp::mcuboot`): load address = the layout's
//!   slot A, header size = the vector table's alignment, the chip's device
//!   id and the layout id from the MCU table.
//! - `fwstamp apj --board <boards/x.toml> --mcu <mcu/chip.toml> --image
//!   <board.oxb> [--version 1.2.3] <firmware.bin> <out.apj>`: for a board still loaded
//!   through its shipped bootloader (`[boot.interim]`): stamps the
//!   firmware and writes the upload file that bootloader's uploader takes,
//!   the board image carried at its layout address ([`apj`]).
//! - `fwstamp show <file>`: reads either format back and prints it.
//! - ESP32 family (ADR-0042 "ESP32 family"): `pack` on an ESP32 table
//!   takes the ESP app image `espflash save-image` writes (no stamp, no
//!   vector table) and re-lays it for its place under the header;
//!   `fwstamp esp-boot <oxiboot.elf> <oxiboot.bin>` writes OxiBoot's own
//!   image for the mask ROM ([`esp`]).

mod apj;
mod esp;

use std::path::Path;
use std::process::ExitCode;

use oxi_board::fwstamp::{self, mcuboot};

const USAGE: &str = "usage: fwstamp <firmware.bin>\n       fwstamp pack --mcu <mcu/chip.toml> [--version 1.2.3+4] [--vehicles copter,plane,...] [--board-class N] [--min-oxiboot 1.2.3] <firmware.bin> <out.img>\n       fwstamp apj --board <boards/x.toml> --mcu <mcu/chip.toml> --image <board.oxb> [--version 1.2.3] <firmware.bin> <out.apj>
       fwstamp esp-boot [--flash-mode qio|qout|dio|dout] [--flash-freq 80|40|26|20] <oxiboot.elf> <oxiboot.bin>
       fwstamp show <file>";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let r = match args.first().map(String::as_str) {
        Some("pack") => pack(&args[1..]),
        Some("apj") => upload_file(&args[1..]),
        Some("esp-boot") => esp::boot(&args[1..]),
        Some("show") => match &args[1..] {
            [f] => show(f),
            _ => Err(USAGE.into()),
        },
        Some(f) if args.len() == 1 && !f.starts_with('-') => stamp(f),
        _ => Err(USAGE.into()),
    };
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("fwstamp: {e}");
            ExitCode::from(2)
        }
    }
}

fn read(path: &str) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{path}: {e}"))
}

fn stamp(path: &str) -> Result<(), String> {
    let mut img = read(path)?;
    let s = fwstamp::stamp(&mut img).map_err(|e| format!("{path}: {e:?}"))?;
    std::fs::write(path, &img).map_err(|e| format!("{path}: {e}"))?;
    println!("{path}: {} bytes, crc {:08x}", s.len, s.crc);
    Ok(())
}

fn version_word(s: &str) -> Result<u32, String> {
    let v = mcuboot::Version::parse(s).ok_or_else(|| format!("version `{s}`: expected 1.2.3"))?;
    Ok(u32::from(v.major) << 24 | u32::from(v.minor) << 16 | u32::from(v.revision))
}

fn vehicles(list: &str) -> Result<u32, String> {
    let mut set = 0u32;
    for name in list.split(',').filter(|s| !s.is_empty()) {
        let bit = mcuboot::VEHICLES
            .iter()
            .position(|v| *v == name)
            .ok_or_else(|| format!("vehicle class `{name}`: known {:?}", mcuboot::VEHICLES))?;
        set |= 1 << bit;
    }
    Ok(set)
}

fn pack(args: &[String]) -> Result<(), String> {
    let mut mcu = None;
    let mut version = mcuboot::Version::default();
    let mut veh = (1u32 << mcuboot::VEHICLES.len()) - 1;
    let mut class = mcuboot::BOARD_CLASS_ANY;
    let mut min_oxiboot = None;
    let mut files = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut val = || {
            it.next()
                .cloned()
                .ok_or_else(|| format!("{a} needs a value"))
        };
        match a.as_str() {
            "--mcu" => mcu = Some(val()?),
            "--version" => {
                let v = val()?;
                version = mcuboot::Version::parse(&v)
                    .ok_or_else(|| format!("--version `{v}`: expected 1.2.3+4"))?;
            }
            "--vehicles" => veh = vehicles(&val()?)?,
            "--board-class" => {
                class = val()?.parse().map_err(|e| format!("--board-class: {e}"))?;
            }
            "--min-oxiboot" => min_oxiboot = Some(version_word(&val()?)?),
            f if !f.starts_with('-') => files.push(f.to_string()),
            f => return Err(format!("unknown option {f}\n{USAGE}")),
        }
    }
    let [input, output] = &files[..] else {
        return Err(USAGE.into());
    };
    let mcu_path = mcu.ok_or("pack needs --mcu <mcu/chip.toml>")?;
    let table = oxi_board::mcu::load(Path::new(&mcu_path))?;
    let layout = oxi_board::layout::resolve(&table)
        .map_err(|e| format!("{mcu_path}: {}", e.join("; ")))?
        .ok_or_else(|| format!("{mcu_path}: no [boot_layout]"))?;
    let dev_id = table
        .mcu
        .dev_id
        .ok_or_else(|| format!("{mcu_path}: no [mcu] dev_id"))?;
    // The same rule the firmware's build script links by (ADR-0042 OB3):
    // the header size is what puts the vector table where it is linked.
    let link = oxi_board::layout::firmware_link(&table, None)?
        .ok_or_else(|| format!("{mcu_path}: no [boot_layout]"))?;
    let hdr_size =
        u16::try_from(link.hdr_size).map_err(|_| "vector table alignment above 64 KB")?;
    let (fw, len, crc) = if table.mcu.family.as_deref() == Some("esp32") {
        let base = layout.slot_a.origin + u32::from(hdr_size);
        let fw = esp::payload(&read(input)?, base).map_err(|e| format!("{input}: {e}"))?;
        if fw.len() > link.length as usize {
            return Err(format!(
                "{input}: {} bytes do not fit slot A ({:#x} bytes with header and TLVs)",
                fw.len(),
                layout.slot_a.length
            ));
        }
        let len = fw.len();
        (fw, len, 0)
    } else {
        stamped(input, &link, &layout)?
    };
    let img = mcuboot::pack(
        &fw,
        &mcuboot::Pack {
            load_addr: layout.slot_a.origin,
            hdr_size,
            version,
            identity: mcuboot::Identity {
                dev_id: Some(u32::from(dev_id)),
                layout_id: Some(layout.id),
                board_class: Some(class),
                vehicles: Some(veh),
                min_oxiboot,
            },
            signature: None,
        },
    )
    .map_err(|e| format!("{input}: {e:?}"))?;
    std::fs::write(output, &img).map_err(|e| format!("{output}: {e}"))?;
    println!(
        "{output}: {} bytes (firmware {len} bytes, crc {crc:08x}) for layout {} {:#010x} at {:#010x}",
        img.len(),
        layout.name,
        layout.id,
        layout.slot_a.origin
    );
    Ok(())
}

/// An STM32 firmware stamped and checked against its link: the bytes,
/// the stamped length and its CRC.
fn stamped(
    input: &str,
    link: &oxi_board::layout::FirmwareLink,
    layout: &oxi_board::layout::Layout,
) -> Result<(Vec<u8>, usize, u32), String> {
    let mut fw = read(input)?;
    let s = fwstamp::stamp(&mut fw).map_err(|e| format!("{input}: stamp: {e:?}"))?;
    let room = link.length;
    // A firmware linked elsewhere (before OB3 at the flash base) would be
    // refused by OxiBoot's vector check only on the board: say it here.
    let reset = fw
        .get(4..8)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) & !1)
        .unwrap_or(0);
    if !(link.origin..link.origin + link.length).contains(&reset) {
        return Err(format!(
            "{input}: reset vector {reset:#010x} is not in slot A as linked ({:#010x}..{:#010x}): build the firmware for layout {}",
            link.origin,
            link.origin + link.length,
            link.layout
        ));
    }
    if s.len > room {
        return Err(format!(
            "{input}: {} bytes do not fit slot A ({:#x} bytes with header and TLVs)",
            s.len, layout.slot_a.length
        ));
    }
    Ok((fw, s.len as usize, s.crc))
}

/// `fwstamp apj` (ADR-0033 BC7e, ADR-0042 part 9.2 stage 1).
fn upload_file(args: &[String]) -> Result<(), String> {
    let (mut board, mut mcu, mut image) = (None, None, None);
    let mut version = "0.0.0".to_string();
    let mut files = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut val = || {
            it.next()
                .cloned()
                .ok_or_else(|| format!("{a} needs a value"))
        };
        match a.as_str() {
            "--board" => board = Some(val()?),
            "--mcu" => mcu = Some(val()?),
            "--image" => image = Some(val()?),
            "--version" => {
                let v = val()?;
                mcuboot::Version::parse(&v)
                    .ok_or_else(|| format!("--version `{v}`: expected 1.2.3"))?;
                version = v;
            }
            f if !f.starts_with('-') => files.push(f.to_string()),
            f => {
                return Err(format!(
                    "unknown option {f}
{USAGE}"
                ));
            }
        }
    }
    let [input, output] = &files[..] else {
        return Err(USAGE.into());
    };
    let board_path = board.ok_or("apj needs --board <boards/x.toml>")?;
    let mcu_path = mcu.ok_or("apj needs --mcu <mcu/chip.toml>")?;
    let image_path = image.ok_or("apj needs --image <board.oxb>")?;
    let def = oxi_board::board::parse(
        &std::fs::read_to_string(&board_path).map_err(|e| format!("{board_path}: {e}"))?,
    )
    .map_err(|e| format!("{board_path}: {e}"))?;
    let interim = def
        .boot
        .as_ref()
        .and_then(|b| b.interim.as_ref())
        .ok_or_else(|| format!("{board_path}: no [boot.interim]: this board is loaded through OxiBoot (fwstamp pack)"))?;
    let magic = match interim.loader.as_str() {
        "ardupilot" => "APJFWv1",
        l => {
            return Err(format!(
                "{board_path}: boot.interim.loader `{l}`: no upload format known"
            ));
        }
    };
    let table = oxi_board::mcu::load(Path::new(&mcu_path))?;
    let link = oxi_board::layout::firmware_link(&table, Some(&def))?
        .ok_or_else(|| format!("{mcu_path}: no [boot_layout]"))?;
    if link.starter != oxi_board::layout::Starter::Interim || link.hdr_size != 0 {
        return Err(format!(
            "{board_path}: not linked for an interim bootloader"
        ));
    }
    let flash = table
        .flash
        .as_ref()
        .ok_or_else(|| format!("{mcu_path}: no [flash]"))?;
    let end = flash
        .sectors
        .iter()
        .map(|s| s.origin + s.length)
        .max()
        .unwrap_or(0);
    let max = end.saturating_sub(link.slot_origin);
    let mut fw = read(input)?;
    let s = fwstamp::stamp(&mut fw).map_err(|e| format!("{input}: stamp: {e:?}"))?;
    let reset = fw
        .get(4..8)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) & !1)
        .unwrap_or(0);
    if !(link.origin..link.origin + link.length).contains(&reset) {
        return Err(format!(
            "{input}: reset vector {reset:#010x} is not in slot A ({:#010x}..{:#010x}): build the firmware for {board_path}",
            link.origin,
            link.origin + link.length
        ));
    }
    let oxb = read(&image_path)?;
    let board_at =
        usize::try_from(link.board_image - link.slot_origin).map_err(|_| "board image offset")?;
    let align = usize::try_from(flash.program_bytes.unwrap_or(4).max(4)).unwrap_or(4);
    let img = apj::image(&fw, &oxb, board_at, align, max).map_err(|e| format!("{input}: {e}"))?;
    let text = apj::json(
        &apj::Apj {
            board_id: interim.board_id,
            magic,
            summary: &def.board.name,
            image_maxsize: max,
            version: &version,
        },
        &img,
    );
    std::fs::write(output, text).map_err(|e| format!("{output}: {e}"))?;
    println!(
        "{output}: board id {}, image {} bytes at {:#010x} (firmware {} bytes, crc {:08x}; board image {} bytes at {:#010x})",
        interim.board_id,
        img.len(),
        link.slot_origin,
        s.len,
        s.crc,
        oxb.len(),
        link.board_image
    );
    Ok(())
}

fn show(path: &str) -> Result<(), String> {
    let b = read(path)?;
    match fwstamp::format(&b) {
        fwstamp::Format::Mcuboot => {
            let i = mcuboot::parse(&b).map_err(|e| format!("{path}: {e:?}"))?;
            let h = &i.header;
            let v = h.version;
            println!(
                "{path}: MCUboot image, {} bytes; version {}.{}.{}+{}",
                i.len, v.major, v.minor, v.revision, v.build
            );
            println!(
                "  load {:#010x}, header {:#x}, firmware {} bytes, protected TLVs {} bytes, flags {:#x}",
                h.load_addr, h.hdr_size, h.img_size, h.protect_tlv_size, h.flags
            );
            let id = i.identity;
            let hex = |o: Option<u32>| o.map_or("-".to_string(), |v| format!("{v:#x}"));
            println!(
                "  dev_id {}, layout {}, board class {}, vehicles {}, min OxiBoot {}",
                hex(id.dev_id),
                hex(id.layout_id),
                hex(id.board_class),
                hex(id.vehicles),
                hex(id.min_oxiboot)
            );
            let sha: String = i.sha256.iter().map(|x| format!("{x:02x}")).collect();
            println!("  sha256 {sha} (matches)");
            println!(
                "  signature: {}",
                if i.signature.is_some() {
                    "present, not verified"
                } else {
                    "none"
                }
            );
            let fw = i.payload(&b);
            if let Some((at, s)) = fwstamp::find(fw) {
                println!(
                    "  inner stamp at {at:#x}: {:?}",
                    fwstamp::verify(fw, at, &s)
                );
            }
        }
        fwstamp::Format::Stamp => {
            let (at, s) = fwstamp::find(&b).ok_or("stamp vanished")?;
            println!(
                "{path}: stamped firmware (format 1), {} bytes, crc {:08x}, stamp at {at:#x}: {:?}",
                s.len,
                s.crc,
                fwstamp::verify(&b, at, &s)
            );
        }
        fwstamp::Format::Unknown => {
            return Err(format!(
                "{path}: neither an MCUboot image nor a stamped firmware"
            ));
        }
    }
    Ok(())
}
