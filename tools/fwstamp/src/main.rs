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
//! - `fwstamp show <file>`: reads either format back and prints it.

use std::path::Path;
use std::process::ExitCode;

use oxi_board::fwstamp::{self, mcuboot};

const USAGE: &str = "usage: fwstamp <firmware.bin>\n       fwstamp pack --mcu <mcu/chip.toml> [--version 1.2.3+4] [--vehicles copter,plane,...] [--board-class N] [--min-oxiboot 1.2.3] <firmware.bin> <out.img>\n       fwstamp show <file>";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let r = match args.first().map(String::as_str) {
        Some("pack") => pack(&args[1..]),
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
        "{output}: {} bytes (firmware {} bytes, crc {:08x}) for layout {} {:#010x} at {:#010x}",
        img.len(),
        s.len,
        s.crc,
        layout.name,
        layout.id,
        layout.slot_a.origin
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
