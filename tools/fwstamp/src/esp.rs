// SPDX-License-Identifier: BSD-3-Clause
//! The ESP32 family's two images (ADR-0042 "ESP32 family"):
//!
//! - `fwstamp esp-boot <oxiboot.elf> <oxiboot.bin>`: OxiBoot's own ESP
//!   image, the one the mask ROM loads from `0x1000`, written from the
//!   ELF's load segments (`espflash save-image` refuses an ELF without
//!   ESP-IDF's app descriptor, which a bootloader has no use for). DIO,
//!   40 MHz, 4 MB: the bytes the ROM sets the SPI flash from.
//! - [`payload`]: the firmware's payload for `fwstamp pack` on an ESP32
//!   table, the ESP app image `espflash save-image` writes, re-laid for
//!   its place under the MCUboot header.

use oxi_board::fwstamp::esp;

/// Flash mode DIO (the ROM's code 2).
const DIO: u8 = 2;
/// 4 MB (size code 2, high nibble), 40 MHz (frequency code 0).
const SIZE_4MB_40MHZ: u8 = 0x20;

fn half(b: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(b.get(at..at + 2)?.try_into().ok()?))
}

fn word(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

/// An ELF's load segments, `(address, bytes)`.
pub type Loads<'a> = Vec<(u32, &'a [u8])>;

/// The entry point and every `PT_LOAD` segment with file bytes of a
/// 32-bit little-endian ELF, as `(address, bytes)`.
///
/// # Errors
/// Not such an ELF, or a segment outside the file.
pub fn elf_loads(elf: &[u8]) -> Result<(u32, Loads<'_>), String> {
    if elf.get(..6) != Some(&[0x7F, b'E', b'L', b'F', 1, 1][..]) {
        return Err("not a 32-bit little-endian ELF".into());
    }
    let bad = || "ELF header cut short".to_owned();
    let entry = word(elf, 24).ok_or_else(bad)?;
    let phoff = word(elf, 28).ok_or_else(bad)? as usize;
    let phentsize = usize::from(half(elf, 42).ok_or_else(bad)?);
    let phnum = usize::from(half(elf, 44).ok_or_else(bad)?);
    let mut out = Vec::new();
    for i in 0..phnum {
        let p = phoff + i * phentsize;
        let kind = word(elf, p).ok_or_else(bad)?;
        let offset = word(elf, p + 4).ok_or_else(bad)? as usize;
        let paddr = word(elf, p + 12).ok_or_else(bad)?;
        let filesz = word(elf, p + 16).ok_or_else(bad)? as usize;
        if kind != 1 || filesz == 0 {
            continue;
        }
        let data = elf
            .get(offset..offset + filesz)
            .ok_or_else(|| format!("segment {i}: outside the file"))?;
        out.push((paddr, data));
    }
    Ok((entry, out))
}

/// `fwstamp esp-boot <oxiboot.elf> <oxiboot.bin>`.
pub fn boot(args: &[String]) -> Result<(), String> {
    let [input, output] = args else {
        return Err("usage: fwstamp esp-boot <oxiboot.elf> <oxiboot.bin>".into());
    };
    let elf = std::fs::read(input).map_err(|e| format!("{input}: {e}"))?;
    let (entry, loads) = elf_loads(&elf).map_err(|e| format!("{input}: {e}"))?;
    let img = esp::from_segments(entry, DIO, SIZE_4MB_40MHZ, &loads)
        .map_err(|e| format!("{input}: {e}"))?;
    std::fs::write(output, &img).map_err(|e| format!("{output}: {e}"))?;
    println!(
        "{output}: {} bytes, {} segments, entry {entry:#010x} (write it at 0x1000)",
        img.len(),
        loads.len()
    );
    Ok(())
}

/// The firmware's payload: the ESP app image re-laid to start at `base`.
///
/// # Errors
/// Not an ESP app image, or one that cannot be re-laid.
pub fn payload(image: &[u8], base: u32) -> Result<Vec<u8>, String> {
    esp::relayout(image, base)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A minimal ELF32 with two `PT_LOAD` segments and a `PT_NOTE`.
    fn elf() -> Vec<u8> {
        let mut b = vec![0u8; 52];
        b[..6].copy_from_slice(&[0x7F, b'E', b'L', b'F', 1, 1]);
        b[24..28].copy_from_slice(&0x4007_8588u32.to_le_bytes());
        b[28..32].copy_from_slice(&52u32.to_le_bytes());
        b[42..44].copy_from_slice(&32u16.to_le_bytes());
        b[44..46].copy_from_slice(&3u16.to_le_bytes());
        let data_at = 52 + 3 * 32;
        for (kind, addr, off, len) in [
            (1u32, 0x3FFF_0000u32, data_at, 4usize),
            (4, 0, 0, 0),
            (1, 0x4007_8000, data_at + 4, 8),
        ] {
            let mut ph = [0u8; 32];
            ph[..4].copy_from_slice(&kind.to_le_bytes());
            ph[4..8].copy_from_slice(&u32::try_from(off).unwrap().to_le_bytes());
            ph[8..12].copy_from_slice(&addr.to_le_bytes());
            ph[12..16].copy_from_slice(&addr.to_le_bytes());
            ph[16..20].copy_from_slice(&u32::try_from(len).unwrap().to_le_bytes());
            b.extend_from_slice(&ph);
        }
        b.extend_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]);
        b
    }

    #[test]
    fn an_elfs_load_segments_and_entry_are_read() {
        let e = elf();
        let (entry, loads) = elf_loads(&e).unwrap();
        assert_eq!(entry, 0x4007_8588);
        assert_eq!(loads.len(), 2, "the note is skipped");
        assert_eq!(loads[0], (0x3FFF_0000, &[1u8, 2, 3, 4][..]));
        assert_eq!(loads[1].0, 0x4007_8000);
        assert_eq!(loads[1].1.len(), 8);
    }

    #[test]
    fn a_file_that_is_not_an_elf_or_is_cut_is_refused() {
        assert!(elf_loads(b"\x7fELF\x02\x01").is_err());
        let e = elf();
        assert!(elf_loads(&e[..e.len() - 3]).is_err());
    }
}
