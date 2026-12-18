// SPDX-License-Identifier: BSD-3-Clause
//! An image's flash and static RAM, measured from its ELF section headers
//! and compared with limits read from the files (ADR-0049 G1): the FLASH
//! and RAM regions of a linker `memory.x`, or a region of an MCU table's
//! `[boot_layout]`.
//!
//! Flash is the vector table, code, read-only data and the initial images
//! of `.data` and `.oxi_cpu_data`; static RAM is `.data`, `.bss` and
//! `.uninit` (the stack is not counted: it takes what the link leaves).
//! The CPU-only statics the link puts in a region of their own
//! (`.oxi_cpu_data`, `.oxi_cpu_bss`: the F405's CCM RAM, DL401, DL-new)
//! are counted apart; the linker refuses an image whose region overflows. These are the sums the
//! gates computed with `llvm-size -A` and awk before this tool.

use std::fmt;

/// Sections whose bytes are stored in flash.
pub const FLASH_SECTIONS: &[&str] = &[
    ".vector_table",
    ".text",
    ".rodata",
    ".data",
    ".oxi_cpu_data",
];
/// Sections whose bytes take static RAM.
pub const RAM_SECTIONS: &[&str] = &[".data", ".bss", ".uninit"];
/// Sections in the MCU table's spare CPU-only region (empty, or absent,
/// on an MCU without one: there they are part of `.data` and `.bss`).
pub const CPU_ONLY_SECTIONS: &[&str] = &[".oxi_cpu_data", ".oxi_cpu_bss"];

/// The least RAM the stack must have after the static data, in bytes
/// (the `size` gate's stack-room check). The firmware has no
/// measured worst-case stack: the figure rests on two bench facts. With
/// the NN door the stack had shrunk to about 19 KB on the F405 and ran
/// into `.bss` at boot (DL401); with the log rings in CCM it is about
/// 50 KB and the firmware runs (GEPRC F405, 2026-12-04). 32 KiB is above the failing 19 KB with
/// the margin a frame of the I/O executors needs (the control state, 13
/// KB, is built in a call that returns before they start, `main.rs`
/// `install_ctrl`), and below what the smallest board has today. Raise
/// it when a stack measurement gives a higher worst case: the STM32
/// firmware reports its high-water mark (`stack peak` status text, DL496;
/// bench GP29, CO21).
pub const STACK_MIN_B: u64 = 32 * 1024;

/// One section of an ELF file: its name and size in bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Section {
    /// The section's name (`.text`).
    pub name: String,
    /// `sh_size`.
    pub size: u64,
}

/// What an image takes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Usage {
    /// Bytes stored in flash.
    pub flash: u64,
    /// Bytes of static RAM.
    pub ram: u64,
    /// Bytes in the spare CPU-only region (not in `ram`).
    pub cpu_only: u64,
}

/// Sums [`FLASH_SECTIONS`] and [`RAM_SECTIONS`] over an ELF's sections.
#[must_use]
pub fn usage(sections: &[Section]) -> Usage {
    let sum = |names: &[&str]| -> u64 {
        sections
            .iter()
            .filter(|s| names.contains(&s.name.as_str()))
            .map(|s| s.size)
            .sum()
    };
    Usage {
        flash: sum(FLASH_SECTIONS),
        ram: sum(RAM_SECTIONS),
        cpu_only: sum(CPU_ONLY_SECTIONS),
    }
}

/// Why an ELF could not be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ElfError(pub String);

impl fmt::Display for ElfError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

fn bytes<const N: usize>(b: &[u8], at: usize) -> Result<[u8; N], ElfError> {
    at.checked_add(N)
        .and_then(|end| b.get(at..end))
        .and_then(|s| s.try_into().ok())
        .ok_or_else(|| ElfError(format!("truncated at byte {at}")))
}
fn u16_at(b: &[u8], at: usize, le: bool) -> Result<u16, ElfError> {
    let a = bytes::<2>(b, at)?;
    Ok(if le {
        u16::from_le_bytes(a)
    } else {
        u16::from_be_bytes(a)
    })
}
fn u32_at(b: &[u8], at: usize, le: bool) -> Result<u32, ElfError> {
    let a = bytes::<4>(b, at)?;
    Ok(if le {
        u32::from_le_bytes(a)
    } else {
        u32::from_be_bytes(a)
    })
}
fn u64_at(b: &[u8], at: usize, le: bool) -> Result<u64, ElfError> {
    let a = bytes::<8>(b, at)?;
    Ok(if le {
        u64::from_le_bytes(a)
    } else {
        u64::from_be_bytes(a)
    })
}
fn usize_of(v: u64) -> Result<usize, ElfError> {
    usize::try_from(v).map_err(|_| ElfError(format!("offset {v} out of range")))
}

/// The sections of an ELF file (32- or 64-bit, either byte order), from
/// its section header table.
///
/// # Errors
/// Not an ELF file, or a header or table that runs past the end.
pub fn sections(b: &[u8]) -> Result<Vec<Section>, ElfError> {
    if b.get(0..4) != Some(b"\x7fELF".as_slice()) {
        return Err(ElfError("not an ELF file".into()));
    }
    let wide = match b.get(4) {
        Some(1) => false,
        Some(2) => true,
        _ => return Err(ElfError("unknown ELF class".into())),
    };
    let le = match b.get(5) {
        Some(1) => true,
        Some(2) => false,
        _ => return Err(ElfError("unknown ELF byte order".into())),
    };
    // e_shoff, e_shentsize, e_shnum, e_shstrndx; per entry sh_name, sh_offset, sh_size.
    let (shoff, entsize, num, strndx) = if wide {
        (
            u64_at(b, 0x28, le)?,
            u16_at(b, 0x3a, le)?,
            u16_at(b, 0x3c, le)?,
            u16_at(b, 0x3e, le)?,
        )
    } else {
        (
            u64::from(u32_at(b, 0x20, le)?),
            u16_at(b, 0x2e, le)?,
            u16_at(b, 0x30, le)?,
            u16_at(b, 0x32, le)?,
        )
    };
    let header = |i: u16| -> Result<(u32, u64, u64), ElfError> {
        let at = usize_of(shoff)?
            .checked_add(usize::from(i) * usize::from(entsize))
            .ok_or_else(|| ElfError("section table out of range".into()))?;
        let name = u32_at(b, at, le)?;
        if wide {
            Ok((name, u64_at(b, at + 0x18, le)?, u64_at(b, at + 0x20, le)?))
        } else {
            Ok((
                name,
                u64::from(u32_at(b, at + 0x10, le)?),
                u64::from(u32_at(b, at + 0x14, le)?),
            ))
        }
    };
    let (_, str_off, str_size) = header(strndx)?;
    let strtab = usize_of(str_off)?
        .checked_add(usize_of(str_size)?)
        .and_then(|end| b.get(usize_of(str_off).ok()?..end))
        .ok_or_else(|| ElfError("section name table out of range".into()))?;
    let mut out = Vec::with_capacity(usize::from(num));
    for i in 0..num {
        let (name, _, size) = header(i)?;
        let start = usize::try_from(name).unwrap_or(usize::MAX);
        let raw = strtab.get(start..).unwrap_or_default();
        let end = raw.iter().position(|&c| c == 0).unwrap_or(raw.len());
        out.push(Section {
            name: String::from_utf8_lossy(raw.get(..end).unwrap_or_default()).into_owned(),
            size,
        });
    }
    Ok(out)
}

/// The length of the region the firmware's build adds for the CPU-only
/// statics (its MEMORY line carries the comment `CPU-only statics`,
/// `crates/firmware/build/memory.rs`); `None` without one.
#[must_use]
pub fn cpu_only_length(memory_x: &str) -> Option<u64> {
    let line = memory_x
        .lines()
        .find(|l| l.contains("/* CPU-only statics */"))?;
    let name = line.split_once(':')?.0.split_whitespace().next_back()?;
    region_length(memory_x, name)
}

/// The `LENGTH` of a region of a linker `MEMORY` block (`FLASH : ORIGIN =
/// 0x08010000, LENGTH = 0x90000`). Numbers are hex or decimal,
/// with an optional `K` or `M` suffix. `None`: no such region.
#[must_use]
pub fn region_length(memory_x: &str, region: &str) -> Option<u64> {
    let mut text = String::with_capacity(memory_x.len());
    let mut rest = memory_x;
    // Comments out first: `/* ... */` may sit on a region's line.
    while let Some(i) = rest.find("/*") {
        text.push_str(rest.get(..i)?);
        let after = rest.get(i + 2..)?;
        rest = after
            .find("*/")
            .and_then(|j| after.get(j + 2..))
            .unwrap_or("");
    }
    text.push_str(rest);
    for line in text.lines() {
        let Some((name, attrs)) = line.split_once(':') else {
            continue;
        };
        let name = name.split_whitespace().next_back().unwrap_or("");
        if name != region {
            continue;
        }
        let at = attrs.find("LENGTH")?;
        let value = attrs
            .get(at + "LENGTH".len()..)?
            .trim_start()
            .strip_prefix('=')?;
        let value = value
            .trim_start()
            .split(|c: char| c == ',' || c == '}' || c.is_whitespace())
            .next()?;
        return number(value);
    }
    None
}

/// The bytes the stack has: where `memory.x` puts the initial stack
/// pointer (`_stack_start = ORIGIN(R) + LENGTH(R)`) in a region `R` other
/// than `RAM`, that region's whole length (it holds nothing else); with no
/// such line the stack is the top of `RAM` (cortex-m-rt's default) and has
/// what the static data (`ram_used`) leaves. `None`: no RAM region, a
/// named stack region that is not in the `MEMORY` block, or static data
/// larger than `RAM`.
#[must_use]
pub fn stack_room(memory_x: &str, ram_used: u64) -> Option<u64> {
    let region = memory_x.lines().find_map(|l| {
        let rest = l.trim_start().strip_prefix("_stack_start")?;
        let at = rest.find("ORIGIN(")? + "ORIGIN(".len();
        rest.get(at..)?.split(')').next().map(str::trim)
    });
    match region {
        Some(r) if r != "RAM" => region_length(memory_x, r),
        _ => region_length(memory_x, "RAM")?.checked_sub(ram_used),
    }
}

/// `0x90000`, `589824`, `576K`, `1M`.
#[must_use]
pub fn number(s: &str) -> Option<u64> {
    let (digits, scale) = match s.as_bytes().last()? {
        b'K' | b'k' => (s.get(..s.len() - 1)?, 1024),
        b'M' | b'm' => (s.get(..s.len() - 1)?, 1024 * 1024),
        _ => (s, 1),
    };
    let v = match digits
        .strip_prefix("0x")
        .or_else(|| digits.strip_prefix("0X"))
    {
        Some(hex) => u64::from_str_radix(hex, 16).ok()?,
        None => digits.parse().ok()?,
    };
    v.checked_mul(scale)
}

#[cfg(test)]
#[allow(clippy::cast_possible_truncation)] // test fixtures are a few bytes long
mod tests {
    use super::*;

    const F405: &str = "MEMORY\n{\n  FLASH : ORIGIN = 0x08010000, LENGTH = 0x90000  /* slot A */\n  RAM   : ORIGIN = 0x20000000, LENGTH = 0x1c000\n}\n";

    #[test]
    fn regions_are_read_from_a_generated_memory_x() {
        assert_eq!(region_length(F405, "FLASH"), Some(0x90000));
        assert_eq!(region_length(F405, "RAM"), Some(0x1c000));
    }

    #[test]
    fn a_missing_region_is_none_not_zero() {
        assert_eq!(region_length(F405, "CCMRAM"), None);
    }

    #[test]
    fn a_region_named_in_a_comment_is_not_a_region() {
        let m = "/* FLASH : ORIGIN = 0, LENGTH = 1 */\nMEMORY { RAM : ORIGIN = 0, LENGTH = 64K }";
        assert_eq!(region_length(m, "FLASH"), None);
        assert_eq!(region_length(m, "RAM"), Some(65536));
    }

    #[test]
    fn without_a_stack_region_the_stack_is_what_ram_leaves() {
        assert_eq!(stack_room(F405, 0x1000), Some(0x1c000 - 0x1000));
        assert_eq!(stack_room(F405, 0x2_0000), None);
    }

    #[test]
    fn the_cpu_only_region_is_the_one_the_build_marks() {
        let m = "MEMORY\n{\n  FLASH : ORIGIN = 0x08010200, LENGTH = 0x8fe00\n  RAM   : ORIGIN = 0x20000000, LENGTH = 128K\n  CCMRAM : ORIGIN = 0x10000000, LENGTH = 0x10000  /* CPU-only statics */\n}\n";
        assert_eq!(cpu_only_length(m), Some(0x10000));
        assert_eq!(cpu_only_length(F405), None);
    }

    #[test]
    fn a_stack_region_of_its_own_counts_whole() {
        let m = "MEMORY\n{\n  FLASH : ORIGIN = 0x08020000, LENGTH = 0xa0000\n  RAM   : ORIGIN = 0x24000000, LENGTH = 0x80000\n  DTCM : ORIGIN = 0x20000000, LENGTH = 0x20000\n}\n_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);\n_stack_end = ORIGIN(DTCM);\n";
        assert_eq!(stack_room(m, 0x70000), Some(0x20000));
    }

    #[test]
    fn numbers_take_hex_decimal_and_suffixes() {
        assert_eq!(number("0x90000"), Some(589_824));
        assert_eq!(number("576K"), Some(589_824));
        assert_eq!(number("1M"), Some(1_048_576));
        assert_eq!(number("12"), Some(12));
        assert_eq!(number("zz"), None);
    }

    #[test]
    fn data_counts_in_flash_and_in_ram() {
        let s = |n: &str, size| Section {
            name: n.into(),
            size,
        };
        let u = usage(&[
            s(".vector_table", 4),
            s(".text", 100),
            s(".rodata", 10),
            s(".data", 2),
            s(".bss", 50),
            s(".uninit", 8),
            s(".debug_info", 9999),
        ]);
        assert_eq!(
            u,
            Usage {
                flash: 116,
                ram: 60,
                cpu_only: 0
            }
        );
    }

    #[test]
    fn cpu_only_statics_count_apart_from_ram_and_their_image_in_flash() {
        let s = |n: &str, size| Section {
            name: n.into(),
            size,
        };
        let u = usage(&[
            s(".text", 100),
            s(".data", 2),
            s(".bss", 50),
            s(".oxi_cpu_data", 30),
            s(".oxi_cpu_bss", 400),
        ]);
        assert_eq!(
            u,
            Usage {
                flash: 132,
                ram: 52,
                cpu_only: 430
            }
        );
    }

    #[test]
    fn a_file_that_is_not_elf_is_an_error_not_a_panic() {
        assert!(sections(b"").is_err());
        assert!(sections(b"\x7fELF\x01\x01").is_err());
        assert!(sections(b"MZ\x90\x00").is_err());
    }

    #[test]
    fn a_minimal_elf32_lists_its_sections() {
        // Header (52 B), then the name table, then three section headers:
        // null, .shstrtab, .text (size 0x1234).
        let names = b"\0.shstrtab\0.text\0";
        let mut b = vec![0u8; 52];
        b[..6].copy_from_slice(b"\x7fELF\x01\x01");
        let strtab_off = b.len() as u32;
        b.extend_from_slice(names);
        while !b.len().is_multiple_of(4) {
            b.push(0);
        }
        let shoff = b.len() as u32;
        b[0x20..0x24].copy_from_slice(&shoff.to_le_bytes());
        b[0x2e..0x30].copy_from_slice(&40u16.to_le_bytes());
        b[0x30..0x32].copy_from_slice(&3u16.to_le_bytes());
        b[0x32..0x34].copy_from_slice(&1u16.to_le_bytes());
        let mut sh = |name: u32, off: u32, size: u32| {
            let mut h = [0u8; 40];
            h[0..4].copy_from_slice(&name.to_le_bytes());
            h[0x10..0x14].copy_from_slice(&off.to_le_bytes());
            h[0x14..0x18].copy_from_slice(&size.to_le_bytes());
            b.extend_from_slice(&h);
        };
        sh(0, 0, 0);
        sh(1, strtab_off, names.len() as u32);
        sh(11, 0, 0x1234);
        let s = sections(&b).expect("parses");
        assert_eq!(s.len(), 3);
        assert_eq!(s[2].name, ".text");
        assert_eq!(s[2].size, 0x1234);
    }
}
