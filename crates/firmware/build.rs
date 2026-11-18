// SPDX-License-Identifier: GPL-3.0-or-later
//! Link layout of the firmware, from `memory.x` and, when one is named, a
//! board definition.
//!
//! `memory.x` lives in `link/`, not in this crate's root: the linker
//! looks for an included script in its working directory (the crate root)
//! before the search paths, so a `memory.x` there would always win.
//!
//! Without `OXI_BOARD` the firmware links where `link/memory.x` says (the
//! MCU's flash base), as it always did. `OXI_BOARD=<board.toml>` (a path,
//! relative to this crate or absolute) names a board file: it is linted
//! like boardlint does, and when its `board.app_offset` is not 0 (a board
//! that keeps its own bootloader below the firmware) a copy of `memory.x`
//! with the FLASH region moved up and shortened by that offset is written
//! to `OUT_DIR` and linked instead. A board without an offset links
//! exactly as without `OXI_BOARD`.
//!
//! Either way `OUT_DIR/layout.rs` gives `main.rs` the flash base, the
//! offset and the firmware region's length, so the boot CRC, the vector
//! table address (VTOR) and the image check at boot use the numbers the
//! linker used. Nothing here knows a board: the offset is data.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

/// The MCU this firmware is compiled for (`embassy-stm32` feature in
/// Cargo.toml); a board file for another MCU cannot be linked here.
const FIRMWARE_MCU: &str = "stm32f405";

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    println!("cargo:rerun-if-changed=link/memory.x");
    println!("cargo:rerun-if-env-changed=OXI_BOARD");

    let link = dir.join("link");
    let memory = fs::read_to_string(link.join("memory.x")).expect("link/memory.x");
    let (line, origin, len) = flash_region(&memory).expect("memory.x: no FLASH ORIGIN/LENGTH line");
    let (offset, board) = match env::var("OXI_BOARD") {
        Ok(path) if !path.is_empty() => {
            println!("cargo:rerun-if-changed={path}");
            (board_offset(&dir, Path::new(&path)), path)
        }
        _ => (0, String::new()),
    };

    if offset == 0 {
        println!("cargo:rustc-link-search={}", link.display());
    } else {
        assert!(
            offset < len,
            "{board}: board.app_offset {offset:#x} is past the firmware region ({len:#x} bytes)"
        );
        let moved = format!(
            "  FLASH : ORIGIN = {:#010x}, LENGTH = {:#x}  /* memory.x moved by board.app_offset {offset:#x} ({board}) */",
            origin + offset,
            len - offset
        );
        fs::write(out.join("memory.x"), memory.replace(line, &moved)).expect("write memory.x");
        println!("cargo:rustc-link-search={}", out.display());
    }
    fs::write(
        out.join("layout.rs"),
        format!(
            "/// Flash base of the MCU (memory.x).\n\
             pub const FLASH_ORIGIN: usize = {origin:#x};\n\
             /// Where the firmware starts after it (board.app_offset; 0: at the base).\n\
             pub const APP_OFFSET: usize = {offset:#x};\n\
             /// Length of the firmware region from that start.\n\
             pub const APP_LEN: usize = {:#x};\n",
            len - offset
        ),
    )
    .expect("write layout.rs");
}

/// The FLASH line of `memory.x` and its origin and length in bytes.
fn flash_region(memory: &str) -> Option<(&str, u32, u32)> {
    let line = memory
        .lines()
        .find(|l| l.trim_start().starts_with("FLASH") && l.contains("ORIGIN"))?;
    let value = |key: &str| -> Option<u32> {
        let rest = line
            .split(key)
            .nth(1)?
            .trim_start()
            .strip_prefix('=')?
            .trim_start();
        let token: String = rest
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric())
            .collect();
        number(&token)
    };
    Some((line, value("ORIGIN")?, value("LENGTH")?))
}

/// `0x0800_0000`, `768K`, `1M`, `4096`.
fn number(t: &str) -> Option<u32> {
    if let Some(h) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        return u32::from_str_radix(h, 16).ok();
    }
    let (digits, scale) = match t.as_bytes().last()? {
        b'K' | b'k' => (&t[..t.len() - 1], 1024),
        b'M' | b'm' => (&t[..t.len() - 1], 1024 * 1024),
        _ => (t, 1),
    };
    digits.parse::<u32>().ok()?.checked_mul(scale)
}

/// Lints the board file and returns its application offset.
fn board_offset(dir: &Path, path: &Path) -> u32 {
    let path = if path.is_absolute() {
        path.to_path_buf()
    } else {
        dir.join(path)
    };
    let text =
        fs::read_to_string(&path).unwrap_or_else(|e| panic!("OXI_BOARD {}: {e}", path.display()));
    let board = oxi_board::board::parse(&text)
        .unwrap_or_else(|e| panic!("OXI_BOARD {}: {e}", path.display()));
    assert!(
        board.board.mcu == FIRMWARE_MCU,
        "OXI_BOARD {}: board.mcu is {}, this firmware is built for {FIRMWARE_MCU}",
        path.display(),
        board.board.mcu
    );
    let root = dir.join("../..");
    let mcu_path = root.join(format!("mcu/{}.toml", board.board.mcu));
    let manifest_path = root.join("crates/drivers/manifest.toml");
    println!("cargo:rerun-if-changed={}", mcu_path.display());
    let mcu = oxi_board::mcu::parse(&fs::read_to_string(&mcu_path).expect("MCU table"))
        .expect("MCU table");
    let drivers = oxi_board::drivers::DriverCatalog::parse(
        &fs::read_to_string(&manifest_path).expect("driver manifest"),
    )
    .expect("driver manifest");
    let report = oxi_board::lint::lint(&board, &mcu, &drivers);
    if report.has_errors() {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!(
            "OXI_BOARD {}: rejected by boardlint:\n{}",
            path.display(),
            all.join("\n")
        );
    }
    board.board.app_offset.unwrap_or(0)
}
