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
//!
//! Task placement (ADR-0031): `tasks.toml` (the firmware's task manifest),
//! the MCU file's `[[core]]` entries and the board's `[placement]` (or,
//! without one or without `OXI_BOARD`, the MCU's `[placement_default]`)
//! are joined and checked by `oxi_board::placement::lint`, then written as
//! `OUT_DIR/placement.rs` (the I/O executor's software interrupt and the
//! start lists as macros) and `OUT_DIR/executors.rs` (the executor static
//! and its interrupt handler), and the topic types as `OUT_DIR/topics.rs`
//! (`oxi_board::placement::topics_rs`: per topic a `Topic` and a
//! `Subscriber` alias with the manifest's message type and depth and the
//! lane its placement needs; every lane is `Local` while one image has
//! one core). The image built is the one of the core
//! `OXI_CORE` names, by default the control core; this stage generates one
//! core per image (no multi-core executor yet).

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use oxi_board::board::BoardDef;
use oxi_board::placement::{self, Slot};

/// The MCU this firmware is compiled for (`embassy-stm32` feature in
/// Cargo.toml); a board file for another MCU cannot be linked here.
const FIRMWARE_MCU: &str = "stm32f405";

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    println!("cargo:rerun-if-changed=link/memory.x");
    println!("cargo:rerun-if-env-changed=OXI_BOARD");
    println!("cargo:rerun-if-env-changed=OXI_CORE");
    println!("cargo:rerun-if-changed=tasks.toml");

    let link = dir.join("link");
    let memory = fs::read_to_string(link.join("memory.x")).expect("link/memory.x");
    let (line, origin, len) = flash_region(&memory).expect("memory.x: no FLASH ORIGIN/LENGTH line");
    let (offset, board, def) = match env::var("OXI_BOARD") {
        Ok(path) if !path.is_empty() => {
            println!("cargo:rerun-if-changed={path}");
            let def = board_def(&dir, Path::new(&path));
            (def.board.app_offset.unwrap_or(0), path, Some(def))
        }
        _ => (0, String::new(), None),
    };
    write_placement(&dir, &out, def.as_ref(), &board);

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
    let store = param_slots(&dir, origin, len);
    fs::write(
        out.join("layout.rs"),
        format!(
            "/// Flash base of the MCU (memory.x).\n\
             pub const FLASH_ORIGIN: usize = {origin:#x};\n\
             /// Where the firmware starts after it (board.app_offset; 0: at the base).\n\
             pub const APP_OFFSET: usize = {offset:#x};\n\
             /// Length of the firmware region from that start.\n\
             pub const APP_LEN: usize = {:#x};\n{store}",
            len - offset
        ),
    )
    .expect("write layout.rs");
}

/// The parameter store's slots from the MCU table (`[flash]`,
/// `[param_store]`, ADR-0034) as a `PARAM_SLOTS` constant; refuses a slot
/// that overlaps the firmware region of `memory.x`.
fn param_slots(dir: &Path, origin: u32, len: u32) -> String {
    let mcu = mcu_table(dir);
    let slots = mcu
        .param_slots()
        .unwrap_or_else(|e| panic!("mcu/{FIRMWARE_MCU}.toml: {e}"));
    let end = u64::from(origin) + u64::from(len);
    let mut s = String::from(
        "/// The parameter store's slots, slot 0 first (MCU table `[param_store]`).\n\
         pub const PARAM_SLOTS: [platform_embassy::param_flash::Sector; 2] = [\n",
    );
    for slot in slots {
        let (a, b) = (
            u64::from(slot.origin),
            u64::from(slot.origin) + u64::from(slot.length),
        );
        assert!(
            b <= u64::from(origin) || a >= end,
            "mcu/{FIRMWARE_MCU}.toml: parameter sector {} ({a:#x}..{b:#x}) overlaps the firmware region of memory.x ({origin:#x}..{end:#x})",
            slot.sector
        );
        let _ = writeln!(
            s,
            "    platform_embassy::param_flash::Sector {{ number: {}, origin: {:#010x}, length: {:#x} }},",
            slot.sector, slot.origin, slot.length
        );
    }
    s.push_str("];\n");
    s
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

/// The MCU table this firmware is built for.
fn mcu_table(dir: &Path) -> oxi_board::mcu::McuDef {
    let mcu_path = dir.join(format!("../../mcu/{FIRMWARE_MCU}.toml"));
    println!("cargo:rerun-if-changed={}", mcu_path.display());
    oxi_board::mcu::parse(&fs::read_to_string(&mcu_path).expect("MCU table")).expect("MCU table")
}

/// Lints the placement and writes `placement.rs` and `executors.rs`.
fn write_placement(dir: &Path, out: &Path, board: Option<&BoardDef>, name: &str) {
    let mcu = mcu_table(dir);
    let tasks = placement::TaskManifest::parse(
        &fs::read_to_string(dir.join("tasks.toml")).expect("tasks.toml"),
    )
    .unwrap_or_else(|e| panic!("tasks.toml: {e}"));
    let mut report = oxi_board::lint::Report::default();
    let Some(plan) = placement::lint(board, &mcu, &tasks, &mut report) else {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!("task placement rejected ({name}):\n{}", all.join("\n"));
    };
    let core_id = match env::var("OXI_CORE") {
        Ok(c) if !c.is_empty() => c,
        _ => plan.control.clone(),
    };
    let Some(core) = plan.cores.iter().find(|c| c.id == core_id) else {
        panic!("OXI_CORE={core_id}: mcu/{FIRMWARE_MCU}.toml has no such core");
    };
    assert!(
        plan.cores
            .iter()
            .filter(|c| c.image == core.image && !(c.io.is_empty() && c.thread.is_empty()))
            .all(|c| c.id == core.id),
        "image {} has tasks on more than one core: multi-core executors are a later stage (ADR-0031 P3)",
        core.image
    );
    assert!(
        !core.io.is_empty(),
        "core {}: no I/O task placed; the firmware needs its I/O executor",
        core.id
    );
    let id = &core.id;
    let swi = &core.swi[0];
    let source = if board.is_some_and(|b| b.placement.is_some()) {
        format!("the [placement] of {name}")
    } else {
        format!("the [placement_default] of mcu/{FIRMWARE_MCU}.toml")
    };

    let mut p = String::new();
    let _ = writeln!(
        p,
        "// Generated by build.rs from tasks.toml and {source}, core {id}. Do not edit."
    );
    let _ = writeln!(p);
    let _ = writeln!(
        p,
        "/// The I/O executor's software interrupt (`swi` of core {id} in the MCU file)."
    );
    let _ = writeln!(p, "const IO_SWI: pac::Interrupt = pac::Interrupt::{swi};");
    lists(&mut p, "io", &core.io);
    lists(&mut p, "thread", &core.thread);
    fs::write(out.join("placement.rs"), p).expect("write placement.rs");

    let lines = [
        format!("// Generated by build.rs (core {id}, software interrupt {swi}). Do not edit."),
        String::new(),
        format!("/// Executor for every I/O task of core {id} (see `main`)."),
        "static IO_EXECUTOR: embassy_executor::InterruptExecutor =".into(),
        "    embassy_executor::InterruptExecutor::new();".into(),
        String::new(),
        "#[interrupt]".into(),
        format!("fn {swi}() {{"),
        "    // SAFETY: the executor's own interrupt, started once in `main`.".into(),
        "    unsafe { IO_EXECUTOR.on_interrupt() }".into(),
        "}".into(),
    ];
    fs::write(out.join("executors.rs"), lines.join("\n") + "\n").expect("write executors.rs");

    let image = core.image;
    let body =
        placement::topics_rs(&plan, image).unwrap_or_else(|e| panic!("topic types ({name}): {e}"));
    fs::write(
        out.join("topics.rs"),
        format!(
            "// Generated by build.rs from tasks.toml and {source}, image {image}. Do not edit.\n{body}"
        ),
    )
    .expect("write topics.rs");
}

/// `<kind>_spawns!(start)`: one `start!(task);` per spawned task, in
/// manifest order; `<kind>_root!(start)`: the root's start expression, or
/// a future that never ends when the executor has none.
fn lists(p: &mut String, kind: &str, slot: &Slot) {
    let started: Vec<String> = slot
        .started
        .iter()
        .map(|(t, by)| format!("{t} (by {by})"))
        .collect();
    let _ = writeln!(p);
    let _ = writeln!(
        p,
        "/// The {kind} executor's spawns, in tasks.toml order. Started by other"
    );
    let _ = writeln!(p, "/// tasks' start code: [{}].", started.join(", "));
    let _ = writeln!(p, "macro_rules! {kind}_spawns {{");
    let _ = writeln!(p, "    ($start:ident) => {{");
    for t in &slot.spawns {
        let _ = writeln!(p, "        $start!({t});");
    }
    let _ = writeln!(p, "    }};");
    let _ = writeln!(p, "}}");
    let root = slot.root.as_ref().map_or_else(
        || "loop { ::core::future::pending::<()>().await }".to_string(),
        |r| format!("$start!({r})"),
    );
    let _ = writeln!(p);
    let _ = writeln!(
        p,
        "/// The {kind} executor's root, awaited after its spawns."
    );
    let _ = writeln!(p, "macro_rules! {kind}_root {{");
    let _ = writeln!(p, "    ($start:ident) => {{");
    let _ = writeln!(p, "        {root}");
    let _ = writeln!(p, "    }};");
    let _ = writeln!(p, "}}");
}

/// Lints the board file and returns it.
fn board_def(dir: &Path, path: &Path) -> BoardDef {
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
    board
}
