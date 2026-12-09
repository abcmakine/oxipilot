// SPDX-License-Identifier: BSD-3-Clause
//! The M4 image's build (ADR-0031 P8a, P8b, P8c).
//!
//! The link layout: code at the M4's boot address (bank 2, 0x08100000,
//! slot B's sectors 8..13), data in SRAM4 above the shared part, the shared
//! part itself (`.oxi_shared`, embassy's `SharedData`) at SRAM4's start,
//! where the M7 image puts it too (`crates/firmware/build.rs`,
//! `with_shared`); the board image's address (`__oxi_board_image`, for
//! `platform_embassy::board`) from the MCU table's layout, as the M7's.
//!
//! The topics (P8b): the same join as the M7's build (`tasks.toml`, the
//! MCU table's cores, the board's `[placement]`), written for this image
//! (`OUT_DIR/topics.rs`, with the `Shm` layout every image agrees on), and
//! the cfgs the shared sources read: `oxi_shm`, `oxi_shm_topic = "<name>"`
//! per crossing topic, `oxi_core_time_shared` (this image's clock is the
//! control core's time word). The board file is `OXI_BOARD`; without it
//! the one board whose placement puts a task on this core today.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use oxi_board::placement;

/// The board file without `OXI_BOARD` (the only `[placement]` with an M4
/// task, ADR-0031 P8b).
const DEFAULT_BOARD: &str = "boards/cube-orange-plus.toml";
/// The core this image runs on, without `OXI_CORE`.
const DEFAULT_CORE: &str = "m4";

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let root = dir.join("../..");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=OXI_BOARD");
    println!("cargo:rerun-if-env-changed=OXI_CORE");
    let board_path = match env::var("OXI_BOARD") {
        Ok(p) if !p.is_empty() => {
            let p = PathBuf::from(p);
            if p.is_absolute() { p } else { root.join(p) }
        }
        _ => root.join(DEFAULT_BOARD),
    };
    let tasks_path = root.join("crates/firmware/tasks.toml");
    println!("cargo:rerun-if-changed={}", board_path.display());
    println!("cargo:rerun-if-changed={}", tasks_path.display());
    let board = oxi_board::board::parse(&read(&board_path))
        .unwrap_or_else(|e| panic!("{}: {e}", board_path.display()));
    let mcu_path = root.join(format!("mcu/{}.toml", board.board.mcu));
    println!("cargo:rerun-if-changed={}", mcu_path.display());
    let mcu = oxi_board::mcu::load(&mcu_path).unwrap_or_else(|e| panic!("{e}"));

    let tasks = placement::TaskManifest::parse(&read(&tasks_path))
        .unwrap_or_else(|e| panic!("tasks.toml: {e}"));
    let mut report = oxi_board::lint::Report::default();
    let Some(plan) = placement::lint(Some(&board), &mcu, &tasks, &mut report) else {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!(
            "task placement rejected ({}):\n{}",
            board_path.display(),
            all.join("\n")
        );
    };
    let core_id = env::var("OXI_CORE")
        .ok()
        .filter(|c| !c.is_empty())
        .unwrap_or_else(|| DEFAULT_CORE.to_string());
    let core = plan
        .cores
        .iter()
        .find(|c| c.id == core_id)
        .unwrap_or_else(|| {
            panic!(
                "OXI_CORE={core_id}: mcu/{}.toml has no such core",
                board.board.mcu
            )
        });
    assert!(
        core.image != plan.control_image,
        "core {core_id} is in the control core's image; this crate builds the second image"
    );
    let image = core.image;
    let names: Vec<String> = plan
        .topics
        .iter()
        .map(|t| format!("\"{}\"", t.name))
        .collect();
    println!("cargo::rustc-check-cfg=cfg(oxi_shm)");
    println!("cargo::rustc-check-cfg=cfg(oxi_core_time_shared)");
    println!(
        "cargo::rustc-check-cfg=cfg(oxi_shm_topic, values({}))",
        names.join(", ")
    );
    println!("cargo::rustc-cfg=oxi_core_time_shared");
    let crossing: Vec<&placement::TopicPlan> = plan
        .topics
        .iter()
        .filter(|t| t.lane == placement::TopicLane::Shm && t.images.contains(&image))
        .collect();
    if !crossing.is_empty() {
        println!("cargo::rustc-cfg=oxi_shm");
    }
    for t in &crossing {
        println!("cargo::rustc-cfg=oxi_shm_topic=\"{}\"", t.name);
    }
    // The tasks this image starts: GNSS (P8b) and the compass (P8c) so far
    // (`src/main_m4.rs`), each under its cfg.
    let placed: Vec<&String> = core.io.spawns.iter().chain(core.io.root.iter()).collect();
    assert!(
        placed.iter().all(|t| matches!(t.as_str(), "gnss" | "mag"))
            && core.nn.spawns.is_empty()
            && core.thread.is_empty(),
        "core {core_id}: the M4 image starts only the gnss and mag tasks so far; the placement puts {placed:?} there"
    );
    println!("cargo::rustc-check-cfg=cfg(oxi_m4_gnss)");
    println!("cargo::rustc-check-cfg=cfg(oxi_m4_mag)");
    for (task, cfg) in [("gnss", "oxi_m4_gnss"), ("mag", "oxi_m4_mag")] {
        if placed.iter().any(|t| t.as_str() == task) {
            println!("cargo::rustc-cfg={cfg}");
        }
    }
    // The family the shared sources branch on (`src/mag.rs`): this image
    // runs on an H7.
    println!("cargo::rustc-check-cfg=cfg(oxi_family, values(\"stm32f4\", \"stm32h7\", \"k3\"))");
    println!("cargo::rustc-cfg=oxi_family=\"stm32h7\"");
    let body = placement::topics_rs_with(&plan, image, Some("crate::remote::Remote"))
        .unwrap_or_else(|e| panic!("topic types: {e}"));
    fs::write(
        out.join("topics.rs"),
        format!(
            "// Generated by crates/firmware-m4/build.rs from tasks.toml and the [placement] of {}, image {image}. Do not edit.\n{body}",
            board_path.display()
        ),
    )
    .expect("write topics.rs");

    let link = oxi_board::layout::firmware_link(&mcu, Some(&board))
        .unwrap_or_else(|e| panic!("mcu/{}.toml: {e}", board.board.mcu))
        .unwrap_or_else(|| panic!("mcu/{}.toml: no boot layout", board.board.mcu));
    let memory = format!(
        "\
/* Generated by crates/firmware-m4/build.rs. Do not edit. */
MEMORY
{{
  FLASH  : ORIGIN = 0x08100000, LENGTH = 0xC0000  /* bank 2, sectors 8..13 */
  SHARED : ORIGIN = 0x38000000, LENGTH = 0x4000   /* SRAM4: both images */
  RAM    : ORIGIN = 0x38004000, LENGTH = 0xC000   /* SRAM4: the M4's own */
}}
SECTIONS
{{
  .oxi_shared 0x38000000 (NOLOAD) : ALIGN(8)
  {{
    KEEP(*(.oxi_shared .oxi_shared.*));
  }} > SHARED
}}
INSERT BEFORE .bss;
ASSERT(ADDR(.oxi_shared) == 0x38000000, \"the shared section moved\");
OXI_SHARED_DATA = ORIGIN(SHARED);
__oxi_board_image = {:#010x};
",
        link.board_image
    );
    fs::write(out.join("memory.x"), memory).expect("write memory.x");
    println!("cargo:rustc-link-search={}", out.display());
}

fn read(p: &Path) -> String {
    fs::read_to_string(p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}
