// SPDX-License-Identifier: BSD-3-Clause
//! Build script of the K3 image (ADR-0059).
//!
//! - Links with `aarch32-rt`'s `link.x`, which includes the `memory.x`
//!   embassy-k3 writes (the TCMs and the remoteproc carve-out;
//!   `mcu/am67a.toml` lists the same regions); the ELF's entry is the
//!   vector table at ATCM 0 (remoteproc needs a 1 MiB aligned boot address).
//! - The board file (`OXI_BOARD`, default `boards/gemstone-o1.toml`) is
//!   linted as boardlint does and its board image built; the image is
//!   linked into the firmware (`OUT_DIR/board_image.rs`), because the R5F
//!   has no flash slot a board image could be written to apart from the
//!   image Linux loads.
//! - `OUT_DIR/topics.rs`: the bus topics' types from `tasks.toml` and the
//!   placement (as crates/firmware's build.rs writes them).
//! - `OUT_DIR/version.rs`: the version and the git commit.
//! - `OUT_DIR/layout.rs`: what the shared modules read of the firmware's
//!   layout: no parameter slots (ADR-0059 Decision 8, stage K4), the
//!   plans' capacities, and no starter of ours (Linux's remoteproc).
//! - `OUT_DIR/metadata/` and `OUT_DIR/metadata.rs`: the ground station's
//!   metadata of the board (as crates/firmware's build.rs writes them).
//! - `cfg(oxi_family = "k3")` for the shared modules' family files.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use oxi_board::placement;

/// The board without `OXI_BOARD`.
const DEFAULT_BOARD: &str = "../../boards/gemstone-o1.toml";

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let root = dir.join("../..");
    let fw = root.join("crates/firmware");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=--entry=_vector_table");
    println!("cargo:rustc-link-arg-bins=--defsym=__oxi_board_image=OXI_BOARD_IMAGE");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=OXI_BOARD");
    println!("cargo::rustc-check-cfg=cfg(oxi_family, values(\"stm32f4\", \"stm32h7\", \"k3\"))");
    println!("cargo::rustc-cfg=oxi_family=\"k3\"");
    // The STM32 builds' optional cfgs, read by the shared modules.
    println!("cargo::rustc-check-cfg=cfg(oxi_traffic)");

    let board_path = match env::var("OXI_BOARD") {
        Ok(p) if !p.is_empty() => {
            let p = PathBuf::from(p);
            if p.is_absolute() { p } else { dir.join(p) }
        }
        _ => dir.join(DEFAULT_BOARD),
    };
    println!("cargo:rerun-if-changed={}", board_path.display());
    let board = oxi_board::board::parse(&read(&board_path))
        .unwrap_or_else(|e| panic!("{}: {e}", board_path.display()));
    let mcu_path = root.join(format!("mcu/{}.toml", board.board.mcu));
    println!("cargo:rerun-if-changed={}", mcu_path.display());
    let mcu = oxi_board::mcu::load(&mcu_path).unwrap_or_else(|e| panic!("{e}"));
    assert_eq!(
        mcu.mcu.family.as_deref(),
        Some("k3"),
        "{}: this firmware is the K3 family's",
        board_path.display()
    );
    let target = env::var("TARGET").expect("TARGET");
    assert!(
        mcu.core.iter().any(|c| c.control && c.target == target),
        "mcu/{}.toml: no control core built for {target}",
        mcu.mcu.name
    );
    let drivers =
        oxi_board::drivers::DriverCatalog::parse(&read(&root.join("crates/drivers/manifest.toml")))
            .expect("driver manifest");
    let report = oxi_board::lint::lint(&board, &mcu, &drivers);
    if report.has_errors() {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!(
            "{}: rejected by boardlint:\n{}",
            board_path.display(),
            all.join("\n")
        );
    }
    write_board_image(&out, &board, &mcu, &report);
    write_topics(&fw, &out, &board, &mcu);
    write_version(&out);
    write_layout(&out, &mcu);
    write_metadata(&out, &board, &mcu, &report);
}

/// The layout constants the shared modules read (crates/firmware's
/// build.rs writes the STM32 ones from the flash layout).
fn write_layout(out: &Path, mcu: &oxi_board::mcu::McuDef) {
    let plans = mcu.plans.unwrap_or(oxi_board::mcu::PlansDef {
        mission: 0,
        fence: 0,
        rally: 0,
    });
    fs::write(
        out.join("layout.rs"),
        format!(
            "/// The board file's `board.app_offset`: none on this family (no flash).\n\
             pub const APP_OFFSET: usize = 0;\n\
             /// What starts this firmware: Linux's remoteproc, no loader of ours.\n\
             pub const STARTER: crate::Starter = crate::Starter::Direct;\n\
             /// The chip's ROM loader: none the R5F can jump to.\n\
             pub const ROM_LOADER: Option<u32> = None;\n\
             /// No parameter store yet (ADR-0059 Decision 8, stage K4).\n\
             pub const PARAM_SLOTS: [platform_embassy::param_flash::Sector; 2] =\n    \
             [platform_embassy::param_flash::Sector {{ number: 0, origin: 0, length: 0 }}; 2];\n\
             /// Mission items the vehicle takes (MCU table `[plans] mission`).\n\
             pub const PLAN_MISSION: usize = {};\n\
             /// Fence items the vehicle takes (`[plans] fence`).\n\
             pub const PLAN_FENCE: usize = {};\n\
             /// Rally points the vehicle takes (`[plans] rally`).\n\
             pub const PLAN_RALLY: usize = {};\n",
            plans.mission, plans.fence, plans.rally
        ),
    )
    .expect("write layout.rs");
}

/// The ground station's metadata of the board (ADR-0048 AO1), as
/// crates/firmware's build.rs writes it.
fn write_metadata(
    out: &Path,
    board: &oxi_board::board::BoardDef,
    mcu: &oxi_board::mcu::McuDef,
    report: &oxi_board::lint::Report,
) {
    let m = oxi_board::metadata::for_board(board, mcu, report)
        .unwrap_or_else(|e| panic!("metadata: {e}"));
    let files = out.join("metadata");
    fs::create_dir_all(&files).expect("metadata dir");
    fs::write(files.join(oxi_board::metadata::GENERAL_URI), &m.general).expect("general.json");
    fs::write(files.join(oxi_board::metadata::ACTUATORS_URI), &m.actuators)
        .expect("actuators.json");
    fs::write(
        out.join("metadata.rs"),
        format!(
            "// Generated by build.rs from {}. Do not edit.\n\
             /// CRC-32 of the general metadata file (`COMPONENT_METADATA`).\n\
             pub const GENERAL_CRC: u32 = {:#010x};\n\
             /// The general metadata file's URI.\n\
             pub const GENERAL_URI: &str = \"{}\";\n",
            board.board.uid,
            m.general_crc,
            oxi_board::metadata::GENERAL_URI
        ),
    )
    .expect("write metadata.rs");
}

fn read(p: &Path) -> String {
    fs::read_to_string(p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

/// The board image, padded with the erased-flash value to the size the
/// platform layer reads (`platform_embassy::board::IMAGE_MAX`, 2048 B).
fn write_board_image(
    out: &Path,
    board: &oxi_board::board::BoardDef,
    mcu: &oxi_board::mcu::McuDef,
    report: &oxi_board::lint::Report,
) {
    const IMAGE_MAX: usize = 2048;
    let mut img =
        oxi_board::image::build(board, mcu, report).unwrap_or_else(|e| panic!("board image: {e}"));
    assert!(img.len() <= IMAGE_MAX, "board image: {} bytes", img.len());
    img.resize(IMAGE_MAX, 0xFF);
    fs::write(
        out.join("board_image.rs"),
        format!(
            "/// The board image of `{}` (built by build.rs).\n\
             pub(crate) const BYTES: [u8; {IMAGE_MAX}] = {img:?};\n",
            board.board.uid
        ),
    )
    .expect("write board_image.rs");
}

/// The topic types of the control core's image (`tasks.toml`, the
/// placement of the board or its MCU's default).
fn write_topics(
    fw: &Path,
    out: &Path,
    board: &oxi_board::board::BoardDef,
    mcu: &oxi_board::mcu::McuDef,
) {
    let tasks_path = fw.join("tasks.toml");
    println!("cargo:rerun-if-changed={}", tasks_path.display());
    let tasks = placement::TaskManifest::parse(&read(&tasks_path))
        .unwrap_or_else(|e| panic!("tasks.toml: {e}"));
    let mut report = oxi_board::lint::Report::default();
    let Some(plan) = placement::lint(Some(board), mcu, &tasks, &mut report) else {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!("task placement rejected:\n{}", all.join("\n"));
    };
    let image = plan.control_image;
    let body = placement::topics_rs(&plan, image).unwrap_or_else(|e| panic!("topics: {e}"));
    fs::write(
        out.join("topics.rs"),
        format!("// Generated by build.rs (K3, image {image}). Do not edit.\n{body}"),
    )
    .expect("write topics.rs");
}

/// The version (Cargo.toml) and the git commit, as crates/firmware's
/// build.rs writes them.
fn write_version(out: &Path) {
    let num = |k: &str| -> u8 {
        env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| panic!("{k} is not a number under 256"))
    };
    let (major, minor, patch) = (
        num("CARGO_PKG_VERSION_MAJOR"),
        num("CARGO_PKG_VERSION_MINOR"),
        num("CARGO_PKG_VERSION_PATCH"),
    );
    let hash = std::process::Command::new("git")
        .args(["rev-parse", "--short=8", "HEAD"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .filter(|h| !h.is_empty() && h.bytes().all(|b| b.is_ascii_hexdigit()))
        .unwrap_or_else(|| "unknown".to_string());
    let mut custom = [0u8; 8];
    for (d, s) in custom.iter_mut().zip(hash.bytes()) {
        *d = s;
    }
    fs::write(
        out.join("version.rs"),
        format!(
            "pub const MAJOR: u8 = {major};\npub const MINOR: u8 = {minor};\n\
             pub const PATCH: u8 = {patch};\n\
             pub const VERSION: &str = \"{major}.{minor}.{patch}\";\n\
             pub const BUILD: &str = \"{hash}\";\npub const HASH: [u8; 8] = {custom:?};\n"
        ),
    )
    .expect("write version.rs");
}
