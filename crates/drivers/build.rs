// SPDX-License-Identifier: BSD-3-Clause
//! Generates the driver enums from `manifest.toml` (ADR-0007) for the
//! drivers the board file selects (ADR-0047 DM2).
//!
//! A bare-metal build compiles the IMU, barometer and compass chips of the
//! board named by `OXI_BOARD` (a path, relative to `crates/firmware` as the
//! firmware's own build script reads it, or absolute; without it the
//! firmware's default board, `boards/geprc-f405-hd.toml`): the `type` and
//! `alternatives` of its `[sensor.*]` entries and the chips of the sets in
//! its `[drivers] external`. A host build (tests, simulator, replay)
//! compiles every driver. Each compiled id is also `cfg(oxi_driver = "id")`.

#[path = "build/gen.rs"]
mod generator;

use std::collections::BTreeSet;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

/// The firmware's default board (its build without `OXI_BOARD`).
const DEFAULT_BOARD: &str = "../../boards/geprc-f405-hd.toml";

fn main() -> ExitCode {
    println!("cargo::rerun-if-changed=manifest.toml");
    println!("cargo::rerun-if-changed=build/gen.rs");
    println!("cargo::rerun-if-env-changed=OXI_BOARD");

    let manifest = match fs::read_to_string("manifest.toml") {
        Ok(m) => m,
        Err(e) => {
            println!("cargo::error=could not read manifest.toml: {e}");
            return ExitCode::FAILURE;
        }
    };
    let bare_metal = env::var("CARGO_CFG_TARGET_OS").is_ok_and(|os| os == "none");
    let selected = if bare_metal {
        match board_chips(&manifest) {
            Ok(s) => Some(s),
            Err(e) => {
                println!("cargo::error={e}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        None
    };
    let generated = match generator::generate(&manifest, selected.as_ref()) {
        Ok(c) => c,
        Err(e) => {
            println!("cargo::error={e}");
            return ExitCode::FAILURE;
        }
    };
    let values: Vec<String> = generated.all.iter().map(|id| format!("\"{id}\"")).collect();
    println!(
        "cargo::rustc-check-cfg=cfg(oxi_driver, values({}))",
        values.join(", ")
    );
    for id in &generated.compiled {
        println!("cargo::rustc-cfg=oxi_driver=\"{id}\"");
    }
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo provides OUT_DIR"));
    if let Err(e) = fs::write(out.join("devices.rs"), generated.code) {
        println!("cargo::error=could not write devices.rs: {e}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

/// The chip ids of the board file `OXI_BOARD` names (or the default board).
fn board_chips(manifest: &str) -> Result<BTreeSet<String>, String> {
    let dir = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").ok_or("no CARGO_MANIFEST_DIR")?);
    let given = env::var("OXI_BOARD").ok().filter(|p| !p.is_empty());
    let name = given.as_deref().unwrap_or(DEFAULT_BOARD);
    let path = if Path::new(name).is_absolute() {
        PathBuf::from(name)
    } else {
        dir.join("../firmware").join(name)
    };
    println!("cargo::rerun-if-changed={}", path.display());
    let text =
        fs::read_to_string(&path).map_err(|e| format!("OXI_BOARD {}: {e}", path.display()))?;
    let board =
        oxi_board::board::parse(&text).map_err(|e| format!("OXI_BOARD {}: {e}", path.display()))?;
    let catalog = oxi_board::drivers::DriverCatalog::parse(manifest)
        .map_err(|e| format!("manifest.toml: {e}"))?;
    oxi_board::drivers::image_chips(&board, &catalog)
        .map_err(|e| format!("OXI_BOARD {}: {e}", path.display()))
}
