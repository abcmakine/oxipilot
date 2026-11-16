// SPDX-License-Identifier: GPL-3.0-or-later
//! Generates the driver enums from `manifest.toml` (ADR-0007).

#[path = "build/gen.rs"]
mod generator;

use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;

fn main() -> ExitCode {
    println!("cargo::rerun-if-changed=manifest.toml");
    println!("cargo::rerun-if-changed=build/gen.rs");

    let feature = |f: &str| env::var_os(format!("CARGO_FEATURE_{f}")).is_some();
    let max_tier = generator::selected_tier(feature("TIER0"), feature("TIER1"));

    let manifest = match fs::read_to_string("manifest.toml") {
        Ok(m) => m,
        Err(e) => {
            println!("cargo::error=could not read manifest.toml: {e}");
            return ExitCode::FAILURE;
        }
    };
    let code = match generator::generate(&manifest, max_tier) {
        Ok(c) => c,
        Err(e) => {
            println!("cargo::error={e}");
            return ExitCode::FAILURE;
        }
    };
    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo provides OUT_DIR"));
    if let Err(e) = fs::write(out.join("devices.rs"), code) {
        println!("cargo::error=could not write devices.rs: {e}");
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}
