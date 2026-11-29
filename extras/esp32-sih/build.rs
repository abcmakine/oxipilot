// SPDX-License-Identifier: BSD-3-Clause
//! Puts `ld/` on the linker's search path, so that esp-hal's linker script
//! finds `rwtext_hook.x` (the core's hot path in IRAM). The host build does
//! not use it.

fn main() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("ld");
    println!("cargo:rustc-link-search={}", dir.display());
    println!("cargo:rerun-if-changed=ld/rwtext_hook.x");
}
