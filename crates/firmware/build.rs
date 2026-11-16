// SPDX-License-Identifier: GPL-3.0-or-later
//! Makes the firmware relink when memory.x changes.
fn main() {
    println!("cargo:rustc-link-search={}", env!("CARGO_MANIFEST_DIR"));
    println!("cargo:rerun-if-changed=memory.x");
}
