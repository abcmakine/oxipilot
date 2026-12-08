// SPDX-License-Identifier: BSD-3-Clause
//! Link arguments of the K3 image (ADR-0059).
//!
//! `aarch32-rt`'s `link.x` includes the `memory.x` that embassy-k3's build
//! script writes from its core layout (the TCMs and the remoteproc
//! carve-out; `mcu/am67a.toml` lists the same regions). Linux's remoteproc
//! needs a boot address aligned to 1 MiB, so the ELF's entry is the vector
//! table at ATCM 0.
//!
//! The board file (OXI_BOARD), the task placement and the generated
//! layout of crates/firmware's build.rs come with the loop: todo(K2).

fn main() {
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=--entry=_vector_table");
    println!("cargo:rerun-if-changed=build.rs");
}
