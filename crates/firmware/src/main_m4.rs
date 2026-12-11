// SPDX-License-Identifier: BSD-3-Clause
//! The crate root of the Cortex-M4 image of a two-core STM32H7 (ADR-0031
//! P8), built from `crates/firmware-m4/Cargo.toml`. It declares the shared
//! modules this image compiles and mounts its own code, `targets/m4/`, as
//! [`target`].
#![no_std]
#![no_main]

#[allow(dead_code, reason = "the M7's readers are compiled here too")]
mod gnss;
/// This image's own code (`targets/m4/`).
#[path = "targets/m4/mod.rs"]
mod target;

/// The bus topics of this image (ADR-0031 P8b), written by
/// `crates/firmware-m4/build.rs` from the same join as the M7's.
#[allow(dead_code, reason = "every alias is written, not every one is used")]
mod topic {
    include!(concat!(env!("OUT_DIR"), "/topics.rs"));
}
