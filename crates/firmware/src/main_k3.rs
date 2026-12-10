// SPDX-License-Identifier: BSD-3-Clause
//! Oxipilot firmware, the crate root of the TI K3 image (ADR-0059), built
//! from `crates/firmware-k3/Cargo.toml` (ADR-0059 Decision 5). It declares
//! the firmware's shared topic modules and the generated ones, and mounts
//! this image's own code, `targets/k3/`, as [`target`].
#![no_std]
#![no_main]
// todo(K4): the board's ports (RC, GNSS, VTX, syslink, OSD, battery,
// an external compass) are started in stage K4, as `targets/stm32/io.rs` starts them on the STM32;
// until then their set-up is compiled here and not called.
#![allow(dead_code, reason = "the board's ports start in stage K4")]

mod baro;
mod battery;
mod bdshot;
mod bench;
mod boot;
mod commands;
mod control;
mod escid;
mod gnss;
mod install;
mod link;
mod log;
mod mag;
mod mag_spi;
mod motors;
mod notices;
mod osd;
mod params;
mod plans;
mod ports;
mod rc;
mod sensors;
mod shared;
mod syslink;
mod telemetry;
mod version;
mod vtx;

/// What the firmware reads of its layout (`build.rs`): no parameter slots
/// yet, the plans' capacities, and no starter of ours.
mod layout {
    include!(concat!(env!("OUT_DIR"), "/layout.rs"));
}
/// The ground station's metadata of this image's board (ADR-0048 AO1),
/// written by `build.rs`.
mod metadata {
    include!(concat!(env!("OUT_DIR"), "/metadata.rs"));
}
/// The bus topics' types (ADR-0031 P4), written by `build.rs`.
#[allow(dead_code)] // every alias is written, not every subscriber is used
mod topic {
    include!(concat!(env!("OUT_DIR"), "/topics.rs"));
}
/// This image's own code (`targets/k3/`).
#[path = "targets/k3/mod.rs"]
mod target;
