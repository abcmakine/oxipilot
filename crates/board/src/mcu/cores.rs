// SPDX-License-Identifier: BSD-3-Clause
//! The processor cores and the shared region.

use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

/// The `[shared]` section: one region of RAM every image of the MCU reaches
/// at the same address. Its first `hal_bytes` hold the HAL's own cross-core
/// record; the bus's `Shm` topics are laid out after them
/// (`oxi_board::placement::ShmPlan`); the linker keeps it out of every
/// image's other sections.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct SharedRegion {
    /// The name of the region (a linker memory region name: upper case,
    /// digits, `_`), e.g. `SRAM4`.
    pub region: String,
    /// Its first byte, word aligned.
    pub origin: u32,
    /// Its length in bytes, a whole number of words.
    pub length: u32,
    /// Bytes at the region's start kept for the HAL's own cross-core
    /// record (on the H757, embassy's `SharedData` and a few HAL words),
    /// outside the bus's layout: the bus starts at `origin + hal_bytes`.
    /// Word aligned and below `length`; 0 (the default) gives the bus the
    /// whole region.
    #[serde(default)]
    pub hal_bytes: u32,
    /// Whether a core's data cache may hold it. The `Shm` lane needs every
    /// image to see the other's stores, so a cacheable region is refused
    /// until cache maintenance exists; the platform marks it non-cacheable
    /// (on the H7, the M7's MPU) at boot.
    #[serde(default)]
    pub cacheable: bool,
}

impl SharedRegion {
    /// The first byte of the bus's part: after the HAL's record.
    pub fn bus_origin(&self) -> u32 {
        self.origin.saturating_add(self.hal_bytes)
    }

    /// The bytes of the bus's part: the region less the HAL's record
    /// (0 if the record does not fit, which the lint refuses).
    pub fn bus_length(&self) -> u32 {
        self.length.saturating_sub(self.hal_bytes)
    }
}

/// One `[[core]]` entry: a processor core of the MCU.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CoreDef {
    /// The name placements use (`m4`, `m7`).
    pub id: String,
    /// The Rust target the core's image is built for.
    pub target: String,
    /// The image (build) the core runs: cores of one image share one
    /// binary, cores of different images are separate builds.
    pub image: u8,
    /// The core may host the control interrupt.
    #[serde(default)]
    pub control: bool,
    /// Interrupts free to pend the core's interrupt executors (vectors of
    /// peripherals whose drivers take no interrupt), in order of use.
    #[serde(default)]
    pub swi: Vec<String>,
    /// The peripheral classes the core reaches
    /// ([`crate::placement::PERIPHERAL_CLASSES`]); absent: all of them.
    #[serde(default)]
    pub peripherals: Option<Vec<String>>,
    /// The rustup toolchain the target needs when the pinned one cannot
    /// build it (`esp` for an Xtensa core, ADR-0049); absent: the pinned
    /// toolchain. A gate skips a table whose toolchain is not installed.
    #[serde(default)]
    pub toolchain: Option<String>,
}
