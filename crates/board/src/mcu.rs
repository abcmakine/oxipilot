// SPDX-License-Identifier: BSD-3-Clause
//! MCU capability table schema (`mcu/*.toml`).
//!
//! The table is extracted once from the manufacturer's documents (clean-room
//! policy: it is not copied from another autopilot project). Every entry
//! carries a `verified` flag; if it is not written, the entry counts as
//! **unverified**. Lint marks a board that uses an unverified entry with a
//! warning.

pub mod memory;
pub use memory::{Need, Offer, Placed, place};

mod boot;
mod clock;
mod cores;
mod dma;
mod flash;
mod periph;
mod pins;
mod regions;
mod table;

pub use boot::{BootLayoutDef, ROM_ENTRIES, ROM_PROTOCOLS, RomLoaderDef};
pub use clock::{ClockDef, KERNEL_CLOCKS, LinkDef};
pub use cores::{CoreDef, SharedRegion};
pub use dma::{DmaChoice, DmaRequest};
pub use flash::{FlashDef, FlashSector, ParamStoreDef, StoreSlot};
pub use periph::{DmaMux, EnableBit, MuxController, Periph, ResetFlags};
pub use pins::PinCaps;
pub use regions::MemoryRegion;
pub use table::{
    ARCH_VECTOR_TABLE_ALIGN, FAMILIES, McuDef, McuInfo, PlansDef, PowerDef, check_table, load,
    parse,
};

#[cfg(test)]
mod tests;
