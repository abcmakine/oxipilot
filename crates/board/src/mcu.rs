// SPDX-License-Identifier: Apache-2.0
//! MCU capability table schema (`mcu/*.toml`).
//!
//! The table is extracted once from the manufacturer's documents (clean-room
//! policy: it is not copied from another autopilot project). Every entry
//! carries a `verified` flag; if it is not written, the entry counts as
//! **unverified**. Lint marks a board that uses an unverified entry with a
//! warning.

use std::collections::BTreeMap;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use crate::DmaSlot;
use crate::placement::Placement;

/// A whole MCU table.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct McuDef {
    /// Identity and source.
    pub mcu: McuInfo,
    /// Pin name -> capabilities. A pin that is not in the table cannot be used on a board.
    #[serde(default)]
    pub pin: BTreeMap<String, PinCaps>,
    /// DMA request name (`spi1_rx`, `tim8_ch1`) -> places it can be bound to.
    #[serde(default)]
    pub dma: BTreeMap<String, DmaRequest>,
    /// The cores (`[[core]]`, ADR-0031), in the order the MCU file lists them.
    #[serde(default)]
    pub core: Vec<CoreDef>,
    /// What a board without `[placement]` gets (ADR-0031).
    #[serde(default)]
    pub placement_default: Option<Placement>,
    /// The memory region every image maps, for the bus's cross-image topics
    /// (`[shared]`, ADR-0031 P6). Only an MCU whose cores run more than one
    /// image needs it.
    #[serde(default)]
    pub shared: Option<SharedRegion>,
}

/// The `[shared]` section: one region of RAM every image of the MCU reaches
/// at the same address. The bus's `Shm` topics are laid out in it from its
/// start (`oxi_board::placement::ShmPlan`); the linker keeps it out of
/// every image's other sections.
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
    /// Whether a core's data cache may hold it. The `Shm` lane needs every
    /// image to see the other's stores, so a cacheable region is refused
    /// until cache maintenance exists; the platform marks it non-cacheable
    /// (on the H7, the M7's MPU) at boot.
    #[serde(default)]
    pub cacheable: bool,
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
}

/// The `[mcu]` section.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct McuInfo {
    /// The name boards write in their `board.mcu` field.
    pub name: String,
    /// The document(s) the data was extracted from.
    pub source: String,
    /// The MCU's UARTs can invert their signals by themselves (STM32F7/H7:
    /// yes; STM32F4: no). Decides whether SBUS needs an inverter pad.
    #[serde(default)]
    pub uart_invert: bool,
    /// DMA controllers whose peripheral port reaches the GPIO ports, so a
    /// timer-paced stream can copy a port's input register to memory
    /// (bidirectional DShot capture, ADR-0025; STM32F4: DMA2 only). Empty:
    /// the MCU table does not say, and no board gets the capture.
    #[serde(default)]
    pub gpio_dma: Vec<u8>,
}

/// Capabilities of a pin.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PinCaps {
    /// Alternate function: signal name (`spi1_sck`, `tim3_ch1`) -> AF number.
    /// An empty table: the pin can only be used as GPIO.
    #[serde(default)]
    pub af: BTreeMap<String, u8>,
    /// ADC input channel of the pin (`ADC123_IN11` -> 11), when it has one.
    #[serde(default)]
    pub adc: Option<u8>,
    /// Whether the entry was compared line by line with the source document.
    #[serde(default)]
    pub verified: bool,
}

/// Options of a DMA request.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DmaRequest {
    /// Options; lint looks for a conflict-free one among them.
    pub options: Vec<DmaSlot>,
    /// Whether the entry was compared line by line with the source document.
    #[serde(default)]
    pub verified: bool,
}

/// MCU table from TOML text.
pub fn parse(text: &str) -> Result<McuDef, toml::de::Error> {
    toml::from_str(text)
}
