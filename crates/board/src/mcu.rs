// SPDX-License-Identifier: Apache-2.0
//! MCU capability table schema (`mcu/*.toml`).
//!
//! The table is extracted once from the manufacturer's documents (clean-room
//! policy: it is not copied from another autopilot project). Every entry
//! carries a `verified` flag; if it is not written, the entry counts as
//! **unverified**. Lint marks a board that uses an unverified entry with a
//! warning.

use std::collections::BTreeMap;
use std::format;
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
    /// The flash's erase sectors (`[flash]`, ADR-0034).
    #[serde(default)]
    pub flash: Option<FlashDef>,
    /// Which sectors hold the parameter store (`[param_store]`, ADR-0034).
    #[serde(default)]
    pub param_store: Option<ParamStoreDef>,
}

/// The `[flash]` section: the on-chip flash as erase sectors.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct FlashDef {
    /// Every sector in order; its index in this list is its number for
    /// the erase command.
    pub sectors: Vec<FlashSector>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// One erase sector.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct FlashSector {
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
}

/// The `[param_store]` section: the two slots of the power-safe store.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ParamStoreDef {
    /// Sector numbers, slot 0 first. Slot 0 is where an older single-slot
    /// store is looked for.
    pub sectors: Vec<u8>,
}

/// A parameter store slot: its sector number, origin and length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StoreSlot {
    /// Sector number (erase command).
    pub sector: u8,
    /// First byte's address.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
}

impl McuDef {
    /// The two slots of `[param_store]`, checked against `[flash]`: two
    /// different sectors that exist.
    ///
    /// # Errors
    /// A missing section, not exactly two sectors, a repeated or unknown
    /// sector.
    pub fn param_slots(&self) -> Result<[StoreSlot; 2], String> {
        let flash = self.flash.as_ref().ok_or("no [flash] section")?;
        let store = self
            .param_store
            .as_ref()
            .ok_or("no [param_store] section")?;
        let [a, b] = store.sectors[..] else {
            return Err(format!(
                "[param_store] sectors: {} given, two are needed",
                store.sectors.len()
            ));
        };
        if a == b {
            return Err(format!("[param_store] sectors: sector {a} twice"));
        }
        let slot = |n: u8| -> Result<StoreSlot, String> {
            let s = flash
                .sectors
                .get(usize::from(n))
                .ok_or_else(|| format!("[param_store] sectors: no sector {n} in [flash]"))?;
            Ok(StoreSlot {
                sector: n,
                origin: s.origin,
                length: s.length,
            })
        };
        Ok([slot(a)?, slot(b)?])
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    const MIN: &str = "[mcu]\nname = \"x\"\nsource = \"test\"\n";
    const FLASH: &str = "[flash]\nsectors = [{ origin = 0x1000, length = 0x100 }, \
                         { origin = 0x1100, length = 0x100 }, { origin = 0x1200, length = 0x200 }]\n";

    fn slots(store: &str) -> Result<[StoreSlot; 2], String> {
        parse(&format!("{MIN}{FLASH}{store}"))
            .unwrap()
            .param_slots()
    }

    #[test]
    fn the_f405_store_is_sectors_10_and_9() {
        let m = parse(include_str!("../../../mcu/stm32f405.toml")).unwrap();
        let s = m.param_slots().unwrap();
        assert_eq!(
            s,
            [
                StoreSlot {
                    sector: 10,
                    origin: 0x080C_0000,
                    length: 0x2_0000
                },
                StoreSlot {
                    sector: 9,
                    origin: 0x080A_0000,
                    length: 0x2_0000
                },
            ]
        );
        let f = m.flash.unwrap();
        assert_eq!(f.sectors.len(), 12);
        assert_eq!(f.sectors.iter().map(|s| s.length).sum::<u32>(), 1024 * 1024);
        assert!(
            f.sectors
                .windows(2)
                .all(|w| w[0].origin + w[0].length == w[1].origin),
            "sectors follow each other"
        );
    }

    #[test]
    fn slots_come_from_the_sector_list() {
        let s = slots("[param_store]\nsectors = [2, 0]\n").unwrap();
        assert_eq!((s[0].origin, s[0].length, s[1].sector), (0x1200, 0x200, 0));
    }

    #[test]
    fn a_bad_store_section_is_refused() {
        assert!(slots("[param_store]\nsectors = [1]\n").is_err());
        assert!(slots("[param_store]\nsectors = [1, 1]\n").is_err());
        assert!(slots("[param_store]\nsectors = [1, 3]\n").is_err());
        assert!(slots("").is_err());
        assert!(parse(MIN).unwrap().param_slots().is_err());
    }
}
