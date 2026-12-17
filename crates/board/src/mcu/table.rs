// SPDX-License-Identifier: BSD-3-Clause
//! The table itself: `McuDef` and `[mcu]`, the small sections, the
//! lookups across sections, reading a table and its checks.

use std::collections::BTreeMap;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use serde::Deserialize;

use crate::placement::Placement;

use super::boot::{BootLayoutDef, RomLoaderDef, check_boot};
use super::clock::{ClockDef, LinkDef, check_clock_and_link};
use super::cores::{CoreDef, SharedRegion};
use super::dma::{DmaChoice, DmaRequest, check_dma_form};
use super::flash::{FlashDef, ParamStoreDef};
use super::periph::{DmaMux, Periph, ResetFlags, check_periph};
use super::pins::{PinCaps, check_pin_names};
use super::regions::{MemoryRegion, check_memory};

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
    /// The memory regions (`[[memory]]`, schema S1, ADR-0033), in address
    /// order as the file lists them. Empty: the table does not say.
    #[serde(default)]
    pub memory: Vec<MemoryRegion>,
    /// Peripherals of the modules both families share (`[periph.<name>]`,
    /// schema S1): base address, instance stride and RCC enable bit.
    #[serde(default)]
    pub periph: BTreeMap<String, Periph>,
    /// The reset-cause register and its flag bits (`[reset]`, schema S1).
    #[serde(default)]
    pub reset: Option<ResetFlags>,
    /// A DMA request multiplexer (`[dma_mux]`, schema S1): every stream of
    /// the pool takes any request by number. Absent: fixed slots
    /// (`[dma.*] options`, the STM32F4 form).
    #[serde(default)]
    pub dma_mux: Option<DmaMux>,
    /// The supply configurations the MCU's power block offers (`[power]`,
    /// schema S1). Absent: there is nothing to choose, and a board must
    /// not give `board.supply`.
    #[serde(default)]
    pub power: Option<PowerDef>,
    /// The clock tree the platform layer sets up (`[clock]`, ADR-0033
    /// BC7d). Absent: the family's code keeps its own numbers (the F4).
    #[serde(default)]
    pub clock: Option<ClockDef>,
    /// Which `[[memory]]` regions the linker uses (`[link]`, ADR-0033
    /// BC7d). Absent: the firmware links with its own `link/memory.x`.
    #[serde(default)]
    pub link: Option<LinkDef>,
    /// The chip's ROM loader (`[rom_loader]`, ADR-0042): first install and
    /// recovery.
    #[serde(default)]
    pub rom_loader: Option<RomLoaderDef>,
    /// OxiBoot's flash layout on this chip (`[boot_layout]`, ADR-0042 part
    /// 5), resolved and checked by [`crate::layout`].
    #[serde(default)]
    pub boot_layout: Option<BootLayoutDef>,
    /// What the chip can give a neural network (`[nn]`, ADR-0054 section
    /// 7); absent: nothing ([`crate::nn`]).
    #[serde(default)]
    pub nn: Option<crate::nn::NnBudget>,
    /// How many items each plan holds (`[plans]`, ADR-0057 NP1): the
    /// firmware's static storage for the mission, fence and rally plans.
    /// Absent: no plan is taken (every upload is refused for space).
    #[serde(default)]
    pub plans: Option<PlansDef>,
}

/// The `[plans]` section: the capacity of each plan, in items. The RAM
/// they take is the firmware's (three copies of the mission: the core's,
/// the one served to a ground station and the upload being received; two
/// of the fence and of the rally points), so the numbers are a budget
/// decision of the chip's RAM.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct PlansDef {
    /// Mission items (`MAV_MISSION_TYPE_MISSION`).
    pub mission: u16,
    /// Fence items: polygon vertices, circles, the return point.
    pub fence: u16,
    /// Rally points.
    pub rally: u16,
}

/// MCU families the platform layer has (or is getting) an implementation
/// for (ADR-0033 Decision 1): the value of `[mcu] family`.
pub const FAMILIES: &[&str] = &["stm32f4", "stm32h7", "esp32", "k3"];

/// The smallest vector-table alignment the ARMv7-M architecture allows
/// (`VTOR.TBLOFF` starts at bit 7); used when a table gives no
/// `vector_table_align`.
pub const ARCH_VECTOR_TABLE_ALIGN: u32 = 128;

/// The `[power]` section of an MCU table.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct PowerDef {
    /// The supply configurations the power block offers
    /// ([`crate::board::SUPPLIES`] names).
    pub supplies: Vec<String>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

impl McuDef {
    /// The vector-table alignment the table gives, else the
    /// architecture's minimum.
    #[must_use]
    pub fn vector_table_align(&self) -> u32 {
        self.mcu
            .vector_table_align
            .unwrap_or(ARCH_VECTOR_TABLE_ALIGN)
    }

    /// The table names its pins as pads (`MCU_PAD_034`) rather than GPIO
    /// port pins (`PA5`): every `[pin]` key is a name that is not of the
    /// port form (ADR-0059, the K3 family). A board pin is then any key of
    /// the table, and its image code is its index in the table's key order
    /// ([`McuDef::pin_code`]).
    #[must_use]
    pub fn named_pins(&self) -> bool {
        !self.pin.is_empty() && self.pin.keys().all(|k| crate::Pin::parse(k).is_none())
    }

    /// The image code of a pin the table knows: the port form's code
    /// ([`crate::image::pin_code`]) or, on a table of named pins, the pin's
    /// index in the table; `None` for a pin the table does not have.
    #[must_use]
    pub fn pin_code(&self, name: &str) -> Option<u8> {
        if self.named_pins() {
            let i = self.pin.keys().position(|k| k == name)?;
            u8::try_from(i).ok().filter(|&c| c != crate::image::NONE)
        } else {
            crate::Pin::parse(name).map(|p| crate::image::pin_code(Some(p)))
        }
    }

    /// Every place request `d` can be bound to: its fixed slots, or every
    /// stream of the multiplexer pool in pool order.
    #[must_use]
    pub fn dma_choices(&self, d: &DmaRequest) -> Vec<DmaChoice> {
        match (d.request, &self.dma_mux) {
            (Some(req), Some(mux)) => mux
                .pool
                .iter()
                .flat_map(|c| {
                    (0..c.streams).map(move |s| DmaChoice {
                        dma: c.dma,
                        stream: s,
                        line: req,
                        mux: true,
                    })
                })
                .collect(),
            _ => d
                .options
                .iter()
                .map(|s| DmaChoice {
                    dma: s.dma,
                    stream: s.stream,
                    line: s.channel,
                    mux: false,
                })
                .collect(),
        }
    }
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
    /// A file of facts this table shares with other members of its family
    /// (`family/stm32h7`: `mcu/family/stm32h7.toml`), read first; this
    /// file's values are laid over it ([`load`]; schema S1).
    #[serde(default)]
    pub extends: Option<String>,
    /// The family's platform implementation ([`FAMILIES`]; schema S1).
    #[serde(default)]
    pub family: Option<String>,
    /// The `embassy-stm32` chip feature the firmware is built with for
    /// this table (`stm32f405rg`; schema S1).
    #[serde(default)]
    pub embassy_chip: Option<String>,
    /// The vector table's alignment, bytes: its size rounded up to a power
    /// of two (VTOR; schema S1). Absent: [`ARCH_VECTOR_TABLE_ALIGN`].
    #[serde(default)]
    pub vector_table_align: Option<u32>,
    /// The device id the chip reports (DBGMCU IDCODE `DEV_ID`, bits 11:0;
    /// ADR-0042): OxiBoot and the host check a firmware's device-id TLV
    /// against it.
    #[serde(default)]
    pub dev_id: Option<u16>,
    /// Address of the register that holds [`McuInfo::dev_id`]. Absent with
    /// a `dev_id`: the chip has no such register and the id is the one its
    /// image format names (the ESP32's image chip id, ADR-0042 "ESP32
    /// family").
    #[serde(default)]
    pub dev_id_register: Option<u32>,
}

/// MCU table from TOML text.
pub fn parse(text: &str) -> Result<McuDef, toml::de::Error> {
    toml::from_str(text)
}

/// Reads the MCU table at `path`, with the family file its `[mcu] extends`
/// names (relative to the table's directory, `.toml` added) read first and
/// this file laid over it: a table merges key by key into the family's,
/// any other value (an array such as `[[core]]` or `[[memory]]` included)
/// replaces the family's. One level only: a family file extends nothing.
///
/// # Errors
/// An unreadable file, a TOML error, a family file that extends again, or
/// a merged table that is not an MCU table; the text names the file.
pub fn load(path: &std::path::Path) -> Result<McuDef, String> {
    fn read(path: &std::path::Path) -> Result<toml::Table, String> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| format!("MCU table {} unreadable: {e}", path.display()))?;
        text.parse::<toml::Table>().map_err(|e| {
            format!(
                "MCU table {} is corrupt: {}",
                path.display(),
                e.to_string().trim_end()
            )
        })
    }
    fn merge(base: &mut toml::Table, over: toml::Table) {
        for (k, v) in over {
            match (base.get_mut(&k), v) {
                (Some(toml::Value::Table(b)), toml::Value::Table(o)) => merge(b, o),
                (_, v) => {
                    base.insert(k, v);
                }
            }
        }
    }
    let extends = |t: &toml::Table| {
        t.get("mcu")
            .and_then(|m| m.get("extends"))
            .and_then(toml::Value::as_str)
            .map(str::to_string)
    };
    let own = read(path)?;
    let table = match extends(&own) {
        None => own,
        Some(name) => {
            let fpath = path
                .parent()
                .unwrap_or(std::path::Path::new("."))
                .join(format!("{name}.toml"));
            let mut base = read(&fpath)?;
            if extends(&base).is_some() {
                return Err(format!(
                    "MCU table {}: family file {} extends another (one level only)",
                    path.display(),
                    fpath.display()
                ));
            }
            merge(&mut base, own);
            base
        }
    };
    toml::Value::Table(table).try_into::<McuDef>().map_err(|e| {
        format!(
            "MCU table {} is corrupt: {}",
            path.display(),
            e.to_string().trim_end()
        )
    })
}

/// The schema-S1 checks of a table on its own (ADR-0033): what boardlint
/// reports, prefixed with the table's file name, for every board on it.
#[must_use]
pub fn check_table(mcu: &McuDef) -> Vec<String> {
    let mut e = Vec::new();
    let info = &mcu.mcu;
    if let Some(f) = &info.family
        && !FAMILIES.contains(&f.as_str())
    {
        e.push(format!(
            "[mcu] family = \"{f}\": unknown family (known: {})",
            FAMILIES.join(", ")
        ));
    }
    if let Some(c) = &info.embassy_chip
        && (c.is_empty()
            || !c
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-'))
    {
        e.push(format!(
            "[mcu] embassy_chip = \"{c}\": an embassy-stm32 feature name (lowercase, digits, '-')"
        ));
    }
    if let Some(a) = info.vector_table_align
        && (!a.is_power_of_two() || a < ARCH_VECTOR_TABLE_ALIGN)
    {
        e.push(format!(
            "[mcu] vector_table_align = {a}: a power of two of at least {ARCH_VECTOR_TABLE_ALIGN}"
        ));
    }
    check_pin_names(mcu, &mut e);
    check_memory(mcu, &mut e);
    check_periph(mcu, &mut e);
    check_clock_and_link(mcu, &mut e);
    if let Some(r) = &mcu.reset {
        if r.register % 4 != 0 {
            e.push(format!(
                "[reset] register = {:#x}: not word aligned",
                r.register
            ));
        }
        let mut seen: BTreeMap<u8, &str> = BTreeMap::new();
        for (n, b) in r.bits() {
            if b > 31 {
                e.push(format!("[reset] {n} = {b}: a bit of a 32-bit register"));
            } else if let Some(first) = seen.insert(b, n) {
                e.push(format!("[reset] {n} = {b}: the same bit as {first}"));
            }
        }
    }
    check_dma_form(mcu, &mut e);
    check_boot(mcu, &mut e);
    if let Some(p) = &mcu.power {
        for s in &p.supplies {
            if !crate::board::SUPPLIES.contains(&s.as_str()) {
                e.push(format!(
                    "[power] supplies: \"{s}\" is not a supply configuration (known: {})",
                    crate::board::SUPPLIES.join(", ")
                ));
            }
        }
        if p.supplies.is_empty() {
            e.push("[power] supplies: empty".into());
        }
    }
    e
}
