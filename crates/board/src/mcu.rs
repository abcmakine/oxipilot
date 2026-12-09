// SPDX-License-Identifier: BSD-3-Clause
//! MCU capability table schema (`mcu/*.toml`).
//!
//! The table is extracted once from the manufacturer's documents (clean-room
//! policy: it is not copied from another autopilot project). Every entry
//! carries a `verified` flag; if it is not written, the entry counts as
//! **unverified**. Lint marks a board that uses an unverified entry with a
//! warning.

use std::collections::BTreeMap;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use serde::Deserialize;

use crate::DmaSlot;
use crate::placement::Placement;

pub mod memory;
pub use memory::{Need, Offer, Placed, place};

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

/// Ways a chip's ROM loader can be entered ([`RomLoaderDef::entry`]).
pub const ROM_ENTRIES: &[&str] = &["boot0", "jump", "boot_add"];
/// ROM loader protocols the host tool knows ([`RomLoaderDef::protocol`]).
/// `esp-serial`: Espressif's UART download protocol (the ESP32's mask ROM,
/// entered by GPIO0 low at reset, which the table lists as `boot0`).
pub const ROM_PROTOCOLS: &[&str] = &["dfuse", "esp-serial"];

/// The `[rom_loader]` section: the loader in the chip's system memory.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct RomLoaderDef {
    /// Start of the system memory that holds it.
    pub address: u32,
    /// Its protocol over USB or UART ([`ROM_PROTOCOLS`]).
    pub protocol: String,
    /// The ways in on this chip ([`ROM_ENTRIES`]): the BOOT0 pin, a
    /// software jump, the boot-address option bytes.
    pub entry: Vec<String>,
    /// Compared with the manufacturer's document (AN2606).
    #[serde(default)]
    pub verified: bool,
}

/// The `[boot_layout]` section: every region as a list of `[flash]` sector
/// numbers (ADR-0042 part 5). [`crate::layout::resolve`] turns it into
/// addresses and checks it.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BootLayoutDef {
    /// A short name of the layout (`"L1"`); it enters the layout id.
    pub name: String,
    /// OxiBoot's own region, from the first sector.
    pub oxiboot: Vec<u8>,
    /// Firmware slot A: the firmware runs here.
    pub slot_a: Vec<u8>,
    /// Firmware slot B (two-slot chips): at least slot A plus one sector,
    /// for a swap with rollback.
    #[serde(default)]
    pub slot_b: Vec<u8>,
    /// The board image's sector(s).
    pub board_image: Vec<u8>,
    /// The boot record (OxiBoot's state: request word, swap progress).
    pub boot_record: Vec<u8>,
    /// The parameter slots, slot 0 first, where the chip has no
    /// `[param_store]` yet (the H743: its firmware keeps the parameters in
    /// RAM until OB3; a `[param_store]` would move the Cube's store to
    /// flash). With `[param_store]` this is left out, or equal to it.
    #[serde(default)]
    pub params: Vec<u8>,
    /// Sectors deliberately left free (the F405's sector 11 in L1, the
    /// staging area of OxiBoot's own update).
    #[serde(default)]
    pub spare: Vec<u8>,
}

/// The `[clock]` section: the core clock the PLL makes and the bus
/// dividers below it. The PLL's input (crystal or internal oscillator)
/// is the board's (`hse_mhz` in the board image), so the multiplier is
/// worked out at boot; these are the targets.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ClockDef {
    /// Core clock, Hz (the PLL's P output).
    pub sys_hz: u32,
    /// Core clock / AHB (bus matrix, memories) clock.
    pub ahb_div: u8,
    /// AHB / every APB clock.
    pub apb_div: u8,
    /// The PLL's Q output, Hz (a kernel clock of some peripherals).
    pub pll_q_hz: u32,
    /// Voltage scaling range (`VOS`) the core clock needs.
    pub voltage_scale: u8,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// Kernel clock names a `[periph.<name>] clock` may give.
pub const KERNEL_CLOCKS: &[&str] = &[
    "pclk1", "pclk2", "pclk3", "pclk4", "pll1_q", "timer1", "timer2",
];

impl ClockDef {
    /// AHB clock, Hz.
    #[must_use]
    pub const fn ahb_hz(&self) -> u32 {
        self.sys_hz / self.ahb_div as u32
    }

    /// APB clock, Hz (every APB bus).
    #[must_use]
    pub const fn apb_hz(&self) -> u32 {
        self.ahb_hz() / self.apb_div as u32
    }

    /// Timer kernel clock, Hz: twice the APB clock when the APB divider is
    /// above 1 (the timer clock doubler), else the APB clock.
    #[must_use]
    pub const fn timer_hz(&self) -> u32 {
        if self.apb_div > 1 {
            self.apb_hz() * 2
        } else {
            self.apb_hz()
        }
    }

    /// The frequency of a [`KERNEL_CLOCKS`] name; `None` for another.
    #[must_use]
    pub fn kernel_hz(&self, name: &str) -> Option<u32> {
        match name {
            "pclk1" | "pclk2" | "pclk3" | "pclk4" => Some(self.apb_hz()),
            "pll1_q" => Some(self.pll_q_hz),
            "timer1" | "timer2" => Some(self.timer_hz()),
            _ => None,
        }
    }
}

/// The `[link]` section: the regions of `[[memory]]` the generated
/// `memory.x` uses.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct LinkDef {
    /// The flash region the firmware is linked into (after the board's
    /// `app_offset`).
    pub flash: String,
    /// The RAM region of `.data`, `.bss` and `.uninit`.
    pub ram: String,
    /// The RAM region whose top is the initial stack pointer.
    pub stack: String,
}

/// MCU families the platform layer has (or is getting) an implementation
/// for (ADR-0033 Decision 1): the value of `[mcu] family`.
pub const FAMILIES: &[&str] = &["stm32f4", "stm32h7", "esp32", "k3"];

/// The smallest vector-table alignment the ARMv7-M architecture allows
/// (`VTOR.TBLOFF` starts at bit 7); used when a table gives no
/// `vector_table_align`.
pub const ARCH_VECTOR_TABLE_ALIGN: u32 = 128;

/// One `[[memory]]` region.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct MemoryRegion {
    /// Linker region name (upper case, digits, `_`): `DTCM`, `AXISRAM`.
    pub name: String,
    /// `flash` or `ram`.
    pub kind: String,
    /// First byte.
    pub origin: u32,
    /// Bytes.
    pub length: u32,
    /// The DMA controllers whose memory port reaches the region; `None`:
    /// the table does not say (an empty list: none does, e.g. a TCM).
    #[serde(default)]
    pub dma: Option<Vec<u8>>,
    /// What the region offers beyond plain RAM (ADR-0058 RC1): the build
    /// places a static that needs it there ([`memory::place`]).
    #[serde(default)]
    pub offers: Vec<Offer>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// One `[periph.<name>]` entry.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct Periph {
    /// Address of (the first) instance.
    pub base: u32,
    /// Distance between instances (`gpio`: the ports), with `count`.
    #[serde(default)]
    pub stride: Option<u32>,
    /// Number of instances at `stride` (`gpio`: ports A, B, ...).
    #[serde(default)]
    pub count: Option<u8>,
    /// The clock enable bit; with `count`, instance `n` is at `bit + n`.
    #[serde(default)]
    pub enable: Option<EnableBit>,
    /// The IP block and version (`gpio_v2`, `timer_v3`, `dma_v1`): two
    /// families share a module's code only where these agree.
    #[serde(default)]
    pub ip: Option<String>,
    /// The kernel clock that drives it (a [`KERNEL_CLOCKS`] name), read
    /// against `[clock]`.
    #[serde(default)]
    pub clock: Option<String>,
    /// USB OTG only: the chip's own VBUS sense pin (`PA9`), OxiBoot's
    /// default when the board image names none (ADR-0042 part 4).
    #[serde(default)]
    pub vbus: Option<String>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// An RCC clock enable bit.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct EnableBit {
    /// Absolute address of the enable register.
    pub register: u32,
    /// Bit number.
    pub bit: u8,
}

/// The `[reset]` section: where the reset cause is read and how it is
/// cleared. Every flag is optional (a family without it leaves it out).
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ResetFlags {
    /// Absolute address of the reset status register.
    pub register: u32,
    /// The bit that clears the flags when written 1.
    pub clear: u8,
    /// Reset pin (NRST).
    pub pin: Option<u8>,
    /// Power-on / power-down reset.
    pub power_on: Option<u8>,
    /// Brown-out reset.
    pub brownout: Option<u8>,
    /// Software reset (`SYSRESETREQ`).
    pub software: Option<u8>,
    /// Independent watchdog.
    pub watchdog: Option<u8>,
    /// Window watchdog.
    pub window_watchdog: Option<u8>,
    /// Low-power management reset.
    pub low_power: Option<u8>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

impl ResetFlags {
    /// `(name, bit)` of every flag the table gives, clear bit first.
    pub fn bits(&self) -> impl Iterator<Item = (&'static str, u8)> {
        [
            ("clear", Some(self.clear)),
            ("pin", self.pin),
            ("power_on", self.power_on),
            ("brownout", self.brownout),
            ("software", self.software),
            ("watchdog", self.watchdog),
            ("window_watchdog", self.window_watchdog),
            ("low_power", self.low_power),
        ]
        .into_iter()
        .filter_map(|(n, b)| b.map(|b| (n, b)))
    }
}

/// The `[dma_mux]` section: the stream pool a request multiplexer serves.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct DmaMux {
    /// The controllers whose streams the multiplexer feeds, in the order
    /// boardlint hands their streams out.
    pub pool: Vec<MuxController>,
    /// Compared with the manufacturer's document.
    #[serde(default)]
    pub verified: bool,
}

/// One controller of the DMAMUX pool.
#[derive(Debug, Deserialize, Clone, Copy, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct MuxController {
    /// DMA controller number.
    pub dma: u8,
    /// Its streams (0..streams).
    pub streams: u8,
    /// The multiplexer channel of its stream 0 (stream `s` is channel
    /// `channel + s`).
    pub channel: u8,
}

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

/// A place a DMA request can be bound to, as boardlint offers it: a fixed
/// slot, or a pool stream with the request number.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DmaChoice {
    /// Controller.
    pub dma: u8,
    /// Stream.
    pub stream: u8,
    /// F4: the stream's channel; with a multiplexer: the request number.
    pub line: u8,
    /// Whether `line` is a multiplexer request number.
    pub mux: bool,
}

impl DmaChoice {
    /// The solver label: `dma2.s3.c3` (channel) or `dma1.s0.r37` (request).
    #[must_use]
    pub fn label(&self) -> String {
        let k = if self.mux { 'r' } else { 'c' };
        format!("dma{}.s{}.{k}{}", self.dma, self.stream, self.line)
    }

    /// The conflict unit: the stream.
    #[must_use]
    pub fn stream_key(&self) -> String {
        format!("dma{}.s{}", self.dma, self.stream)
    }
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

/// The `[flash]` section: the on-chip flash as erase sectors.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct FlashDef {
    /// Every sector in order; its index in this list is its number for
    /// the erase command.
    pub sectors: Vec<FlashSector>,
    /// The smallest unit one program operation writes, bytes (F405: 4 at
    /// x32 parallelism; H7: the 32-byte flash word). Absent: not given.
    #[serde(default)]
    pub program_bytes: Option<u32>,
    /// Longest erase of the largest sector, ms (datasheet maximum).
    /// Absent: not read yet.
    #[serde(default)]
    pub erase_ms_max: Option<u32>,
    /// The flash corrects single-bit errors (H7).
    #[serde(default)]
    pub ecc: bool,
    /// Banks that can be read while another is written (1: none).
    #[serde(default)]
    pub rww_banks: Option<u8>,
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
    /// Bank (1-based) on a chip with several; absent: the only one.
    #[serde(default)]
    pub bank: Option<u8>,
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

/// Options of a DMA request: fixed slots (`options`, F4) or, on an MCU with
/// `[dma_mux]`, the multiplexer's request number (`request`).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DmaRequest {
    /// Options; lint looks for a conflict-free one among them.
    #[serde(default)]
    pub options: Vec<DmaSlot>,
    /// The request number at the multiplexer (DMAMUX `DMAREQ_ID`).
    #[serde(default)]
    pub request: Option<u8>,
    /// Whether the entry was compared line by line with the source document.
    #[serde(default)]
    pub verified: bool,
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

/// A table's pins are all of the port form (`PA5`) or all named pads
/// (upper case, digits, `_`; [`McuDef::named_pins`]), at most 255 of them.
fn check_pin_names(mcu: &McuDef, e: &mut Vec<String>) {
    let port = mcu
        .pin
        .keys()
        .filter(|k| crate::Pin::parse(k).is_some())
        .count();
    if port != 0 && port != mcu.pin.len() {
        e.push("[pin]: mixes port pins (PA5) and named pads; a table uses one form".into());
        return;
    }
    if mcu.named_pins() {
        for k in mcu.pin.keys().filter(|k| !linker_name(k)) {
            e.push(format!("[pin.{k}]: a pad name (upper case, digits, '_')"));
        }
        if mcu.pin.len() >= usize::from(crate::image::NONE) {
            e.push(format!(
                "[pin]: {} pads; an image codes at most {}",
                mcu.pin.len(),
                crate::image::NONE
            ));
        }
    }
}

fn linker_name(s: &str) -> bool {
    !s.is_empty()
        && s.bytes()
            .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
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

/// ADR-0042 OB1: the device id, the ROM loader, the flash geometry and the
/// boot layout ([`crate::layout::resolve`]).
fn check_boot(mcu: &McuDef, e: &mut Vec<String>) {
    let info = &mcu.mcu;
    if let Some(d) = info.dev_id
        && d > 0xFFF
    {
        e.push(format!("[mcu] dev_id = {d:#x}: DEV_ID has 12 bits"));
    }
    match (info.dev_id, info.dev_id_register) {
        (None, Some(_)) => {
            e.push("[mcu] dev_id_register without a dev_id".into());
        }
        (Some(_), Some(r)) if r % 4 != 0 => {
            e.push(format!("[mcu] dev_id_register = {r:#x}: not word aligned"));
        }
        _ => {}
    }
    if let Some(r) = &mcu.rom_loader {
        if !ROM_PROTOCOLS.contains(&r.protocol.as_str()) {
            e.push(format!(
                "[rom_loader] protocol = \"{}\": unknown (known: {})",
                r.protocol,
                ROM_PROTOCOLS.join(", ")
            ));
        }
        if r.entry.is_empty() {
            e.push("[rom_loader] entry: empty (how is the loader reached?)".into());
        }
        for x in &r.entry {
            if !ROM_ENTRIES.contains(&x.as_str()) {
                e.push(format!(
                    "[rom_loader] entry: \"{x}\" is not a way in (known: {})",
                    ROM_ENTRIES.join(", ")
                ));
            }
        }
        let in_flash = mcu.memory.iter().any(|m| {
            m.kind == "flash"
                && r.address >= m.origin
                && u64::from(r.address) < u64::from(m.origin) + u64::from(m.length)
        });
        if in_flash {
            e.push(format!(
                "[rom_loader] address = {:#x}: inside the main flash (the ROM loader is in system memory)",
                r.address
            ));
        }
    }
    if let Some(f) = &mcu.flash {
        if let Some(p) = f.program_bytes
            && !p.is_power_of_two()
        {
            e.push(format!("[flash] program_bytes = {p}: a power of two"));
        }
        let banks = f.rww_banks.unwrap_or(1);
        if banks == 0 {
            e.push("[flash] rww_banks = 0: at least 1".into());
        }
        let given = f.sectors.iter().filter(|s| s.bank.is_some()).count();
        if given != 0 && given != f.sectors.len() {
            e.push("[flash] sectors: give `bank` on every sector or on none".into());
        }
        for (n, s) in f.sectors.iter().enumerate() {
            if let Some(b) = s.bank
                && (b == 0 || b > banks)
            {
                e.push(format!(
                    "[flash] sector {n}: bank = {b}, the chip has {banks} (rww_banks)"
                ));
            }
            if let Some(p) = f.program_bytes
                && (s.origin % p != 0 || s.length % p != 0)
            {
                e.push(format!(
                    "[flash] sector {n}: not on the program unit ({p} bytes)"
                ));
            }
        }
    }
    if let Err(l) = crate::layout::resolve(mcu) {
        e.extend(l);
    }
}

fn check_memory(mcu: &McuDef, e: &mut Vec<String>) {
    let mut names: Vec<&str> = Vec::new();
    for (i, m) in mcu.memory.iter().enumerate() {
        let at = format!("[[memory]] {}", m.name);
        if !linker_name(&m.name) {
            e.push(format!(
                "{at}: a linker region name (upper case, digits, '_')"
            ));
        }
        if names.contains(&m.name.as_str()) {
            e.push(format!("{at}: listed twice"));
        }
        names.push(&m.name);
        if m.kind != "flash" && m.kind != "ram" {
            e.push(format!("{at}: kind = \"{}\": `flash` or `ram`", m.kind));
        }
        if m.length == 0 || m.origin.checked_add(m.length - 1).is_none() {
            e.push(format!(
                "{at}: {:#x} + {:#x} is not a region of the 32-bit address space",
                m.origin, m.length
            ));
            continue;
        }
        for o in &mcu.memory[..i] {
            let end = |r: &MemoryRegion| u64::from(r.origin) + u64::from(r.length);
            if u64::from(m.origin) < end(o) && u64::from(o.origin) < end(m) {
                e.push(format!("{at} overlaps [[memory]] {}", o.name));
            }
        }
    }
    let inside = |kind: &str, origin: u32, length: u32| {
        mcu.memory.iter().any(|m| {
            m.kind == kind
                && origin >= m.origin
                && u64::from(origin) + u64::from(length)
                    <= u64::from(m.origin) + u64::from(m.length)
        })
    };
    memory::check(mcu, e);
    if mcu.memory.is_empty() {
        return;
    }
    if let Some(s) = &mcu.shared
        && !inside("ram", s.origin, s.length)
    {
        e.push(format!(
            "[shared] {} ({:#x}, {:#x} bytes) is in no ram region of [[memory]]",
            s.region, s.origin, s.length
        ));
    }
    if let Some(f) = &mcu.flash {
        for (n, s) in f.sectors.iter().enumerate() {
            if !inside("flash", s.origin, s.length) {
                e.push(format!(
                    "[flash] sector {n} ({:#x}) is in no flash region of [[memory]]",
                    s.origin
                ));
            }
        }
    }
}

fn check_clock_and_link(mcu: &McuDef, e: &mut Vec<String>) {
    if let Some(c) = &mcu.clock {
        if c.sys_hz == 0 || c.ahb_div == 0 || c.apb_div == 0 || c.pll_q_hz == 0 {
            e.push("[clock]: sys_hz, pll_q_hz and both dividers must be above 0".into());
        } else if !c.sys_hz.is_multiple_of(1_000_000)
            || !c
                .sys_hz
                .is_multiple_of(u32::from(c.ahb_div) * u32::from(c.apb_div))
        {
            e.push(format!(
                "[clock] sys_hz = {}: a whole number of MHz the dividers divide",
                c.sys_hz
            ));
        } else if !(2 * c.sys_hz).is_multiple_of(c.pll_q_hz) {
            e.push(format!(
                "[clock] pll_q_hz = {}: the PLL's VCO (twice sys_hz) divided by a whole number",
                c.pll_q_hz
            ));
        }
    }
    for (name, p) in &mcu.periph {
        if let Some(k) = &p.clock {
            if !KERNEL_CLOCKS.contains(&k.as_str()) {
                e.push(format!(
                    "[periph.{name}] clock = \"{k}\": unknown (known: {})",
                    KERNEL_CLOCKS.join(", ")
                ));
            } else if mcu.clock.is_none() {
                e.push(format!(
                    "[periph.{name}] clock = \"{k}\": the table has no [clock]"
                ));
            }
        }
    }
    if let Some(l) = &mcu.link {
        let region = |n: &str| mcu.memory.iter().find(|m| m.name == n);
        for (key, name, kind) in [
            ("flash", &l.flash, "flash"),
            ("ram", &l.ram, "ram"),
            ("stack", &l.stack, "ram"),
        ] {
            match region(name) {
                None => e.push(format!(
                    "[link] {key} = \"{name}\": no such [[memory]] region"
                )),
                Some(m) if m.kind != kind => e.push(format!(
                    "[link] {key} = \"{name}\": a {} region, not {kind}",
                    m.kind
                )),
                Some(_) => {}
            }
        }
        if let Some(m) = region(&l.ram)
            && m.dma.as_ref().is_some_and(Vec::is_empty)
        {
            e.push(format!(
                "[link] ram = \"{}\": no DMA controller reaches it, and the DMA buffers are there",
                l.ram
            ));
        }
    }
}

fn check_periph(mcu: &McuDef, e: &mut Vec<String>) {
    for (name, p) in &mcu.periph {
        let at = format!("[periph.{name}]");
        if name.is_empty()
            || !name
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
        {
            e.push(format!("{at}: a lowercase peripheral name"));
        }
        if p.base % 4 != 0 {
            e.push(format!("{at} base = {:#x}: not word aligned", p.base));
        }
        match (p.stride, p.count) {
            (Some(s), Some(n)) => {
                if s == 0 || s % 4 != 0 || n == 0 {
                    e.push(format!(
                        "{at}: stride {s:#x} and count {n} must be above 0, the stride word aligned"
                    ));
                } else if u64::from(p.base) + u64::from(s) * u64::from(n) > 1 << 32 {
                    e.push(format!(
                        "{at}: {n} instances at {s:#x} leave the address space"
                    ));
                }
            }
            (None, None) => {}
            _ => e.push(format!("{at}: stride and count go together")),
        }
        if let Some(en) = p.enable {
            let last = u32::from(en.bit) + u32::from(p.count.unwrap_or(1).max(1)) - 1;
            if en.register % 4 != 0 {
                e.push(format!(
                    "{at} enable.register = {:#x}: not word aligned",
                    en.register
                ));
            }
            if last > 31 {
                e.push(format!(
                    "{at} enable.bit = {}: the last instance's bit {last} is past bit 31",
                    en.bit
                ));
            }
        }
    }
}

/// One DMA form per table: fixed slots everywhere, or request numbers
/// everywhere with a `[dma_mux]` pool.
fn check_dma_form(mcu: &McuDef, e: &mut Vec<String>) {
    if let Some(mux) = &mcu.dma_mux {
        if mux.pool.is_empty() {
            e.push("[dma_mux] pool: empty".into());
        }
        let mut channels: Vec<(u16, u16, u8)> = Vec::new();
        for (i, c) in mux.pool.iter().enumerate() {
            if c.dma == 0 || c.streams == 0 || c.streams > 16 {
                e.push(format!(
                    "[dma_mux] pool: dma {} with {} streams: a controller number above 0 and 1..=16 streams",
                    c.dma, c.streams
                ));
            }
            if mux.pool[..i].iter().any(|o| o.dma == c.dma) {
                e.push(format!("[dma_mux] pool: dma {} twice", c.dma));
            }
            let (a, b) = (
                u16::from(c.channel),
                u16::from(c.channel) + u16::from(c.streams),
            );
            if let Some(&(_, _, o)) = channels.iter().find(|(x, y, _)| a < *y && *x < b) {
                e.push(format!(
                    "[dma_mux] pool: the channels of dma {} overlap those of dma {o}",
                    c.dma
                ));
            }
            channels.push((a, b, c.dma));
        }
    }
    for (name, d) in &mcu.dma {
        let mux = mcu.dma_mux.is_some();
        match (d.request.is_some(), !d.options.is_empty()) {
            (true, true) => e.push(format!(
                "[dma.{name}]: fixed options and a request number; one form per entry"
            )),
            (false, false) => e.push(format!("[dma.{name}]: no options and no request")),
            (true, false) if !mux => e.push(format!(
                "[dma.{name}] request: a request number needs a [dma_mux] pool"
            )),
            (false, true) if mux => e.push(format!(
                "[dma.{name}] options: the table has a [dma_mux]; give the request number instead of fixed slots"
            )),
            _ => {}
        }
    }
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

    fn table(name: &str) -> McuDef {
        load(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join(format!("../../mcu/{name}.toml")),
        )
        .unwrap()
    }

    /// The findings of `check_table` on `MIN` plus `extra`.
    fn findings(extra: &str) -> Vec<String> {
        check_table(&parse(&format!("{MIN}{extra}")).unwrap())
    }

    fn finds(extra: &str, want: &str) {
        let f = findings(extra);
        assert!(f.iter().any(|m| m.contains(want)), "{want}: {f:?}");
    }

    #[test]
    fn every_real_table_passes_its_own_checks() {
        for name in ["stm32f405", "stm32h743", "stm32h757"] {
            let m = table(name);
            assert_eq!(check_table(&m), Vec::<String>::new(), "{name}");
            assert!(
                m.mcu.family.is_some() && m.mcu.embassy_chip.is_some(),
                "{name}"
            );
        }
    }

    #[test]
    fn each_chip_gives_its_own_rom_loader_address() {
        // The firmware jumps to this address (`platform_embassy::dfu`):
        // the F4 and H7 system memories are not at the same place.
        let rom = |name: &str| table(name).rom_loader.map(|r| r.address);
        assert_eq!(rom("stm32f405"), Some(0x1FFF_0000));
        assert_eq!(rom("stm32h743"), Some(0x1FF0_0000));
        assert_eq!(rom("esp32"), Some(0x4000_0000));
    }

    #[test]
    fn the_esp32_table_passes_and_its_layout_resolves_without_an_id_register() {
        let m = table("esp32");
        assert_eq!(check_table(&m), Vec::<String>::new());
        assert_eq!((m.mcu.dev_id, m.mcu.dev_id_register), (Some(0), None));
        let l = crate::layout::resolve(&m).unwrap().unwrap();
        assert_eq!(l.name, "LE1");
        assert_eq!((l.oxiboot.origin, l.oxiboot.length), (0x1000, 0xF000));
        assert_eq!((l.slot_a.origin, l.slot_a.length), (0x10000, 58 * 0x10000));
        assert_eq!(l.board_image.origin, 0x3C_0000);
    }

    #[test]
    fn a_table_of_pads_passes_and_codes_a_pad_by_its_place_in_the_table() {
        let m = table("am67a");
        assert_eq!(check_table(&m), Vec::<String>::new());
        assert!(m.named_pins());
        assert_eq!(m.pin_code("MAIN_PAD_1AC"), Some(0));
        assert_eq!(m.pin_code("MCU_PAD_004"), Some(6));
        assert_eq!(
            m.pin_code("PA5"),
            None,
            "a port pin is not a pad of this table"
        );
        // A port table keeps the port code, in the table or not.
        assert_eq!(table("stm32f405").pin_code("PA8"), Some(0x08));
        assert!(!table("stm32f405").named_pins());
    }

    #[test]
    fn a_table_mixing_port_pins_and_pads_is_refused() {
        finds(
            "[pin.PA5]\naf = {}\n[pin.MCU_PAD_004]\naf = {}\n",
            "mixes port pins",
        );
        finds("[pin.mcu_pad]\naf = {}\n", "a pad name");
    }

    #[test]
    fn an_id_register_without_an_id_is_refused() {
        finds(
            "dev_id_register = 0x40001000\n",
            "dev_id_register without a dev_id",
        );
    }

    #[test]
    fn the_two_h7_tables_agree_where_the_family_file_says_and_differ_in_their_own() {
        let (a, b) = (table("stm32h743"), table("stm32h757"));
        assert_eq!(a.mcu.family.as_deref(), Some("stm32h7"));
        assert_eq!(
            (a.mcu.name.as_str(), b.mcu.name.as_str()),
            ("stm32h743", "stm32h757")
        );
        assert_eq!(a.memory, b.memory);
        assert_eq!(a.periph, b.periph);
        assert_eq!(a.reset, b.reset);
        assert_eq!(a.dma_mux, b.dma_mux);
        assert_eq!(
            a.pin.keys().collect::<Vec<_>>(),
            b.pin.keys().collect::<Vec<_>>()
        );
        assert_eq!(a.vector_table_align(), 1024);
        // Their own: one core or two, the shared region, the SMPS.
        assert_eq!((a.core.len(), b.core.len()), (1, 2));
        assert!(a.shared.is_none() && b.shared.is_some());
        let s = |m: &McuDef| m.power.as_ref().unwrap().supplies.clone();
        assert_eq!(s(&a), ["ldo", "bypass"]);
        assert!(s(&b).contains(&"direct_smps".to_string()));
        assert_eq!(a.mcu.embassy_chip.as_deref(), Some("stm32h743zi"));
    }

    #[test]
    fn the_f405_table_keeps_the_numbers_its_code_has() {
        // The values the F4 platform code holds today (platform-embassy
        // gpio.rs, pwm.rs, watchdog.rs), which BC7c turns into constants.
        let m = table("stm32f405");
        assert_eq!(m.vector_table_align(), 512);
        assert_eq!(m.periph["gpio"].base, 0x4002_0000);
        assert_eq!(m.periph["tim8"].base, 0x4001_0400);
        assert_eq!(m.periph["iwdg"].base, 0x4000_3000);
        let r = m.reset.unwrap();
        assert_eq!(
            (r.register, r.clear, r.watchdog),
            (0x4002_3874, 24, Some(29))
        );
        assert!(m.dma_mux.is_none());
    }

    #[test]
    fn a_multiplexer_offers_every_pool_stream_with_the_request_number() {
        let m = table("stm32h743");
        let c = m.dma_choices(&m.dma["spi4_rx"]);
        assert_eq!(c.len(), 16);
        assert_eq!(c[0].label(), "dma1.s0.r83");
        assert_eq!(c[15].label(), "dma2.s7.r83");
        assert_eq!(c[9].stream_key(), "dma2.s1");
        // Fixed slots stay as they were.
        let f = table("stm32f405");
        let c = f.dma_choices(&f.dma["spi1_rx"]);
        assert_eq!(
            c.iter().map(DmaChoice::label).collect::<Vec<_>>(),
            ["dma2.s0.c3", "dma2.s2.c3"]
        );
    }

    #[test]
    fn a_family_file_is_read_first_and_extends_only_one_level() {
        let dir = std::env::temp_dir().join(format!("oxi-mcu-extends-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("fam")).unwrap();
        std::fs::write(
            dir.join("fam/f.toml"),
            "[mcu]\nname = \"f\"\nsource = \"fam\"\nfamily = \"stm32h7\"\n[pin.PA0]\naf = { x = 1 }\n",
        )
        .unwrap();
        std::fs::write(
            dir.join("c.toml"),
            "[mcu]\nname = \"c\"\nsource = \"own\"\nextends = \"fam/f\"\n[pin.PA1]\naf = {}\n",
        )
        .unwrap();
        let m = load(&dir.join("c.toml")).unwrap();
        assert_eq!((m.mcu.name.as_str(), m.mcu.source.as_str()), ("c", "own"));
        assert_eq!(m.mcu.family.as_deref(), Some("stm32h7"));
        assert_eq!(m.pin.len(), 2, "pins merge key by key");
        std::fs::write(
            dir.join("fam/f.toml"),
            "[mcu]\nname = \"f\"\nsource = \"fam\"\nextends = \"g\"\n",
        )
        .unwrap();
        assert!(
            load(&dir.join("c.toml"))
                .unwrap_err()
                .contains("one level only")
        );
        assert!(
            load(&dir.join("none.toml"))
                .unwrap_err()
                .contains("unreadable")
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn bad_identity_fields_are_reported() {
        let id = |f: &str| format!("[mcu]\nname = \"x\"\nsource = \"t\"\n{f}\n");
        let check = |f: &str, want: &str| {
            let e = check_table(&parse(&id(f)).unwrap());
            assert!(e.iter().any(|m| m.contains(want)), "{want}: {e:?}");
        };
        check("family = \"stm32f9\"", "unknown family");
        check("embassy_chip = \"STM32H743\"", "embassy-stm32 feature name");
        check("vector_table_align = 768", "a power of two");
        check("vector_table_align = 64", "a power of two");
        assert!(check_table(&parse(&id("vector_table_align = 1024")).unwrap()).is_empty());
    }

    #[test]
    fn bad_memory_regions_are_reported() {
        let r = |name: &str, kind: &str, o: u32, l: u32| {
            format!(
                "[[memory]]\nname = \"{name}\"\nkind = \"{kind}\"\norigin = {o}\nlength = {l}\n"
            )
        };
        finds(&r("dtcm", "ram", 0, 16), "a linker region name");
        finds(
            &(r("A", "ram", 0, 16) + &r("A", "ram", 64, 16)),
            "listed twice",
        );
        finds(&r("A", "rom", 0, 16), "`flash` or `ram`");
        finds(&r("A", "ram", 0, 0), "not a region");
        finds(
            &(r("A", "ram", 0, 32) + &r("B", "ram", 16, 32)),
            "overlaps [[memory]] A",
        );
        finds(
            &(r("A", "ram", 0, 32) + "[shared]\nregion = \"S\"\norigin = 0x1000\nlength = 64\n"),
            "is in no ram region",
        );
        finds(&(r("A", "ram", 0, 32) + FLASH), "is in no flash region");
        assert!(findings(&(r("A", "flash", 0x1000, 0x400) + FLASH)).is_empty());
    }

    #[test]
    fn bad_peripheral_entries_are_reported() {
        finds(
            "[periph.Gpio]\nbase = 0x1000\n",
            "lowercase peripheral name",
        );
        finds("[periph.tim1]\nbase = 0x1002\n", "not word aligned");
        finds(
            "[periph.gpio]\nbase = 0x1000\nstride = 0x400\n",
            "go together",
        );
        finds(
            "[periph.gpio]\nbase = 0x1000\nstride = 0x400\ncount = 0\n",
            "above 0",
        );
        finds(
            "[periph.gpio]\nbase = 0x1000\nstride = 0x400\ncount = 4\nenable = { register = 0x2000, bit = 30 }\n",
            "past bit 31",
        );
        finds(
            "[periph.tim1]\nbase = 0x1000\nenable = { register = 0x2001, bit = 0 }\n",
            "enable.register",
        );
        assert!(findings("[periph.gpio]\nbase = 0x1000\nstride = 0x400\ncount = 4\nenable = { register = 0x2000, bit = 28 }\nip = \"gpio_v2\"\n").is_empty());
    }

    #[test]
    fn bad_clock_and_link_sections_are_reported() {
        finds(
            "[clock]\nsys_hz = 400000000\nahb_div = 0\napb_div = 2\npll_q_hz = 100000000\nvoltage_scale = 1\n",
            "above 0",
        );
        finds(
            "[clock]\nsys_hz = 400000000\nahb_div = 2\napb_div = 2\npll_q_hz = 300000000\nvoltage_scale = 1\n",
            "pll_q_hz",
        );
        finds(
            "[periph.usart1]\nbase = 0x1000\nclock = \"pclk2\"\n",
            "has no [clock]",
        );
        finds(
            "[clock]\nsys_hz = 400000000\nahb_div = 2\napb_div = 2\npll_q_hz = 100000000\nvoltage_scale = 1\n[periph.usart1]\nbase = 0x1000\nclock = \"hclk9\"\n",
            "unknown",
        );
        finds(
            "[[memory]]\nname = \"TCM\"\nkind = \"ram\"\norigin = 0x20000000\nlength = 0x1000\ndma = []\n[link]\nflash = \"TCM\"\nram = \"TCM\"\nstack = \"NOPE\"\n",
            "no such [[memory]] region",
        );
        finds(
            "[[memory]]\nname = \"TCM\"\nkind = \"ram\"\norigin = 0x20000000\nlength = 0x1000\ndma = []\n[link]\nflash = \"TCM\"\nram = \"TCM\"\nstack = \"TCM\"\n",
            "no DMA controller",
        );
    }

    #[test]
    fn the_h7_clock_tree_gives_the_bus_and_timer_clocks() {
        let c = ClockDef {
            sys_hz: 400_000_000,
            ahb_div: 2,
            apb_div: 2,
            pll_q_hz: 100_000_000,
            voltage_scale: 1,
            verified: false,
        };
        assert_eq!(c.ahb_hz(), 200_000_000);
        assert_eq!(c.apb_hz(), 100_000_000);
        assert_eq!(c.timer_hz(), 200_000_000);
        assert_eq!(c.kernel_hz("pll1_q"), Some(100_000_000));
        assert_eq!(c.kernel_hz("hclk"), None);
    }

    #[test]
    fn bad_reset_flags_are_reported() {
        finds(
            "[reset]\nregister = 0x1000\nclear = 32\n",
            "a bit of a 32-bit register",
        );
        finds(
            "[reset]\nregister = 0x1000\nclear = 3\npin = 3\n",
            "the same bit as clear",
        );
        finds(
            "[reset]\nregister = 0x1001\nclear = 3\n",
            "not word aligned",
        );
    }

    #[test]
    fn one_dma_form_per_table() {
        let mux = "[dma_mux]\npool = [{ dma = 1, streams = 8, channel = 0 }]\n";
        finds("[dma.spi1_rx]\nrequest = 37\n", "needs a [dma_mux] pool");
        finds(
            &format!("{mux}[dma.spi1_rx]\noptions = [{{ dma = 1, stream = 0, channel = 3 }}]\n"),
            "give the request number",
        );
        finds(
            &format!(
                "{mux}[dma.spi1_rx]\nrequest = 1\noptions = [{{ dma = 1, stream = 0, channel = 3 }}]\n"
            ),
            "one form per entry",
        );
        finds(
            "[dma.spi1_rx]\nverified = true\n",
            "no options and no request",
        );
        finds("[dma_mux]\npool = []\n", "pool: empty");
        finds(
            "[dma_mux]\npool = [{ dma = 1, streams = 8, channel = 0 }, { dma = 1, streams = 8, channel = 8 }]\n",
            "dma 1 twice",
        );
        finds(
            "[dma_mux]\npool = [{ dma = 1, streams = 8, channel = 0 }, { dma = 2, streams = 8, channel = 4 }]\n",
            "overlap those of dma 1",
        );
        finds(
            "[dma_mux]\npool = [{ dma = 0, streams = 8, channel = 0 }]\n",
            "above 0",
        );
        assert!(findings(&format!("{mux}[dma.spi1_rx]\nrequest = 37\n")).is_empty());
    }

    #[test]
    fn supply_lists_name_known_configurations() {
        finds(
            "[power]\nsupplies = [\"smps\"]\n",
            "is not a supply configuration",
        );
        finds("[power]\nsupplies = []\n", "supplies: empty");
        assert!(findings("[power]\nsupplies = [\"ldo\", \"direct_smps\"]\n").is_empty());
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
