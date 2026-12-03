// SPDX-License-Identifier: BSD-3-Clause
//! Board definition schema (`boards/*.toml`).
//!
//! Table keys are peripheral names and carry meaning: `[bus.spi1]` selects
//! SPI1, `[uart.usart1]` selects USART1. Pins are kept here as text; whether
//! the name is valid and whether it exists in the MCU table is the job of
//! [`crate::lint`], so the error message can show the name the board wrote.
//!
//! An unknown field is rejected (`deny_unknown_fields`): if a typo were
//! silently ignored, the board would "pass" but the pin would not be wired.

use std::collections::BTreeMap;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use crate::{MotorProtocol, Rotation};

/// A whole board definition file.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardDef {
    /// Identity and MCU.
    pub board: BoardInfo,
    /// SPI/I2C buses; the key is the peripheral name (`spi1`, `i2c1`).
    #[serde(default)]
    pub bus: BTreeMap<String, BusDef>,
    /// Serial ports; the key is the peripheral name (`usart1`, `uart4`).
    #[serde(default)]
    pub uart: BTreeMap<String, UartDef>,
    /// Sensors; the key is the instance name on the board (`imu0`, `baro0`).
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorDef>,
    /// Output groups; the key is the group name (`motor`, `servo`).
    #[serde(default)]
    pub out: BTreeMap<String, OutputDef>,
    /// Analog inputs (battery voltage and current dividers).
    #[serde(default)]
    pub adc: Option<AdcDef>,
    /// Further indicator LEDs; the key is the board's name for the LED
    /// (`red_left`). The status LED stays `board.led`. Described for the
    /// ground station and later use; not in the board image yet.
    #[serde(default)]
    pub led: BTreeMap<String, LedDef>,
    /// Analog OSD chip (ADR-0027), when the board has one.
    #[serde(default)]
    pub osd: Option<OsdDef>,
    /// Where the board can write its flight log (ADR-0028). Without it a
    /// board with a `flash` sensor logs to that flash, as before.
    #[serde(default)]
    pub log: Option<LogDef>,
    /// Which task runs on which core (ADR-0031). Absent: the MCU file's
    /// `[placement_default]`. A build-time table: the firmware is built
    /// for it (`crates/firmware/build.rs`); the board image does not carry it.
    #[serde(default)]
    pub placement: Option<crate::placement::Placement>,
    /// Power switches the firmware turns on before it touches a sensor
    /// (`[[power]]`, schema S1, ADR-0033), in the order they are switched.
    #[serde(default)]
    pub power: Vec<PowerSwitch>,
    /// Non-volatile storage chips (`[storage.<name>]`, schema S1); the key
    /// names the chip's use (`params`).
    #[serde(default)]
    pub storage: BTreeMap<String, StorageDef>,
    /// The IMU heater (`[heater]`, schema S1), when the board has one.
    #[serde(default)]
    pub heater: Option<HeaterDef>,
    /// What OxiBoot needs of the board (`[boot]`, ADR-0042 part 4).
    #[serde(default)]
    pub boot: Option<BootDef>,
    /// The driver sets the image compiles (`[drivers]`, ADR-0047 §4.1).
    #[serde(default)]
    pub drivers: Option<DriversDef>,
    /// Lowers the MCU's neural-network budget, or turns the door off
    /// (`[nn]`, ADR-0054 section 7, [`crate::nn`]).
    #[serde(default)]
    pub nn: Option<crate::nn::NnLimit>,
}

/// How a board's ROM loader is entered by hand ([`BootDef::rom_entry`]).
pub const ROM_ENTRY_WAYS: &[&str] = &["button", "pads", "coprocessor", "none"];
/// Bootloaders a board may still ship under ([`InterimDef::loader`]).
pub const INTERIM_LOADERS: &[&str] = &["ardupilot"];
/// Where a shipped bootloader reads its stay request
/// ([`InterimDef::stay_register`]).
pub const STAY_REGISTERS: &[&str] = &["rtc_bkp0"];
/// Where the parameters live under an interim bootloader
/// ([`InterimDef::params`]).
pub const INTERIM_PARAMS: &[&str] = &["ram"];

/// The `[boot]` section (ADR-0042 part 4): board facts OxiBoot reads from
/// the board image at run time, and how its ROM loader is reached.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BootDef {
    /// How the ROM loader is entered on this board ([`ROM_ENTRY_WAYS`]):
    /// a BOOT button, pads to bridge, only through a co-processor, or not
    /// by hand at all. For the guide and the host tool's prompt.
    pub rom_entry: String,
    /// OxiBoot's LED. Absent: `board.led`.
    #[serde(default)]
    pub led: Option<String>,
    /// OxiBoot's LED lights when low. Absent: `board.led_active_low`.
    #[serde(default)]
    pub led_active_low: Option<bool>,
    /// A button (or pin) held at reset to stay in OxiBoot.
    #[serde(default)]
    pub button: Option<String>,
    /// The level of `button` when pressed: `"low"` or `"high"`.
    #[serde(default)]
    pub button_level: Option<String>,
    /// USB VBUS sense pin. Absent: the chip's fixed OTG pin.
    #[serde(default)]
    pub vbus: Option<String>,
    /// How long OxiBoot waits for the host with USB power, ms. Absent:
    /// OxiBoot's default (5000; Decision 4).
    #[serde(default)]
    pub wait_ms: Option<u16>,
    /// The board still runs under the bootloader it shipped with (a stated
    /// interim, ADR-0042 part 9.2 stage 1).
    #[serde(default)]
    pub interim: Option<InterimDef>,
}

/// `[boot.interim]`: the facts of a shipped bootloader the firmware is
/// loaded through for now. Deleted when OxiBoot replaces it.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InterimDef {
    /// Which bootloader ([`INTERIM_LOADERS`]).
    pub loader: String,
    /// The board id its upload file carries (`.apj` `board_id`).
    pub board_id: u32,
    /// Where the firmware writes the request to stay in it
    /// ([`STAY_REGISTERS`]).
    pub stay_register: String,
    /// The value that asks it to stay on USB.
    pub stay_value: u32,
    /// Where the parameters live meanwhile ([`INTERIM_PARAMS`]).
    pub params: String,
}

/// Supply configurations of an MCU's power block (`board.supply`; the
/// MCU table's `[power] supplies` says which the chip has). The list
/// index is the code in the board image; append only.
pub const SUPPLIES: &[&str] = &[
    "ldo",
    "direct_smps",
    "smps_1v8_ldo",
    "smps_2v5_ldo",
    "smps_1v8_ldo_ext",
    "smps_2v5_ldo_ext",
    "bypass",
];

/// Storage chip kinds (`[storage.<name>] kind`); the list index is the
/// code in the board image. SDMMC comes later (ADR-0033).
pub const STORAGE_KINDS: &[&str] = &["fram"];

/// One `[[power]]` entry: a GPIO that switches a supply rail.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PowerSwitch {
    /// The rail's name in boot messages (`sensors_3v3`).
    pub name: String,
    /// The switch's pin.
    pub pin: String,
    /// The rail is on when the pin is low (required: boards wire both ways).
    pub active_low: bool,
    /// Time the rail needs after switching on before its parts answer, ms.
    #[serde(default)]
    pub settle_ms: u16,
}

/// One `[storage.<name>]` entry.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StorageDef {
    /// Chip kind ([`STORAGE_KINDS`]).
    pub kind: String,
    /// Its SPI bus (a `[bus.spiN]` key).
    pub bus: String,
    /// Chip-select pin.
    pub cs: String,
    /// Size in bytes, when the board's documentation gives it; absent: the
    /// driver reads it from the chip's identification.
    #[serde(default)]
    pub size: Option<u32>,
}

/// The `[heater]` section: what keeps the IMU at temperature. Either a
/// pin of this MCU (`pin`, `active_low`) or the board's IO co-processor
/// (`coprocessor = true`), which this firmware does not drive yet.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeaterDef {
    /// The heater's switch pin on this MCU.
    #[serde(default)]
    pub pin: Option<String>,
    /// The heater is on when `pin` is low (required with `pin`).
    #[serde(default)]
    pub active_low: Option<bool>,
    /// The heater is driven by the IO co-processor, not by a pin here.
    #[serde(default)]
    pub coprocessor: bool,
    /// The maker's default IMU temperature, degrees C.
    #[serde(default)]
    pub target_c: Option<u8>,
}

/// The `[log]` section: the log destinations the board offers
/// (`[log.dest.<name>]`, names in [`crate::logdest::NAMES`]) and which
/// one `LOG_DEST` 0 means.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogDef {
    /// The destination of `LOG_DEST` 0; may be left out when only one is
    /// listed.
    pub default: Option<String>,
    /// The destinations, by name.
    #[serde(default)]
    pub dest: BTreeMap<String, LogDestDef>,
}

/// One `[log.dest.<name>]` entry and its limits.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogDestDef {
    /// The highest `LOG_MODE` the destination carries (1 normal, 2 replay;
    /// default 2). A higher `LOG_MODE` is lowered to it, visibly.
    pub max_mode: Option<u8>,
    /// Start address of a memory region (only a destination that is a
    /// region of the MCU's own flash has one).
    pub address: Option<u32>,
    /// Size of that region, bytes.
    pub size: Option<u32>,
}

/// The `[osd]` section: the character-overlay chip and where it is wired.
/// It needs an SPI bus of its own (boardlint checks it): the chip is
/// written from an I/O task, which a sensor read on the same bus could
/// interrupt mid-transfer.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OsdDef {
    /// Chip: `max7456` (also the AT7456E clone).
    #[serde(rename = "type")]
    pub kind: String,
    /// Its SPI bus (a `[bus.spiN]` key).
    pub bus: String,
    /// Chip-select pin.
    pub cs: String,
    /// Highest SPI clock the chip takes, Hz (default 10 MHz, the MAX7456
    /// limit); the platform runs the bus at the fastest rate it can make
    /// at or under it.
    pub spi_hz: Option<u32>,
}

/// OSD chips the firmware has a driver for.
pub const OSD_CHIPS: &[&str] = &["max7456"];
/// Default and highest OSD SPI clock, Hz.
pub const OSD_SPI_HZ_MAX: u32 = 10_000_000;

/// One `[led.<name>]` entry.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LedDef {
    /// The pin.
    pub pin: String,
    /// The LED lights when the pin is low (required: boards wire both ways).
    pub active_low: bool,
}

/// The `[adc]` section: which pins carry the battery monitor's dividers.
/// Each must have an ADC channel in the MCU table.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AdcDef {
    /// Battery voltage divider (scale: parameter `BAT_V_SCALE`).
    pub battery: Option<String>,
    /// Current sensor output.
    pub current: Option<String>,
}

/// The `[board]` section.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardInfo {
    /// Human-readable name.
    pub name: String,
    /// Name of the MCU capability table: `mcu/<mcu>.toml`.
    pub mcu: String,
    /// Stable identity (`[a-z0-9-]`); the GCS and the log use it.
    pub uid: String,
    /// External crystal frequency, MHz (`None`: internal oscillator; USB
    /// needs a crystal).
    #[serde(default)]
    pub hse_mhz: Option<u8>,
    /// Status LED pin (`PC14`), when the board has one.
    #[serde(default)]
    pub led: Option<String>,
    /// The LED lights when the pin is low (the usual wiring). Default true.
    #[serde(default = "yes")]
    pub led_active_low: bool,
    /// Where the firmware starts in flash, bytes after the MCU's flash
    /// base, when the board keeps its own bootloader below it (`None` or 0:
    /// the firmware starts at the flash base). A link-time value: the
    /// firmware is built for it (`OXI_BOARD`, see `crates/firmware/build.rs`)
    /// and checks at boot that the image and its own link address agree.
    #[serde(default)]
    pub app_offset: Option<u32>,
    /// Control loop rate this board is meant to run at, Hz (`None`: the
    /// firmware's own rate). A firmware that cannot run the rate refuses
    /// to arm instead of running another one silently.
    #[serde(default)]
    pub loop_hz: Option<u16>,
    /// How the board feeds the MCU's core supply ([`SUPPLIES`]; schema S1):
    /// a fact of the wiring, written once per power-up on an STM32H7.
    #[serde(default)]
    pub supply: Option<String>,
    /// The vehicle classes the board is for (DL71, ADR-0052), names of
    /// [`crate::classes::NAMES`]; the first is the board's default class.
    /// Absent: multirotor only. Each class is a firmware build feature.
    #[serde(default)]
    pub classes: Option<Vec<String>>,
}

impl BoardInfo {
    /// The classes as a bit mask ([`crate::classes`]); a name that is not
    /// a class adds nothing (boardlint refuses it).
    #[must_use]
    pub fn class_mask(&self) -> u8 {
        self.classes.as_ref().map_or(crate::classes::DEFAULT, |l| {
            l.iter()
                .filter_map(|n| crate::classes::bit(n))
                .fold(0, |m, b| m | b)
        })
    }

    /// The board's default class: the first listed (multirotor without a
    /// list; 0 when the first name is not a class).
    #[must_use]
    pub fn default_class(&self) -> u8 {
        self.classes.as_ref().map_or(crate::classes::DEFAULT, |l| {
            l.first().and_then(|n| crate::classes::bit(n)).unwrap_or(0)
        })
    }
}

const fn yes() -> bool {
    true
}

/// SPI or I2C bus pins. The kind comes from the key prefix; a field that does
/// not fit the kind (`sck` on I2C) is a lint error.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BusDef {
    /// SPI clock.
    pub sck: Option<String>,
    /// SPI data in.
    pub miso: Option<String>,
    /// SPI data out.
    pub mosi: Option<String>,
    /// I2C clock.
    pub scl: Option<String>,
    /// I2C data.
    pub sda: Option<String>,
    /// SPI only: chip selects of parts on the bus that no listed sensor
    /// drives, held high (deselected) before the bus is used (schema S1).
    #[serde(default)]
    pub idle_cs: Vec<String>,
    /// I2C only: the bus leaves the board (a GNSS module's compass, an
    /// external barometer); the drivers of the board's external sets
    /// ([`DriversDef::external`]) are probed here (ADR-0047 §4.2).
    #[serde(default)]
    pub external: bool,
}

/// The `[drivers]` section (ADR-0047 §4.1): which named driver sets of the
/// manifest (`[set.<name>]`) the image compiles for its external buses.
#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DriversDef {
    /// Set names (`mag-small`, `mag-common`, `baro-common`).
    #[serde(default)]
    pub external: Vec<String>,
}

impl BusDef {
    /// Defined signals: `(signal name, pin text)`.
    pub fn signals(&self) -> impl Iterator<Item = (&'static str, &str)> {
        [
            ("sck", &self.sck),
            ("miso", &self.miso),
            ("mosi", &self.mosi),
            ("scl", &self.scl),
            ("sda", &self.sda),
        ]
        .into_iter()
        .filter_map(|(n, p)| p.as_deref().map(|p| (n, p)))
    }
}

/// Serial port.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UartDef {
    /// Transmit pin.
    pub tx: Option<String>,
    /// Receive pin.
    pub rx: Option<String>,
    /// Default protocol at boot (`mavlink2`, `crsf`...). The user's
    /// choice (parameter `SERn_FUNC`) overrides it (ADR-0014).
    pub default: Option<String>,
    /// The RX pad goes through a hardware inverter on the board (an SBUS
    /// pad): normal UART signals do not work there on an MCU that cannot
    /// invert by itself.
    #[serde(default)]
    pub rx_inverted: bool,
    /// What the board's silkscreen calls the pads (`T2/R2`, `RX2`, ...),
    /// shown by the ground station.
    pub label: Option<String>,
    /// Flow-control input from the device on this port, CTS style: low =
    /// the device can take bytes, high = stop sending. A GPIO, not the
    /// UART's own CTS signal (any pin works). The `syslink` function needs
    /// it.
    pub flow: Option<String>,
    /// The flow-control input gets the MCU's internal pull-up.
    #[serde(default)]
    pub flow_pull_up: bool,
    /// Fixed baud rate of a device wired to this port that cannot be
    /// configured (a radio co-processor); `None`: the function's own rate.
    pub baud: Option<u32>,
}

/// Sensor instance.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorDef {
    /// Driver id (the `id` in the A9 manifest).
    #[serde(rename = "type")]
    pub kind: String,
    /// The bus it is on (a `[bus.*]` key).
    pub bus: String,
    /// SPI chip-select pin.
    pub cs: Option<String>,
    /// Interrupt (data-ready) pin.
    pub int: Option<String>,
    /// I2C 7-bit address.
    pub addr: Option<u16>,
    /// The chip's placement on the board (`cw0` .. `cw270_flip`): with
    /// it the board lying flat as its maker intends it mounted reads
    /// level and forward. Never the board's mounting in a vehicle, which
    /// is the user's `BRD_ROT` and `BRD_*_OFF` (ADR-0045).
    #[serde(default)]
    pub rotation: Rotation,
    /// Other chips that may sit at the same place (schema S1, ADR-0033
    /// open question 8): the firmware reads the identity register at boot
    /// and uses the first of `type`, then these, that answers.
    #[serde(default)]
    pub alternatives: Vec<String>,
}

/// A motor or servo output group. All pins of a group speak the same
/// protocol.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OutputDef {
    /// Pins in output order (motor 1, 2, ...).
    pub pins: Vec<String>,
    /// Protocol.
    pub protocol: MotorProtocol,
    /// Timer PWM frequency, Hz: required for `brushed`, allowed for `pwm`.
    /// All channels of one timer run at one frequency, so outputs that end
    /// up on the same timer must agree (boardlint checks it).
    pub pwm_hz: Option<u32>,
    /// Motor group only: the frame position each pin drives (1..8, the
    /// core's numbering of `OUTn_FUNC`), in pin order. What `OUTn_FUNC` -1
    /// means on this board; a vehicle built as a product (the motors
    /// soldered to the board) knows it. Without it the frame's default.
    #[serde(default)]
    pub positions: Option<Vec<u8>>,
    /// Motor group only: which way the rotors turn against the frame
    /// table (`frame`: as the table, front right counter-clockwise on a
    /// quad X; `reversed`: every rotor the other way). A fact of a vehicle
    /// built as a product; it sets the yaw sign of the mixer. Not
    /// `MOT_REV`, which reverses an ESC's motor.
    #[serde(default)]
    pub spin: Option<Spin>,
    /// The printed name of each pin, in pin order (`AUX1`, `M3`), for the
    /// ground station's actuator page (ADR-0048 AO1). Without it the pin
    /// names are shown.
    #[serde(default)]
    pub labels: Option<Vec<String>>,
}

/// The rotors' turning direction against the frame table.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Spin {
    /// As the frame table.
    Frame,
    /// Every rotor the other way.
    Reversed,
}

/// Board definition from TOML text. The error text has the line/column and the field name.
pub fn parse(text: &str) -> Result<BoardDef, toml::de::Error> {
    toml::from_str(text)
}
