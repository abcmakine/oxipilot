// SPDX-License-Identifier: Apache-2.0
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
    /// Mounting rotation.
    #[serde(default)]
    pub rotation: Rotation,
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
}

/// Board definition from TOML text. The error text has the line/column and the field name.
pub fn parse(text: &str) -> Result<BoardDef, toml::de::Error> {
    toml::from_str(text)
}
