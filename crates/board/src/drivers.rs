// SPDX-License-Identifier: BSD-3-Clause
//! Driver catalog read from the driver manifest (`crates/drivers/manifest.toml`).
//!
//! Board files name drivers by id (`[sensor.imu0] type = "icm42688p"`,
//! `[uart.usart2] default = "crsf"`). The ids are checked against the
//! manifest itself, not a copy, so adding a driver to the manifest makes it
//! usable on boards with no other change. This crate does not depend on the
//! driver crate: the manifest is read as data, never linked.
//!
//! Only `id`, `bus`, `test_only`, `verified`, `other_buses`, `spi_tier`
//! and `spi_via` are read;
//! the full manifest schema is
//! enforced by the driver crate's generator.

use std::collections::BTreeMap;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

/// UART functions that are not drivers in the manifest.
pub const BUILTIN_UART_FUNCTIONS: &[&str] =
    &["mavlink2", "smartaudio", "tramp", "syslink", "traffic"];

#[derive(Deserialize)]
struct Entry {
    id: String,
    bus: String,
    #[serde(default)]
    test_only: bool,
    #[serde(default)]
    verified: bool,
    #[serde(default)]
    other_buses: Vec<String>,
    #[serde(default)]
    spi_tier: Option<u8>,
    #[serde(default)]
    spi_via: Option<String>,
}

/// One manifest driver as boards see it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DriverInfo {
    /// Bus kind: `spi`, `i2c` or `uart`.
    pub bus: String,
    /// Test-only drivers never reach firmware and are not valid on boards.
    pub test_only: bool,
    /// Has run on a real board; `false` = written from the datasheet and
    /// tested on the host only (boardlint warns).
    pub verified: bool,
    /// Interfaces the chip also has that the driver does not use yet
    /// (`ms5611`: `spi`): a board may wire the chip there, and boardlint
    /// warns that the sensor is listed but not read.
    pub other_buses: Vec<String>,
    /// An I2C chip the driver also reads over SPI, from this tier on
    /// (`spi_module` in the manifest; `ms5611`).
    pub spi_tier: Option<u8>,
    /// On SPI the chip is reached through this other chip (an IMU id) at
    /// the same bus and chip select (`spi_via` in the manifest; `ak09916`
    /// inside an `icm20948`): the one pin both use is not a conflict.
    pub spi_via: Option<String>,
}

/// Driver ids per family (`imu`, `baro`, `gnss`, `rc`, ...).
#[derive(Clone, Debug, Default)]
pub struct DriverCatalog {
    families: BTreeMap<String, BTreeMap<String, DriverInfo>>,
}

impl DriverCatalog {
    /// Parses the manifest text.
    ///
    /// # Errors
    /// TOML error with line/column.
    pub fn parse(text: &str) -> Result<Self, toml::de::Error> {
        let raw: BTreeMap<String, Vec<Entry>> = toml::from_str(text)?;
        let families = raw
            .into_iter()
            .map(|(family, entries)| {
                let ids = entries
                    .into_iter()
                    .map(|e| {
                        (
                            e.id,
                            DriverInfo {
                                bus: e.bus,
                                test_only: e.test_only,
                                verified: e.verified,
                                other_buses: e.other_buses,
                                spi_tier: e.spi_tier,
                                spi_via: e.spi_via,
                            },
                        )
                    })
                    .collect();
                (family, ids)
            })
            .collect();
        Ok(Self { families })
    }

    /// The driver `id` of `family`, if listed.
    #[must_use]
    pub fn get(&self, family: &str, id: &str) -> Option<&DriverInfo> {
        self.families.get(family)?.get(id)
    }

    /// The driver `id` of any family (ids are unique across families).
    #[must_use]
    pub fn find(&self, id: &str) -> Option<&DriverInfo> {
        self.families.values().find_map(|ids| ids.get(id))
    }

    /// Whether `family` exists in the manifest.
    #[must_use]
    pub fn has_family(&self, family: &str) -> bool {
        self.families.contains_key(family)
    }

    /// Board-usable ids of `family` (test-only drivers excluded), sorted.
    #[must_use]
    pub fn ids(&self, family: &str) -> Vec<&str> {
        self.families
            .get(family)
            .into_iter()
            .flatten()
            .filter(|(_, d)| !d.test_only)
            .map(|(id, _)| id.as_str())
            .collect()
    }

    /// Board-usable UART functions: built-ins plus every `uart` driver.
    #[must_use]
    pub fn uart_functions(&self) -> Vec<&str> {
        let mut v: Vec<&str> = BUILTIN_UART_FUNCTIONS.to_vec();
        for ids in self.families.values() {
            for (id, d) in ids {
                if d.bus == "uart" && !d.test_only {
                    v.push(id);
                }
            }
        }
        v.sort_unstable();
        v
    }
}

/// Family of a board sensor key: the key without its trailing instance
/// number (`imu0` -> `imu`, `baro12` -> `baro`).
#[must_use]
pub fn family_of(sensor_key: &str) -> &str {
    sensor_key.trim_end_matches(|c: char| c.is_ascii_digit())
}

#[cfg(test)]
mod tests {
    use super::*;

    const MANIFEST: &str = include_str!("../../drivers/manifest.toml");

    #[test]
    fn repository_manifest_is_readable() {
        let c = DriverCatalog::parse(MANIFEST).unwrap();
        assert!(c.ids("imu").contains(&"icm42688p"));
        assert!(!c.ids("imu").contains(&"mock-imu"));
        assert_eq!(c.get("baro", "dps310").map(|d| d.bus.as_str()), Some("i2c"));
        let uart = c.uart_functions();
        for f in ["crsf", "mavlink2", "sbus", "ubx"] {
            assert!(uart.contains(&f), "{f}: {uart:?}");
        }
    }

    #[test]
    fn a_driver_is_unverified_unless_the_manifest_says_otherwise() {
        let c = DriverCatalog::parse(MANIFEST).unwrap();
        assert_eq!(c.find("icm42688p").map(|d| d.verified), Some(true));
        assert_eq!(c.find("mpu6000").map(|d| d.verified), Some(false));
        assert_eq!(c.find("ubx").map(|d| d.verified), Some(false));
        assert!(c.find("no-such-chip").is_none());
    }

    #[test]
    fn sensor_key_names_its_family() {
        assert_eq!(family_of("imu0"), "imu");
        assert_eq!(family_of("baro12"), "baro");
        assert_eq!(family_of("mag"), "mag");
    }
}
