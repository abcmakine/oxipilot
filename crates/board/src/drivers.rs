// SPDX-License-Identifier: BSD-3-Clause
//! Driver catalog read from the driver manifest (`crates/drivers/manifest.toml`).
//!
//! Board files name drivers by id (`[sensor.imu0] type = "icm42688p"`,
//! `[uart.usart2] default = "crsf"`). The ids are checked against the
//! manifest itself, not a copy, so adding a driver to the manifest makes it
//! usable on boards with no other change. This crate does not depend on the
//! driver crate: the manifest is read as data, never linked.
//!
//! Both entry forms are read (ADR-0047 DM1): the family tables
//! (`[[imu]]`, `[[gnss]]`, ...) with `bus`, and `[[chip]]` with `buses` and
//! `measures`, whose family is derived from its measurements as the
//! generator does (accel + gyro -> `imu`, `baro`, `mag`). The `[set.*]`
//! tables are read too. Only the fields boards need are read; the full
//! manifest schema is enforced by the driver crate's generator.

use std::collections::BTreeMap;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use serde::Deserialize;

/// UART functions that are not drivers in the manifest.
pub const BUILTIN_UART_FUNCTIONS: &[&str] =
    &["mavlink2", "smartaudio", "tramp", "syslink", "traffic"];

#[derive(Deserialize)]
struct Raw {
    #[serde(default)]
    chip: Vec<Entry>,
    #[serde(default)]
    set: BTreeMap<String, RawSet>,
    #[serde(flatten)]
    families: BTreeMap<String, Vec<Entry>>,
}

#[derive(Deserialize)]
struct RawSet {
    chips: Vec<String>,
}

#[derive(Deserialize)]
struct Entry {
    id: String,
    /// Family tables.
    #[serde(default)]
    bus: Option<String>,
    /// `[[chip]]`: the first is the module's bus.
    #[serde(default)]
    buses: Vec<String>,
    #[serde(default)]
    measures: Vec<String>,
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
    /// What the driver returns (`accel`, `gyro`, `mag`, `baro`, `temp`);
    /// empty for a family-table entry.
    pub measures: Vec<String>,
}

/// Driver ids per family (`imu`, `baro`, `gnss`, `rc`, ...) and the named
/// driver sets.
#[derive(Clone, Debug, Default)]
pub struct DriverCatalog {
    families: BTreeMap<String, BTreeMap<String, DriverInfo>>,
    sets: BTreeMap<String, Vec<String>>,
}

/// The family a `[[chip]]` entry lands in (the generator's rule).
fn chip_family(measures: &[String]) -> Option<&'static str> {
    let has = |m: &str| measures.iter().any(|x| x == m);
    match (has("accel") && has("gyro"), has("baro"), has("mag")) {
        (true, false, false) => Some("imu"),
        (false, true, false) if !has("accel") && !has("gyro") => Some("baro"),
        (false, false, true) if !has("accel") && !has("gyro") => Some("mag"),
        _ => None,
    }
}

impl DriverCatalog {
    /// Parses the manifest text.
    ///
    /// # Errors
    /// TOML error with line/column, or an entry with no bus or no family.
    pub fn parse(text: &str) -> Result<Self, String> {
        let raw: Raw = toml::from_str(text).map_err(|e| e.to_string())?;
        let mut families: BTreeMap<String, BTreeMap<String, DriverInfo>> = BTreeMap::new();
        let tables = raw.families.into_iter().map(|(f, es)| (Some(f), es));
        for (family, entries) in tables.chain([(None, raw.chip)]) {
            for e in entries {
                let fam = match &family {
                    Some(f) => f.clone(),
                    None => chip_family(&e.measures)
                        .ok_or_else(|| {
                            format!(
                                "[[chip]] `{}`: measures {:?} name no driver family",
                                e.id, e.measures
                            )
                        })?
                        .to_string(),
                };
                let bus = e
                    .bus
                    .or_else(|| e.buses.first().cloned())
                    .ok_or_else(|| format!("`{}`: no bus", e.id))?;
                families.entry(fam).or_default().insert(
                    e.id,
                    DriverInfo {
                        bus,
                        test_only: e.test_only,
                        verified: e.verified,
                        other_buses: e.other_buses,
                        spi_tier: e.spi_tier,
                        spi_via: e.spi_via,
                        measures: e.measures,
                    },
                );
            }
        }
        let sets = raw.set.into_iter().map(|(n, s)| (n, s.chips)).collect();
        Ok(Self { families, sets })
    }

    /// The chips of the driver set `name` (`[set.<name>]`), if defined.
    #[must_use]
    pub fn set(&self, name: &str) -> Option<&[String]> {
        self.sets.get(name).map(Vec::as_slice)
    }

    /// Names of the driver sets, sorted.
    #[must_use]
    pub fn set_names(&self) -> Vec<&str> {
        self.sets.keys().map(String::as_str).collect()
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
    fn a_chip_entry_lands_in_the_family_of_its_measurements() {
        let c = DriverCatalog::parse(MANIFEST).unwrap();
        assert!(c.ids("imu").contains(&"icm20948"));
        assert!(c.ids("baro").contains(&"ms5611"));
        assert!(c.ids("mag").contains(&"ak09916"));
        let ms = c.get("baro", "ms5611").unwrap();
        assert_eq!(ms.bus, "i2c");
        assert_eq!(ms.spi_tier, Some(1));
        assert_eq!(
            c.find("icm42688p").map(|d| d.measures.clone()),
            Some(std::vec!["accel".into(), "gyro".into()])
        );
        // The family-table form reads as before.
        let old = DriverCatalog::parse("[[imu]]\nid = \"a\"\nbus = \"spi\"\n").unwrap();
        assert_eq!(old.get("imu", "a").map(|d| d.bus.as_str()), Some("spi"));
        let new = DriverCatalog::parse(
            "[[chip]]\nid = \"a\"\nbuses = [\"spi\"]\nmeasures = [\"accel\", \"gyro\"]\n",
        )
        .unwrap();
        assert_eq!(
            old.get("imu", "a"),
            new.get("imu", "a")
                .map(|d| DriverInfo {
                    measures: std::vec![],
                    ..d.clone()
                })
                .as_ref()
        );
    }

    #[test]
    fn a_chip_with_no_family_is_refused() {
        let e = DriverCatalog::parse(
            "[[chip]]\nid = \"g\"\nbuses = [\"spi\"]\nmeasures = [\"gyro\"]\n",
        )
        .unwrap_err();
        assert!(e.contains("no driver family"), "{e}");
    }

    #[test]
    fn the_owners_small_compass_set_is_in_the_manifest() {
        let c = DriverCatalog::parse(MANIFEST).unwrap();
        assert_eq!(
            c.set("mag-small").unwrap(),
            ["qmc5883l", "qmc5883p", "ist8310", "hmc5883l"]
        );
        assert_eq!(c.set_names(), ["baro-common", "mag-common", "mag-small"]);
        // `mag-common` is every compass driver (ADR-0047 §4.1).
        let mut common: Vec<&str> = c
            .set("mag-common")
            .unwrap()
            .iter()
            .map(String::as_str)
            .collect();
        common.sort_unstable();
        assert_eq!(common, c.ids("mag"));
        for chip in c.set("baro-common").unwrap() {
            assert!(c.get("baro", chip).is_some(), "{chip}");
        }
        assert!(c.set("no-such-set").is_none());
    }

    #[test]
    fn sensor_key_names_its_family() {
        assert_eq!(family_of("imu0"), "imu");
        assert_eq!(family_of("baro12"), "baro");
        assert_eq!(family_of("mag"), "mag");
    }
}
