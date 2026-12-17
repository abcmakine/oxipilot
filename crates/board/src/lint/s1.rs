// SPDX-License-Identifier: BSD-3-Clause
//! Schema S1 (ADR-0033): supply, power switches, storage, heater, alternatives.

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::board::BoardDef;
use crate::drivers::{DriverCatalog, family_of};
use crate::mcu::McuDef;

use super::drivers::check_driver;
use super::{Level, Report, Severity, bus_kind};

/// Whether `s` is a name of the `[a-z0-9_]` form (power rails).
fn plain_name(s: &str) -> bool {
    !s.is_empty()
        && s.bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

/// Schema S1 (ADR-0033): the supply, power switches, storage chips, the
/// heater and sensor alternatives. Their pins are checked with the other
/// usages.
pub(super) fn check_s1(board: &BoardDef, mcu: &McuDef, drivers: &DriverCatalog, r: &mut Report) {
    use crate::board::{STORAGE_KINDS, SUPPLIES};
    if let Some(s) = &board.board.supply {
        let offered: &[String] = mcu.power.as_ref().map_or(&[], |p| &p.supplies);
        if !SUPPLIES.contains(&s.as_str()) {
            r.schema(format!(
                "board.supply = \"{s}\": unknown supply configuration (known: {})",
                SUPPLIES.join(", ")
            ));
        } else if !offered.contains(s) {
            r.schema(format!(
                "board.supply = \"{s}\": the {} table offers {}",
                mcu.mcu.name,
                if offered.is_empty() {
                    "no supply configuration to choose ([power] supplies)".to_string()
                } else {
                    offered.join(", ")
                }
            ));
        }
    } else if mcu.power.as_ref().is_some_and(|p| p.supplies.len() > 1) {
        r.schema(format!(
            "board.supply is required: the {} power block can be wired as {} (a wrong value can hang the boot)",
            mcu.mcu.name,
            mcu.power.as_ref().map_or(String::new(), |p| p.supplies.join(", "))
        ));
    }
    let mut names: Vec<&str> = Vec::new();
    for (i, p) in board.power.iter().enumerate() {
        if !plain_name(&p.name) {
            r.schema(format!(
                "power[{i}].name = \"{}\": lowercase letters, digits and '_'",
                p.name
            ));
        } else if names.contains(&p.name.as_str()) {
            r.schema(format!("power[{i}].name = \"{}\": listed twice", p.name));
        }
        names.push(&p.name);
        if p.settle_ms > 1000 {
            r.schema(format!(
                "power[{i}].settle_ms = {}: expected 0..=1000 ms",
                p.settle_ms
            ));
        }
    }
    for (name, s) in &board.storage {
        if !STORAGE_KINDS.contains(&s.kind.as_str()) {
            r.schema(format!(
                "storage.{name}.kind = \"{}\": unknown storage kind (known: {})",
                s.kind,
                STORAGE_KINDS.join(", ")
            ));
        }
        match board.bus.get(&s.bus).map(|_| bus_kind(&s.bus)) {
            None => r.schema(format!(
                "storage.{name}.bus = \"{}\": no such [bus.{}] is defined",
                s.bus, s.bus
            )),
            Some(Some("spi")) => {}
            Some(_) => r.schema(format!(
                "storage.{name}.bus = \"{}\": the storage chip needs an SPI bus",
                s.bus
            )),
        }
        // As the log flash: written from thread mode, it must not share a
        // bus with an IMU the control interrupt reads.
        for (iname, _) in board
            .sensor
            .iter()
            .filter(|(k, i)| family_of(k) == "imu" && i.bus == s.bus)
        {
            r.schema(format!(
                "storage.{name} and sensor.{iname} share bus `{}`: the storage chip needs a bus without an IMU",
                s.bus
            ));
        }
        if s.size == Some(0) {
            r.schema(format!("storage.{name}.size = 0: must be above 0"));
        }
    }
    if let Some(h) = &board.heater {
        match (&h.pin, h.coprocessor, h.active_low) {
            (Some(_), false, Some(_)) | (None, true, None) => {}
            (Some(_), true, _) | (None, false, _) => r.schema(
                "[heater]: give either a pin of this MCU or coprocessor = true".to_string(),
            ),
            (Some(_), false, None) => {
                r.schema("heater.active_low is required with heater.pin".to_string());
            }
            (None, true, Some(_)) => {
                r.schema("heater.active_low belongs to heater.pin".to_string());
            }
        }
        if let Some(t) = h.target_c
            && !(20..=80).contains(&t)
        {
            r.schema(format!("heater.target_c = {t}: expected 20..=80 C"));
        }
    }
    for (key, s) in &board.sensor {
        let family = family_of(key);
        for (i, alt) in s.alternatives.iter().enumerate() {
            let at = format!("sensor.{key}.alternatives[{i}] = \"{alt}\"");
            if *alt == s.kind || s.alternatives[..i].contains(alt) {
                r.schema(format!("{at}: listed twice"));
                continue;
            }
            match drivers.get(family, alt) {
                Some(_) => check_driver(r, drivers, key, alt, bus_kind(&s.bus)),
                None if drivers.find(alt).is_some() => r.schema(format!(
                    "{at}: a driver of another family, not {family}"
                )),
                None if alt.is_empty()
                    || !alt
                        .bytes()
                        .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-') =>
                {
                    r.schema(format!(
                        "{at}: a chip id is lowercase letters, digits and '-'"
                    ));
                }
                None => r.push(
                    Severity::Warning,
                    Level::Schema,
                    format!(
                        "{at}: no {family} driver for this chip yet; if the chip at this place is one, the firmware reports it and leaves sensor.{key} unused"
                    ),
                ),
            }
        }
    }
}
