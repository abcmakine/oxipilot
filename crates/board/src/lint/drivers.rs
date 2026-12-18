// SPDX-License-Identifier: BSD-3-Clause
//! The board's drivers against the driver manifest (ADR-0047).

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::board::BoardDef;
use crate::drivers::{DriverCatalog, family_of};

use super::{Level, Report, Severity, bus_kind};

/// Level 1: every driver id on the board exists in the driver manifest.
pub(super) fn check_drivers(board: &BoardDef, drivers: &DriverCatalog, r: &mut Report) {
    for (name, s) in &board.sensor {
        check_driver(r, drivers, name, &s.kind, bus_kind(&s.bus));
    }
    for (name, u) in &board.uart {
        if let Some(f) = &u.default {
            let known = drivers.uart_functions();
            if !known.contains(&f.as_str()) {
                r.schema(format!(
                    "uart.{name}.default = \"{f}\": unknown UART function (known: {})",
                    known.join(", ")
                ));
            }
        }
    }
    check_external(board, drivers, r);
}

/// `[drivers] external` names sets of the manifest, each once; an
/// `external` bus is an I2C bus; a board with sets and no external bus
/// carries drivers nothing probes (a warning, ADR-0047 §4.3 check 5).
fn check_external(board: &BoardDef, drivers: &DriverCatalog, r: &mut Report) {
    for (name, b) in &board.bus {
        if b.external && bus_kind(name) != Some("i2c") {
            r.schema(format!(
                "bus.{name}.external = true: only an I2C bus is probed for external chips"
            ));
        }
    }
    let sets = board.drivers.as_ref().map_or(&[][..], |d| &d.external[..]);
    for (i, s) in sets.iter().enumerate() {
        if drivers.set(s).is_none() {
            r.schema(format!(
                "drivers.external: no set `{s}` in the driver manifest (known: {})",
                drivers.set_names().join(", ")
            ));
        } else if sets[..i].contains(s) {
            r.schema(format!("drivers.external: `{s}` is listed twice"));
        }
    }
    if !sets.is_empty() && !board.bus.values().any(|b| b.external) {
        r.push(
            Severity::Warning,
            Level::Schema,
            "drivers.external names sets, but no bus is `external = true`: nothing probes them"
                .to_string(),
        );
    }
}

/// A board that names a driver no one has run on a real board yet gets a
/// warning, as an unverified MCU table entry does: the driver was written
/// from the datasheet and tested on the host only.
pub(super) fn warn_unverified_drivers(board: &BoardDef, drivers: &DriverCatalog, r: &mut Report) {
    let mut used: Vec<String> = Vec::new();
    for (name, s) in &board.sensor {
        if drivers
            .get(family_of(name), &s.kind)
            .is_some_and(|d| !d.test_only && !d.verified)
        {
            used.push(format!("sensor.{name} = {}", s.kind));
        }
    }
    for (name, u) in &board.uart {
        if let Some(f) = &u.default
            && drivers.find(f).is_some_and(|d| !d.test_only && !d.verified)
        {
            used.push(format!("uart.{name} = {f}"));
        }
    }
    if !used.is_empty() {
        r.push(
            Severity::Warning,
            Level::Schema,
            format!(
                "drivers not yet verified on hardware in use (host tests only): [{}]",
                used.join(", ")
            ),
        );
    }
}

/// Sensor `type` must be a board-usable driver of the family named by the
/// sensor key, on the bus kind the driver expects.
pub(super) fn check_driver(
    r: &mut Report,
    drivers: &DriverCatalog,
    key: &str,
    id: &str,
    bus: Option<&str>,
) {
    let family = family_of(key);
    if !drivers.has_family(family) {
        r.schema(format!(
            "sensor.{key}: no driver family `{family}` in the driver manifest"
        ));
        return;
    }
    match drivers.get(family, id) {
        Some(d) if d.test_only => r.schema(format!(
            "sensor.{key}.type = \"{id}\": test-only driver, not usable on a board"
        )),
        Some(d) if bus == Some("spi") && d.bus == "i2c" && d.spi_module => {}
        Some(d) => {
            if let Some(b) = bus
                && b != d.bus
                && d.other_buses.iter().any(|o| o == b)
            {
                r.push(
                    Severity::Warning,
                    Level::Schema,
                    format!(
                        "sensor.{key}.type = \"{id}\": the chip also has an {} interface, but the driver reads it over {} only: the sensor is listed, not read",
                        b.to_uppercase(),
                        d.bus.to_uppercase()
                    ),
                );
            } else if let Some(b) = bus
                && b != d.bus
            {
                r.schema(format!(
                    "sensor.{key}.type = \"{id}\": driver expects a {} bus, sensor is on {b}",
                    d.bus
                ));
            }
        }
        None => r.schema(format!(
            "sensor.{key}.type = \"{id}\": unknown {family} driver (known: {})",
            drivers.ids(family).join(", ")
        )),
    }
}
