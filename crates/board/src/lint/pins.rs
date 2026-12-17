// SPDX-License-Identifier: BSD-3-Clause
//! Pin usages and their conflicts, ADC pins, I2C addresses.

use std::collections::BTreeMap;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::Pin;
use crate::board::BoardDef;
use crate::drivers::{DriverCatalog, family_of};
use crate::mcu::McuDef;

use super::{Report, bus_kind};

/// A place where a pin is used on the board.
pub(super) struct Usage {
    /// The pin as the board file names it (one spelling per pin: the port
    /// form `PA5`, or a pad name of a table of named pins).
    pub(super) pin: String,
    pub(super) place: String,
    /// The requested alternate function; `None` = GPIO (cs, int) or timer
    /// (outputs; the channel is chosen in the search).
    pub(super) af: Option<String>,
}

pub(super) fn collect_usages(
    board: &BoardDef,
    mcu: &McuDef,
    drivers: &DriverCatalog,
    r: &mut Report,
) -> Vec<Usage> {
    let mut out = Vec::new();
    let mut add = |r: &mut Report, text: &str, place: String, af: Option<String>| {
        if !mcu.named_pins() && Pin::parse(text).is_none() {
            r.schema(format!(
                "{place} = \"{text}\": invalid pin name (expected: PA0..PK15)"
            ));
            return;
        }
        if !mcu.pin.contains_key(text) {
            r.schema(format!(
                "{place} = \"{text}\": pin is not in the {} table (if the pin exists, fix mcu/{}.toml)",
                mcu.mcu.name, mcu.mcu.name
            ));
            return;
        }
        out.push(Usage {
            pin: text.to_string(),
            place,
            af,
        });
    };

    for (name, bus) in &board.bus {
        let (required, allowed): (&[&str], &[&str]) = match bus_kind(name) {
            Some("spi") => (&["sck", "miso", "mosi"], &["sck", "miso", "mosi"]),
            Some(_) => (&["scl", "sda"], &["scl", "sda"]),
            None => {
                r.schema(format!(
                    "bus.{name}: unknown bus kind (the key must be spiN or i2cN)"
                ));
                continue;
            }
        };
        let present: Vec<&str> = bus.signals().map(|(s, _)| s).collect();
        for s in required {
            if !present.contains(s) {
                r.schema(format!("bus.{name}.{s}: missing"));
            }
        }
        for (s, pin) in bus.signals() {
            if !allowed.contains(&s) {
                r.schema(format!("bus.{name}.{s}: no such signal on this bus kind"));
                continue;
            }
            add(
                r,
                pin,
                format!("bus.{name}.{s}"),
                Some(format!("{name}_{s}")),
            );
        }
        if !bus.idle_cs.is_empty() && bus_kind(name) != Some("spi") {
            r.schema(format!(
                "bus.{name}.idle_cs: chip selects belong to an SPI bus"
            ));
        }
        for (i, pin) in bus.idle_cs.iter().enumerate() {
            add(r, pin, format!("bus.{name}.idle_cs[{i}]"), None);
        }
    }

    for (i, p) in board.power.iter().enumerate() {
        add(r, &p.pin, format!("power[{i}] {}", p.name), None);
    }
    for (name, s) in &board.storage {
        add(r, &s.cs, format!("storage.{name}.cs"), None);
    }
    if let Some(pin) = board.heater.as_ref().and_then(|h| h.pin.as_ref()) {
        add(r, pin, "heater.pin".to_string(), None);
    }

    for (name, u) in &board.uart {
        if !(name.starts_with("usart") || name.starts_with("uart")) {
            r.schema(format!(
                "uart.{name}: the key must be a peripheral name (usartN or uartN)"
            ));
            continue;
        }
        if u.tx.is_none() && u.rx.is_none() {
            r.schema(format!("uart.{name}: at least one of tx or rx is required"));
        }
        for (s, pin) in [("tx", &u.tx), ("rx", &u.rx)] {
            if let Some(pin) = pin {
                add(
                    r,
                    pin,
                    format!("uart.{name}.{s}"),
                    Some(format!("{name}_{s}")),
                );
            }
        }
        if let Some(flow) = &u.flow {
            add(r, flow, format!("uart.{name}.flow"), None);
        }
    }

    for (name, s) in &board.sensor {
        match board.bus.get(&s.bus).map(|_| bus_kind(&s.bus)) {
            None => r.schema(format!(
                "sensor.{name}.bus = \"{}\": no such [bus.{}] is defined",
                s.bus, s.bus
            )),
            Some(Some("spi")) => {
                if s.cs.is_none() {
                    r.schema(format!("sensor.{name}: an SPI sensor needs a cs pin"));
                }
                if s.addr.is_some() {
                    r.schema(format!("sensor.{name}.addr: an SPI sensor has no address"));
                }
            }
            Some(Some(_)) => {
                match s.addr {
                    None => r.schema(format!("sensor.{name}: an I2C sensor needs addr")),
                    Some(a) if !(0x08..=0x77).contains(&a) => r.schema(format!(
                        "sensor.{name}.addr = {a:#04x}: a 7-bit I2C address must be in the range 0x08..0x77"
                    )),
                    Some(_) => {}
                }
                if s.cs.is_some() {
                    r.schema(format!("sensor.{name}.cs: an I2C sensor has no cs"));
                }
            }
            // The bus itself already gave a schema error.
            Some(None) => {}
        }
        // A chip that its SPI module reaches through another chip
        // (`spi_via`: the AK09916 inside an ICM-20948) uses that chip's
        // select: the pin is the host's, not a second use of it.
        let via = drivers
            .get(family_of(name), &s.kind)
            .and_then(|d| d.spi_via.as_deref())
            .filter(|_| bus_kind(&s.bus) == Some("spi"));
        match (&s.cs, via) {
            (Some(cs), Some(v)) => {
                let host = board.sensor.iter().any(|(n, o)| {
                    n != name && o.kind == v && o.bus == s.bus && o.cs.as_ref() == Some(cs)
                });
                if !host {
                    r.schema(format!(
                        "sensor.{name}: \"{}\" on SPI is read through an {v}: no {v} is listed on {} at cs {cs}",
                        s.kind, s.bus
                    ));
                }
            }
            (Some(cs), None) => add(r, cs, format!("sensor.{name}.cs"), None),
            (None, _) => {}
        }
        if let Some(int) = &s.int {
            add(r, int, format!("sensor.{name}.int"), None);
        }
    }

    if let Some(o) = &board.osd {
        add(r, &o.cs, "osd.cs".to_string(), None);
    }
    if let Some(led) = &board.board.led {
        add(r, led, "board.led".to_string(), None);
    }
    for (name, l) in &board.led {
        add(r, &l.pin, format!("led.{name}"), None);
    }

    if let Some(adc) = &board.adc {
        for (s, pin) in [("battery", &adc.battery), ("current", &adc.current)] {
            if let Some(pin) = pin {
                add(r, pin, format!("adc.{s}"), None);
            }
        }
    }

    for (name, o) in &board.out {
        if o.pins.is_empty() {
            r.schema(format!("out.{name}.pins: empty"));
        }
        for (i, pin) in o.pins.iter().enumerate() {
            add(r, pin, format!("out.{name}[{i}]"), None);
        }
    }
    out
}

pub(super) fn check_conflicts(usages: &[Usage], mcu: &McuDef, r: &mut Report) {
    let mut seen: BTreeMap<&str, &str> = BTreeMap::new();
    for u in usages {
        if let Some(first) = seen.get(u.pin.as_str()) {
            r.resource(format!(
                "{} is used in two places: {first} and {}",
                u.pin, u.place
            ));
        } else {
            seen.insert(&u.pin, &u.place);
        }
        let Some(af) = &u.af else { continue };
        let pin_name = &u.pin;
        let caps = &mcu.pin[pin_name];
        if !caps.af.contains_key(af) {
            let avail: Vec<&str> = caps.af.keys().map(String::as_str).collect();
            r.resource(format!(
                "{} = {pin_name}: this pin has no {af} alternate function (on the pin: {})",
                u.place,
                if avail.is_empty() {
                    "GPIO only".to_string()
                } else {
                    avail.join(", ")
                }
            ));
        }
    }
}

pub(super) fn check_adc(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    let Some(adc) = &board.adc else { return };
    for (s, pin) in [("battery", &adc.battery), ("current", &adc.current)] {
        let Some(pin) = pin else { continue };
        // A pin missing from the table already gave a schema error.
        if let Some(caps) = mcu.pin.get(pin)
            && caps.adc.is_none()
        {
            r.resource(format!(
                "adc.{s} = {pin}: the {} table gives this pin no ADC channel",
                mcu.mcu.name
            ));
        }
    }
}

pub(super) fn check_i2c_addresses(board: &BoardDef, r: &mut Report) {
    let mut seen: BTreeMap<(&str, u16), &str> = BTreeMap::new();
    for (name, s) in &board.sensor {
        let Some(a) = s.addr else { continue };
        if let Some(first) = seen.insert((&s.bus, a), name) {
            r.resource(format!(
                "{} has address {a:#04x} on two sensors: sensor.{first} and sensor.{name}",
                s.bus
            ));
        }
    }
}
