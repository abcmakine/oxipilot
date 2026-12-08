// SPDX-License-Identifier: BSD-3-Clause
//! Board definition lint: the first two levels of ADR-0008.
//!
//! 1. **Schema:** fields, pin names, whether the pin exists in the MCU table,
//!    the referenced bus, fields that fit the bus kind, the sensor type.
//! 2. **Resource conflict:** the same pin in two places, whether the chosen
//!    alternate function exists on that pin, whether motor outputs land on a
//!    timer channel, whether there is a conflict-free assignment of DMA
//!    streams.
//!
//! Choosing the timer channel and the DMA stream is a small constraint
//! search: each request (SPI rx/tx, DShot output) takes one of its options,
//! and the chosen resources must be disjoint. The search order is
//! deterministic (file and table order); the same board and table always give
//! the same assignment, so the firmware can reach the same result at boot with
//! the same algorithm.

use std::collections::BTreeMap;
use std::fmt;
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::Pin;
use crate::board::BoardDef;
use crate::drivers::{DriverCatalog, family_of};
use crate::mcu::McuDef;

/// Severity of a finding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    /// The board is rejected.
    Error,
    /// The board passes, but a human should look.
    Warning,
}

/// ADR-0008 validation level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    /// Level 1: schema.
    Schema,
    /// Level 2: resource conflict.
    Resource,
    /// Task placement on cores and executors (ADR-0031).
    Placement,
}

/// A single finding.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diagnostic {
    /// Severity.
    pub severity: Severity,
    /// Level.
    pub level: Level,
    /// Readable description: place + problem + (if any) options.
    pub message: String,
}

impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let s = match self.severity {
            Severity::Error => "error",
            Severity::Warning => "warning",
        };
        let l = match self.level {
            Level::Schema => "schema",
            Level::Resource => "resource",
            Level::Placement => "placement",
        };
        write!(f, "{s}[{l}]: {}", self.message)
    }
}

/// Lint result.
#[derive(Debug, Default)]
pub struct Report {
    /// Findings, in the order they were found.
    pub diagnostics: Vec<Diagnostic>,
    /// Successful resource assignment: `(request, chosen resource)`. Empty if there is an
    /// error.
    pub assignment: Vec<(String, String)>,
}

impl Report {
    /// Whether the board was rejected.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }

    fn push(&mut self, severity: Severity, level: Level, message: String) {
        self.diagnostics.push(Diagnostic {
            severity,
            level,
            message,
        });
    }
    pub(crate) fn schema(&mut self, m: String) {
        self.push(Severity::Error, Level::Schema, m);
    }
    fn resource(&mut self, m: String) {
        self.push(Severity::Error, Level::Resource, m);
    }
    pub(crate) fn placement(&mut self, m: String) {
        self.push(Severity::Error, Level::Placement, m);
    }
}

/// A place where a pin is used on the board.
struct Usage {
    /// The pin as the board file names it (one spelling per pin: the port
    /// form `PA5`, or a pad name of a table of named pins).
    pin: String,
    place: String,
    /// The requested alternate function; `None` = GPIO (cs, int) or timer
    /// (outputs; the channel is chosen in the search).
    af: Option<String>,
}

/// The resource held per option in the search.
#[derive(Clone, PartialEq, Eq)]
enum Res {
    /// Can have a single owner (timer channel, DMA stream).
    Exclusive(String),
    /// Can be shared, but only with the same value (timer -> protocol: all
    /// channels of a timer run at the same frequency).
    Shared(String, String),
}

struct Choice {
    label: String,
    res: Vec<Res>,
}

/// Level 1: every driver id on the board exists in the driver manifest.
fn check_drivers(board: &BoardDef, drivers: &DriverCatalog, r: &mut Report) {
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
fn warn_unverified_drivers(board: &BoardDef, drivers: &DriverCatalog, r: &mut Report) {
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

/// The log flash must not share the IMU's SPI bus: the IMU is read in the
/// control interrupt, which would preempt a flash transfer in thread mode
/// on the same bus mid-frame. The firmware also refuses it at boot.
/// ADR-0027: a known OSD chip on an SPI bus of its own, at a clock it
/// takes.
fn check_osd(board: &BoardDef, r: &mut Report) {
    let Some(o) = &board.osd else { return };
    if !crate::board::OSD_CHIPS.contains(&o.kind.as_str()) {
        r.schema(format!(
            "osd.type = \"{}\": unknown OSD chip (known: {})",
            o.kind,
            crate::board::OSD_CHIPS.join(", ")
        ));
    }
    match board.bus.get(&o.bus).map(|_| bus_kind(&o.bus)) {
        None => r.schema(format!(
            "osd.bus = \"{}\": no such [bus.{}] is defined",
            o.bus, o.bus
        )),
        Some(Some("spi")) => {}
        Some(_) => r.schema(format!(
            "osd.bus = \"{}\": the OSD chip needs an SPI bus",
            o.bus
        )),
    }
    for name in board
        .sensor
        .iter()
        .filter(|(_, s)| s.bus == o.bus)
        .map(|(k, _)| k)
    {
        r.schema(format!(
            "osd.bus = \"{}\" is also sensor.{name}'s: the OSD needs its own SPI bus",
            o.bus
        ));
    }
    if let Some(hz) = o.spi_hz
        && !(1_000_000..=crate::board::OSD_SPI_HZ_MAX).contains(&hz)
    {
        r.schema(format!(
            "osd.spi_hz = {hz}: expected 1000000..={}",
            crate::board::OSD_SPI_HZ_MAX
        ));
    }
}

/// Whether `s` is a name of the `[a-z0-9_]` form (power rails).
/// `[boot]` (ADR-0042 OB1). Its pins are OxiBoot's, used before the
/// firmware runs, so they are checked against the MCU table but not for
/// conflicts with the firmware's own use (the LED is the same pin).
fn check_boot(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    use crate::board::{INTERIM_LOADERS, INTERIM_PARAMS, ROM_ENTRY_WAYS, STAY_REGISTERS};
    let Some(b) = &board.boot else {
        return;
    };
    let one_of = |r: &mut Report, what: &str, v: &str, list: &[&str]| {
        if !list.contains(&v) {
            r.schema(format!(
                "boot.{what} = \"{v}\": unknown (known: {})",
                list.join(", ")
            ));
        }
    };
    one_of(r, "rom_entry", &b.rom_entry, ROM_ENTRY_WAYS);
    if matches!(b.rom_entry.as_str(), "button" | "pads")
        && let Some(l) = &mcu.rom_loader
        && !l.entry.iter().any(|e| e == "boot0")
    {
        r.schema(format!(
            "boot.rom_entry = \"{}\": the {} ROM loader has no BOOT0 entry ([rom_loader] entry)",
            b.rom_entry, mcu.mcu.name
        ));
    }
    for (what, p) in [("led", &b.led), ("button", &b.button), ("vbus", &b.vbus)] {
        if let Some(p) = p
            && mcu.pin_code(p).is_none()
        {
            r.schema(format!(
                "boot.{what} = \"{p}\": not a pin of the {} table",
                mcu.mcu.name
            ));
        }
    }
    if b.led_active_low.is_some() && b.led.is_none() && board.board.led.is_none() {
        r.schema("boot.led_active_low: the board has no LED (boot.led or board.led)".into());
    }
    match (&b.button, b.button_level.as_deref()) {
        (Some(_), None) => r.schema("boot.button_level is required with boot.button".into()),
        (None, Some(_)) => r.schema("boot.button_level belongs to boot.button".into()),
        (_, Some(l)) => one_of(r, "button_level", l, &["low", "high"]),
        (None, None) => {}
    }
    if let Some(w) = b.wait_ms
        && (w > 60_000)
    {
        r.schema(format!("boot.wait_ms = {w}: at most 60000 ms"));
    }
    if let Some(i) = &b.interim {
        one_of(r, "interim.loader", &i.loader, INTERIM_LOADERS);
        one_of(r, "interim.stay_register", &i.stay_register, STAY_REGISTERS);
        one_of(r, "interim.params", &i.params, INTERIM_PARAMS);
        // ADR-0042 OB3: the firmware's start is the layout's slot A, where
        // the shipped bootloader jumps too; `board.app_offset` left the
        // board files that have a layout.
        if let Some(off) = board.board.app_offset.filter(|o| *o != 0) {
            r.schema(format!(
                "boot.interim: board.app_offset {off:#x}: the firmware links at the layout's slot A; remove the offset"
            ));
        }
        if !matches!(crate::layout::resolve(mcu), Ok(Some(_))) {
            r.schema(
                "boot.interim: the MCU table has no [boot_layout] to say where slot A is".into(),
            );
        }
    }
}

fn plain_name(s: &str) -> bool {
    !s.is_empty()
        && s.bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
}

/// Schema S1 (ADR-0033): the supply, power switches, storage chips, the
/// heater and sensor alternatives. Their pins are checked with the other
/// usages.
fn check_s1(board: &BoardDef, mcu: &McuDef, drivers: &DriverCatalog, r: &mut Report) {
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

fn check_log_flash_bus(board: &BoardDef, r: &mut Report) {
    use crate::drivers::family_of;
    for (fname, f) in board.sensor.iter().filter(|(k, _)| family_of(k) == "flash") {
        for (iname, i) in board.sensor.iter().filter(|(k, _)| family_of(k) == "imu") {
            if f.bus == i.bus {
                r.schema(format!(
                    "sensor.{fname} and sensor.{iname} share bus `{}`: the log flash needs its own SPI bus",
                    f.bus
                ));
            }
        }
    }
}

/// ADR-0028: the log destinations the board declares. Each must be one
/// this schema knows, with the hardware it needs, in the limits the
/// firmware has; the default must be one of them.
fn check_log_dests(board: &BoardDef, r: &mut Report) {
    use crate::logdest::{FLASH, INTERNAL, MODE_MAX, NAMES, kind_of};
    let flash_sensor = board
        .sensor
        .keys()
        .find(|k| family_of(k) == "flash")
        .cloned();
    let Some(log) = &board.log else {
        return;
    };
    if log.dest.is_empty() {
        r.schema("[log] lists no destination ([log.dest.<name>])".to_string());
    }
    for (name, d) in &log.dest {
        let Some(kind) = kind_of(name) else {
            let known: Vec<&str> = NAMES.iter().map(|(_, n)| *n).collect();
            r.schema(format!(
                "log.dest.{name}: unknown log destination (known: {})",
                known.join(", ")
            ));
            continue;
        };
        if let Some(m) = d.max_mode
            && !(1..=MODE_MAX).contains(&m)
        {
            r.schema(format!(
                "log.dest.{name}.max_mode = {m}: expected 1 (normal) or 2 (replay)"
            ));
        }
        let region = d.address.is_some() || d.size.is_some();
        match kind {
            INTERNAL => r.schema(format!(
                "log.dest.{name}: an internal flash region is not supported by the firmware yet (ADR-0028)"
            )),
            _ if region => r.schema(format!(
                "log.dest.{name}: address and size belong to a memory region only"
            )),
            FLASH if flash_sensor.is_none() => r.schema(format!(
                "log.dest.{name}: the board has no flash sensor (sensor.flash0) to log to"
            )),
            _ => {}
        }
    }
    match &log.default {
        Some(d) if !log.dest.contains_key(d) => r.schema(format!(
            "log.default = \"{d}\": not one of the listed destinations"
        )),
        None if log.dest.len() > 1 => {
            r.schema("log.default is required when more than one destination is listed".to_string())
        }
        _ => {}
    }
    if let Some(f) = flash_sensor
        && !log.dest.contains_key("flash")
    {
        r.push(
            Severity::Warning,
            Level::Schema,
            format!("sensor.{f} is not offered as a log destination ([log.dest.flash])"),
        );
    }
}

/// ADR-0014: the board's default function must fit the port it names.
fn check_port_functions(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    use crate::ports::{PortCaps, UartFunction, check};
    for (name, u) in &board.uart {
        let Some(f) = &u.default else { continue };
        let Some(func) = UartFunction::from_name(f) else {
            r.schema(format!(
                "uart.{name}.default = \"{f}\": no port rule for this function (crates/board/src/ports.rs)"
            ));
            continue;
        };
        let caps = PortCaps {
            tx: u.tx.is_some(),
            rx: u.rx.is_some(),
            rx_inverted: u.rx_inverted,
            mcu_invert: mcu.mcu.uart_invert,
            flow: u.flow.is_some(),
        };
        if let Err(why) = check(func, caps) {
            r.schema(format!("uart.{name}.default = \"{f}\": {}", why.text()));
        }
    }
}

/// Sensor `type` must be a board-usable driver of the family named by the
/// sensor key, on the bus kind the driver expects.
fn check_driver(r: &mut Report, drivers: &DriverCatalog, key: &str, id: &str, bus: Option<&str>) {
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

struct Request {
    name: String,
    options: Vec<Choice>,
}

/// Checks a board against its MCU table and the driver manifest.
pub fn lint(board: &BoardDef, mcu: &McuDef, drivers: &DriverCatalog) -> Report {
    let mut r = Report::default();

    if board.board.mcu != mcu.mcu.name {
        r.schema(format!(
            "board.mcu = \"{}\", but the table is for \"{}\"",
            board.board.mcu, mcu.mcu.name
        ));
    }
    let uid = &board.board.uid;
    if uid.is_empty()
        || !uid
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
    {
        r.schema(format!(
            "board.uid = \"{uid}\": only lowercase letters, digits and '-' are allowed"
        ));
    }

    for m in crate::mcu::check_table(mcu) {
        r.schema(format!("mcu/{}.toml: {m}", mcu.mcu.name));
    }
    check_board_values(board, mcu, &mut r);
    crate::classes::lint(board, &mut r);
    crate::nn::lint(board, mcu, &mut r);
    check_s1(board, mcu, drivers, &mut r);
    let usages = collect_usages(board, mcu, drivers, &mut r);
    check_conflicts(&usages, mcu, &mut r);
    check_i2c_addresses(board, &mut r);
    check_adc(board, mcu, &mut r);
    check_drivers(board, drivers, &mut r);
    warn_unverified_drivers(board, drivers, &mut r);
    check_log_flash_bus(board, &mut r);
    check_log_dests(board, &mut r);
    check_osd(board, &mut r);
    check_boot(board, mcu, &mut r);
    check_port_functions(board, mcu, &mut r);
    let requests = build_requests(board, mcu, &mut r);
    if !r.has_errors() {
        solve_and_report(&requests, &mut r);
        if !r.has_errors() {
            solve_capture(board, mcu, &requests, &mut r);
            check_timer_groups(&mut r);
        }
    }
    warn_unverified(&usages, &requests, board, mcu, &mut r);
    r
}

/// Plain values: the application offset, the loop rate, output
/// frequencies, UART extras.
/// Longest `[out.*] labels` entry (the ground station's column).
pub const MAX_LABEL: usize = 16;

fn check_board_values(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    // The Cortex-M vector table sits on a boundary of its size rounded up
    // to a power of two: the MCU table's `vector_table_align`.
    let align = mcu.vector_table_align();
    if let Some(off) = board.board.app_offset
        && off % align != 0
    {
        r.schema(format!(
            "board.app_offset = {off:#x}: must be a multiple of {align:#x} (vector table alignment)"
        ));
    }
    if let Some(hz) = board.board.loop_hz
        && !(50..=8000).contains(&hz)
    {
        r.schema(format!("board.loop_hz = {hz}: expected 50..8000 Hz"));
    } else if let Some(hz) = board.board.loop_hz
        && crate::load::loop_rate(hz).is_none()
    {
        r.push(
            Severity::Warning,
            Level::Schema,
            format!(
                "board.loop_hz = {hz}: this firmware runs {:?} Hz; the board boots with a loop-rate fault",
                crate::load::SUPPORTED_LOOP_HZ
            ),
        );
    }
    for (name, o) in &board.out {
        if name != "motor" && (o.positions.is_some() || o.spin.is_some()) {
            r.schema(format!(
                "out.{name}: positions and spin belong to the motor group"
            ));
        }
        if let Some(pos) = &o.positions {
            if pos.len() != o.pins.len() {
                r.schema(format!(
                    "out.{name}.positions: {} entries for {} pins",
                    pos.len(),
                    o.pins.len()
                ));
            }
            let mut seen = [false; 9];
            for &p in pos {
                match seen.get_mut(usize::from(p)) {
                    Some(s) if p >= 1 && !*s => *s = true,
                    _ => r.schema(format!(
                        "out.{name}.positions: {p} is not a frame position 1..8, or appears twice"
                    )),
                }
            }
        }
        if let Some(labels) = &o.labels {
            if labels.len() != o.pins.len() {
                r.schema(format!(
                    "out.{name}.labels: {} entries for {} pins",
                    labels.len(),
                    o.pins.len()
                ));
            }
            for l in labels {
                if l.is_empty() || l.len() > MAX_LABEL || !l.is_ascii() {
                    r.schema(format!(
                        "out.{name}.labels: `{l}` must be 1..={MAX_LABEL} ASCII characters"
                    ));
                }
                let n = board
                    .out
                    .values()
                    .flat_map(|g| g.labels.iter().flatten())
                    .filter(|x| *x == l)
                    .count();
                if n > 1 {
                    r.schema(format!(
                        "out.{name}.labels: `{l}` names more than one output"
                    ));
                }
            }
        }
        match (o.protocol.takes_pwm_hz(), o.pwm_hz) {
            (true, Some(0)) => r.schema(format!("out.{name}.pwm_hz = 0: must be above 0")),
            (true, Some(hz))
                if o.protocol == crate::MotorProtocol::Pwm
                    && !(crate::PWM_HZ_MIN..=crate::PWM_HZ_MAX).contains(&hz) =>
            {
                r.schema(format!(
                    "out.{name}.pwm_hz = {hz}: a pwm output runs {}..={} Hz (one frame must hold the 2000 us pulse, ADR-0048)",
                    crate::PWM_HZ_MIN,
                    crate::PWM_HZ_MAX
                ));
            }
            (false, Some(_)) => r.schema(format!(
                "out.{name}.pwm_hz: {:?} has its own timing; pwm_hz is for brushed and pwm outputs",
                o.protocol
            )),
            (true, None) if o.protocol == crate::MotorProtocol::Brushed => r.schema(format!(
                "out.{name}: a brushed output needs pwm_hz (its frequency is a property of the board)"
            )),
            _ => {}
        }
    }
    let dshot: usize = board
        .out
        .values()
        .filter(|o| o.protocol.needs_dma())
        .map(|o| o.pins.len())
        .sum();
    if dshot > crate::MAX_DSHOT_OUTPUTS {
        r.schema(format!(
            "out: {dshot} DShot outputs; the firmware drives at most {} (all DShot rates together)",
            crate::MAX_DSHOT_OUTPUTS
        ));
    }
    for (name, u) in &board.uart {
        if u.baud == Some(0) {
            r.schema(format!("uart.{name}.baud = 0: must be above 0"));
        }
        if u.flow_pull_up && u.flow.is_none() {
            r.schema(format!("uart.{name}.flow_pull_up without a flow pin"));
        }
    }
}

fn bus_kind(name: &str) -> Option<&'static str> {
    if name.starts_with("spi") {
        Some("spi")
    } else if name.starts_with("i2c") {
        Some("i2c")
    } else {
        None
    }
}

fn collect_usages(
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

fn check_conflicts(usages: &[Usage], mcu: &McuDef, r: &mut Report) {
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

fn check_adc(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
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

fn check_i2c_addresses(board: &BoardDef, r: &mut Report) {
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

/// Whether an AF name of the form `tim8_ch1` is a timer channel (not the complementary `_ch1n`).
fn timer_of(af: &str) -> Option<&str> {
    let (tim, ch) = af.split_once('_')?;
    // An EPWM module (ADR-0059, the K3 family): one period for both of its
    // outputs, as a timer has one for its channels.
    if let Some(n) = tim.strip_prefix("epwm") {
        let ok = !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) && (ch == "a" || ch == "b");
        return ok.then_some(tim);
    }
    let ok = tim.len() > 3
        && tim.starts_with("tim")
        && tim[3..].bytes().all(|b| b.is_ascii_digit())
        && ch.len() > 2
        && ch.starts_with("ch")
        && ch[2..].bytes().all(|b| b.is_ascii_digit());
    ok.then_some(tim)
}

fn build_requests(board: &BoardDef, mcu: &McuDef, r: &mut Report) -> Vec<Request> {
    let mut reqs = Vec::new();

    // A table that lists no DMA request at all moves its SPI transfers and
    // output frames without DMA (the K3 family's McSPI FIFO and EPWM bit
    // handler, ADR-0059): there is nothing to place.
    let no_dma = mcu.dma.is_empty();
    for name in board
        .bus
        .keys()
        .filter(|n| !no_dma && bus_kind(n) == Some("spi"))
    {
        for dir in ["rx", "tx"] {
            let req = format!("{name}_{dir}");
            let Some(d) = mcu.dma.get(&req) else {
                r.resource(format!(
                    "bus.{name}: DMA request {req} is not in the {} table",
                    mcu.mcu.name
                ));
                continue;
            };
            reqs.push(Request {
                name: req,
                options: mcu
                    .dma_choices(d)
                    .iter()
                    .map(|s| Choice {
                        label: s.label(),
                        res: std::vec![Res::Exclusive(s.stream_key())],
                    })
                    .collect(),
            });
        }
    }

    // With a request multiplexer nothing is fixed in the platform code: a
    // UART's receive stream comes from the pool too, so the solver
    // reserves it (schema S1). On fixed-slot tables (F4) the platform keeps
    // its own map until it moves into the table (ADR-0033 BC7b notes).
    if mcu.dma_mux.is_some() {
        for name in board
            .uart
            .iter()
            .filter(|(_, u)| u.rx.is_some())
            .map(|(n, _)| n)
        {
            let req = format!("{name}_rx");
            let Some(d) = mcu.dma.get(&req) else {
                r.resource(format!(
                    "uart.{name}: DMA request {req} is not in the {} table",
                    mcu.mcu.name
                ));
                continue;
            };
            reqs.push(Request {
                name: req,
                options: mcu
                    .dma_choices(d)
                    .iter()
                    .map(|s| Choice {
                        label: s.label(),
                        res: std::vec![Res::Exclusive(s.stream_key())],
                    })
                    .collect(),
            });
        }
    }

    for (name, o) in &board.out {
        // A timer is shared only by outputs with the same protocol and, for
        // timer PWM, the same frequency (one period register per timer).
        let proto = match o.pwm_hz {
            Some(hz) => format!("{:?} at {hz} Hz", o.protocol).to_lowercase(),
            None => format!("{:?}", o.protocol).to_lowercase(),
        };
        for (i, text) in o.pins.iter().enumerate() {
            let place = format!("out.{name}[{i}]");
            let Some(caps) = mcu.pin.get(text) else {
                continue; // The schema error was already written.
            };
            let mut options = Vec::new();
            let mut missing_dma = Vec::new();
            let timers: Vec<(&str, &str)> = caps
                .af
                .keys()
                .filter_map(|af| timer_of(af).map(|t| (af.as_str(), t)))
                .collect();
            for &(ch, tim) in &timers {
                let base = std::vec![
                    Res::Exclusive(ch.to_string()),
                    Res::Shared(tim.to_string(), proto.clone()),
                ];
                if !o.protocol.needs_dma() || no_dma {
                    options.push(Choice {
                        label: ch.to_string(),
                        res: base,
                    });
                    continue;
                }
                match mcu.dma.get(ch) {
                    None => missing_dma.push(ch),
                    Some(d) => {
                        for s in mcu.dma_choices(d) {
                            let mut res = base.clone();
                            res.push(Res::Exclusive(s.stream_key()));
                            options.push(Choice {
                                label: format!("{ch} + {}", s.label()),
                                res,
                            });
                        }
                    }
                }
            }
            if timers.is_empty() {
                r.resource(format!(
                    "{place} = {text}: the pin maps to no timer channel"
                ));
            } else if options.is_empty() {
                r.resource(format!(
                    "{place} = {text}: {proto} needs DMA, but the DMA request of the timer channels on the pin ({}) is not in the table",
                    missing_dma.join(", ")
                ));
            } else {
                reqs.push(Request {
                    name: format!("{place} {text}"),
                    options,
                });
            }
        }
    }
    reqs
}

fn compatible(held: &[(Res, usize)], res: &[Res]) -> bool {
    res.iter().all(|x| {
        held.iter().all(|(h, _)| match (h, x) {
            (Res::Exclusive(a), Res::Exclusive(b)) => a != b,
            (Res::Shared(a, va), Res::Shared(b, vb)) => a != b || va == vb,
            _ => true,
        })
    })
}

/// A conflict-free choice for the first `reqs.len()` requests; the option indices if one is found.
fn solve(reqs: &[Request]) -> Option<Vec<usize>> {
    fn go(reqs: &[Request], k: usize, held: &mut Vec<(Res, usize)>, pick: &mut Vec<usize>) -> bool {
        let Some(req) = reqs.get(k) else { return true };
        for (i, c) in req.options.iter().enumerate() {
            if !compatible(held, &c.res) {
                continue;
            }
            let mark = held.len();
            held.extend(c.res.iter().cloned().map(|x| (x, k)));
            pick.push(i);
            if go(reqs, k + 1, held, pick) {
                return true;
            }
            pick.pop();
            held.truncate(mark);
        }
        false
    }
    let mut pick = Vec::new();
    go(reqs, 0, &mut Vec::new(), &mut pick).then_some(pick)
}

fn solve_and_report(reqs: &[Request], r: &mut Report) {
    if let Some(pick) = solve(reqs) {
        r.assignment = reqs
            .iter()
            .zip(&pick)
            .map(|(q, &i)| (q.name.clone(), q.options[i].label.clone()))
            .collect();
        return;
    }
    // Diagnosis: find the shortest unsolvable prefix; for each option of the
    // last added request, write who holds that resource in one solution of
    // the prefix.
    let Some(k) = (1..=reqs.len()).find(|&n| solve(&reqs[..n]).is_none()) else {
        return;
    };
    let bad = &reqs[k - 1];
    let prefix = &reqs[..k - 1];
    let pick = solve(prefix).unwrap_or_default();
    let mut held: Vec<(Res, usize)> = Vec::new();
    for (j, &i) in pick.iter().enumerate() {
        held.extend(prefix[j].options[i].res.iter().cloned().map(|x| (x, j)));
    }
    let detail: Vec<String> = bad
        .options
        .iter()
        .map(|c| {
            let who: Vec<&str> = held
                .iter()
                .filter(|(h, _)| !compatible(&[(h.clone(), 0)], &c.res))
                .map(|(_, j)| prefix[*j].name.as_str())
                .collect();
            format!("{} (held by: {})", c.label, who.join(", "))
        })
        .collect();
    // ADR-0048 2.4: the outputs on one timer share its counter, so its
    // protocol and rate, across the motor and servo groups.
    let hint = if bad.name.starts_with("out.") {
        " (the outputs on one timer share one protocol and rate, in every [out.*] group)"
    } else {
        ""
    };
    r.resource(format!(
        "{}: no timer/DMA choice without a conflict{hint}; choices: {}",
        bad.name,
        detail.join("; ")
    ));
}

/// ADR-0048 2.4: one `OUT_TIMk` per output timer, k = 1..8 in order of
/// the timer's first output. A ninth timer's outputs keep the board file's
/// protocol, which is a warning, not an error.
fn check_timer_groups(r: &mut Report) {
    let mut timers: Vec<&str> = Vec::new();
    for (name, label) in &r.assignment {
        if !name.starts_with("out.") {
            continue;
        }
        if let Some(t) = label.split_whitespace().next().and_then(timer_of)
            && !timers.contains(&t)
        {
            timers.push(t);
        }
    }
    if timers.len() > crate::MAX_TIMER_GROUPS {
        let extra = timers[crate::MAX_TIMER_GROUPS..].join(", ");
        let text = format!(
            "out: {} output timers; OUT_TIM1..{} choose the first {}, the outputs on {extra} keep the board file's protocol",
            timers.len(),
            crate::MAX_TIMER_GROUPS,
            crate::MAX_TIMER_GROUPS
        );
        r.push(Severity::Warning, Level::Resource, text);
    }
}

/// The request name of the bidirectional DShot capture of GPIO port
/// `port` (`'A'`...), as it appears in [`Report::assignment`].
#[must_use]
pub fn capture_request(port: char) -> String {
    format!("capture.port{port}")
}

/// Bidirectional DShot capture (ADR-0025): for each GPIO port that holds a
/// DShot motor pin, a timer DMA request (`timN_up` or `timN_chK`) on a
/// controller the MCU table lists in `gpio_dma`, so the stream can copy
/// that port's input register while the ESCs reply.
///
/// Solved after, and without changing, the main assignment: every request
/// of it keeps its choice, except the motor outputs' own timer channel and
/// DMA picks, which belong to a timer-driven DShot that never runs together
/// with the CPU-timed output the capture serves. A capture that cannot be
/// placed is a warning, not an error: the board then has unidirectional
/// DShot only and says so at boot.
fn solve_capture(board: &BoardDef, mcu: &McuDef, reqs: &[Request], r: &mut Report) {
    let Some(motor) = board.out.get("motor").filter(|o| o.protocol.needs_dma()) else {
        return;
    };
    let mut ports: Vec<char> = motor
        .pins
        .iter()
        .filter_map(|p| Pin::parse(p).map(|p| p.to_string()))
        .filter_map(|p| p.chars().nth(1))
        .collect();
    ports.sort_unstable();
    ports.dedup();
    let unavailable = |r: &mut Report, why: &str| {
        r.push(
            Severity::Warning,
            Level::Resource,
            format!("out.motor: no bidirectional DShot capture ({why}); MOT_BIDIR stays off"),
        );
    };
    if mcu.mcu.gpio_dma.is_empty() {
        unavailable(r, "the MCU table names no DMA that reaches GPIO (gpio_dma)");
        return;
    }
    // The main assignment, pinned (motor outputs left out).
    let mut all: Vec<Request> = Vec::new();
    for q in reqs.iter().filter(|q| !q.name.starts_with("out.motor[")) {
        let Some((_, label)) = r.assignment.iter().find(|(n, _)| *n == q.name) else {
            continue;
        };
        if let Some(c) = q.options.iter().find(|c| c.label == *label) {
            all.push(Request {
                name: q.name.clone(),
                options: std::vec![Choice {
                    label: c.label.clone(),
                    res: c.res.clone(),
                }],
            });
        }
    }
    let pinned = all.len();
    for &port in &ports {
        let mut options = Vec::new();
        for (name, d) in &mcu.dma {
            let tim = timer_of(name).or_else(|| {
                name.strip_suffix("_up")
                    .filter(|t| t.len() > 3 && t.starts_with("tim"))
                    .filter(|t| t[3..].bytes().all(|b| b.is_ascii_digit()))
            });
            let Some(tim) = tim else { continue };
            for s in mcu
                .dma_choices(d)
                .into_iter()
                .filter(|s| mcu.mcu.gpio_dma.contains(&s.dma))
            {
                options.push(Choice {
                    label: format!("{name} + {}", s.label()),
                    res: std::vec![
                        Res::Exclusive(s.stream_key()),
                        Res::Exclusive(name.clone()),
                        Res::Shared(tim.to_string(), "bdshot capture".to_string()),
                    ],
                });
            }
        }
        all.push(Request {
            name: capture_request(port),
            options,
        });
    }
    match solve(&all) {
        Some(pick) => {
            for (q, &i) in all.iter().zip(&pick).skip(pinned) {
                r.assignment
                    .push((q.name.clone(), q.options[i].label.clone()));
            }
        }
        None => unavailable(r, "no free timer DMA request on a GPIO-capable DMA"),
    }
}

fn warn_unverified(
    usages: &[Usage],
    reqs: &[Request],
    board: &BoardDef,
    mcu: &McuDef,
    r: &mut Report,
) {
    // Port pins in port order (PA2 before PA10), pads by name.
    let mut pins: Vec<String> = usages
        .iter()
        .map(|u| u.pin.clone())
        .filter(|p| mcu.pin.get(p).is_some_and(|c| !c.verified))
        .collect();
    pins.sort_by_key(|p| (Pin::parse(p), p.clone()));
    pins.dedup();

    // DMA requests in use: SPI rx/tx and the timer channels of DShot outputs
    // (all candidates if the channel chosen in the assignment is not known).
    let mut dma: Vec<String> = reqs
        .iter()
        .filter(|q| mcu.dma.contains_key(&q.name))
        .map(|q| q.name.clone())
        .collect();
    for o in board.out.values().filter(|o| o.protocol.needs_dma()) {
        for p in &o.pins {
            if let Some(c) = mcu.pin.get(p) {
                dma.extend(c.af.keys().filter(|a| timer_of(a).is_some()).cloned());
            }
        }
    }
    // The bidirectional DShot capture's timer requests (ADR-0025).
    dma.extend(
        r.assignment
            .iter()
            .filter(|(q, _)| q.starts_with("capture."))
            .filter_map(|(_, l)| l.split_whitespace().next().map(str::to_string)),
    );
    dma.retain(|d| mcu.dma.get(d).is_some_and(|x| !x.verified));
    dma.sort();
    dma.dedup();
    // Schema S1 sections a board relies on.
    let mut other: Vec<&str> = Vec::new();
    let uses_dma = reqs.iter().any(|q| mcu.dma.contains_key(&q.name))
        || board.out.values().any(|o| o.protocol.needs_dma());
    if uses_dma && mcu.dma_mux.as_ref().is_some_and(|m| !m.verified) {
        other.push("dma_mux");
    }
    if board.board.supply.is_some() && mcu.power.as_ref().is_some_and(|p| !p.verified) {
        other.push("power");
    }

    if !pins.is_empty() || !dma.is_empty() || !other.is_empty() {
        let other = if other.is_empty() {
            String::new()
        } else {
            format!(", other: [{}]", other.join(", "))
        };
        r.push(
            Severity::Warning,
            Level::Resource,
            format!(
                "unverified {} entries in use — pin: [{}], dma: [{}]{other}",
                mcu.mcu.name,
                pins.join(", "),
                dma.join(", ")
            ),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MCU: &str = r#"
[mcu]
name = "testmcu"
source = "test"
vector_table_align = 512
[pin.PA0]
af = { tim1_ch1 = 1, tim1_ch1n = 2 }
verified = true
[pin.PA1]
af = { tim1_ch2 = 1 }
verified = true
[pin.PA2]
af = { tim2_ch1 = 1 }
[pin.PC1]
af = {}
adc = 11
verified = true
[dma.tim1_ch1]
options = [{ dma = 1, stream = 0, channel = 1 }]
verified = true
[dma.tim1_ch2]
options = [{ dma = 1, stream = 1, channel = 1 }]
verified = true
"#;

    fn run(board_text: &str) -> Report {
        let mcu = crate::mcu::parse(MCU).unwrap();
        let text =
            std::format!("[board]\nname = \"T\"\nmcu = \"testmcu\"\nuid = \"t\"\n{board_text}");
        let drivers =
            crate::drivers::DriverCatalog::parse(include_str!("../../drivers/manifest.toml"))
                .unwrap();
        lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers)
    }

    #[test]
    fn an_osd_on_a_sensor_bus_or_of_an_unknown_kind_is_rejected() {
        let r = run("[bus.spi1]
sck = \"PA0\"
miso = \"PA1\"
mosi = \"PA2\"
             [sensor.imu0]
type = \"icm42688p\"
bus = \"spi1\"
cs = \"PC1\"
             [osd]
type = \"max7457\"
bus = \"spi1\"
cs = \"PC1\"
spi_hz = 20000000");
        let text: std::vec::Vec<std::string::String> =
            r.diagnostics.iter().map(|d| d.message.clone()).collect();
        for want in [
            "unknown OSD chip",
            "the OSD needs its own SPI bus",
            "osd.spi_hz = 20000000",
            "PC1 is used in two places",
        ] {
            assert!(text.iter().any(|t| t.contains(want)), "{want}: {text:?}");
        }
    }

    #[test]
    fn an_osd_on_a_missing_bus_is_rejected() {
        let r = run("[osd]
type = \"max7456\"
bus = \"spi1\"
cs = \"PC1\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("osd.bus = \"spi1\": no such")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn log_flash_on_the_imu_bus_is_rejected() {
        let r = run("[bus.spi1]
sck = \"PA0\"
miso = \"PA1\"
mosi = \"PA2\"
             [sensor.imu0]
type = \"icm42688p\"
bus = \"spi1\"
cs = \"PA3\"
             [sensor.flash0]
type = \"w25q\"
bus = \"spi1\"
cs = \"PA4\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.severity == Severity::Error && d.message.contains("own SPI bus")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_battery_pin_with_an_adc_channel_passes() {
        let r = run("[adc]
battery = \"PC1\"");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
    }

    #[test]
    fn a_battery_pin_without_an_adc_channel_is_rejected() {
        let r = run("[adc]
battery = \"PA2\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("adc.battery = PA2") && d.message.contains("no ADC")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_battery_pin_used_twice_is_rejected() {
        let r = run("[adc]
battery = \"PC1\"
current = \"PC1\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("used in two places")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn pwm_output_needs_no_dma() {
        // PA2's timer channel has no DMA entry: not a problem for PWM.
        let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert_eq!(r.assignment[0].1, "tim2_ch1");
    }

    #[test]
    fn dshot_output_without_a_dma_entry_is_rejected() {
        let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"dshot300\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("is not in the table"))
        );
    }

    #[test]
    fn different_protocols_cannot_share_a_timer() {
        let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("held by: out.motor[0] PA0"))
        );
    }

    #[test]
    fn complementary_channel_does_not_count_as_a_motor_output() {
        let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"");
        assert_eq!(
            r.assignment,
            std::vec![("out.motor[0] PA0".into(), "tim1_ch1".into())]
        );
    }

    #[test]
    fn unverified_entry_gives_a_warning_not_an_error() {
        let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"");
        assert!(!r.has_errors());
        let u: Vec<_> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Warning)
            .collect();
        assert_eq!(u.len(), 1);
        assert!(u[0].message.contains("PA2"));
    }

    #[test]
    fn a_driver_not_yet_run_on_a_board_gives_a_warning_not_an_error() {
        let warned = |sensor: &str| {
            let r = run(&std::format!(
                "[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PC1\"\n\
                 [sensor.imu0]\ntype = \"{sensor}\"\nbus = \"spi1\"\ncs = \"PA0\"\n"
            ));
            r.diagnostics
                .iter()
                .filter(|d| d.severity == Severity::Warning)
                .any(|d| d.message.contains("not yet verified on hardware"))
        };
        assert!(warned("mpu6000"));
        assert!(!warned("icm42688p"));
    }

    #[test]
    fn a_pwm_rate_whose_frame_cannot_hold_the_pulse_is_rejected() {
        let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"\npwm_hz = 500");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.severity == Severity::Error && d.message.contains("50..=490 Hz")),
            "{:?}",
            r.diagnostics
        );
        let r = run("[out.servo]\npins = [\"PA2\"]\nprotocol = \"pwm\"\npwm_hz = 490");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        // A brushed output is not a pulse: its frequency is the board's.
        let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"brushed\"\npwm_hz = 32000");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
    }

    #[test]
    fn more_dshot_outputs_than_the_firmware_drives_are_rejected() {
        let r = run(
            "[out.motor]\npins = [\"PA0\", \"PA1\", \"PA2\", \"PA3\", \"PA4\", \"PA5\", \"PA6\", \"PA7\", \"PA8\"]\nprotocol = \"dshot600\"",
        );
        assert!(
            r.diagnostics.iter().any(|d| d
                .message
                .contains("9 DShot outputs; the firmware drives at most 8")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_brushed_output_without_a_frequency_is_rejected() {
        let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"brushed\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.severity == Severity::Error && d.message.contains("needs pwm_hz")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_brushed_output_with_a_frequency_needs_no_dma() {
        let r = run("[out.motor]\npins = [\"PA2\"]\nprotocol = \"brushed\"\npwm_hz = 32000");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert_eq!(r.assignment[0].1, "tim2_ch1");
    }

    #[test]
    fn a_frequency_on_a_dshot_output_is_rejected() {
        let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\npwm_hz = 1000");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("has its own timing")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn two_frequencies_cannot_share_a_timer() {
        let r = run(
            "[out.motor]\npins = [\"PA0\"]\nprotocol = \"brushed\"\npwm_hz = 32000\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"brushed\"\npwm_hz = 400",
        );
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("held by: out.motor[0] PA0")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn two_protocols_cannot_share_a_timer_across_groups() {
        // PA0 and PA1 are both on TIM1: DShot motors and PWM servos there
        // would need two protocols on one counter (ADR-0048 2.4).
        let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"dshot600\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("share one protocol and rate")
                    && d.message.contains("held by: out.motor[0] PA0")),
            "{:?}",
            r.diagnostics
        );
        // The same protocol in both groups shares the timer.
        let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"\n\
             [out.servo]\npins = [\"PA1\"]\nprotocol = \"pwm\"");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
    }

    #[test]
    fn output_labels_follow_the_pins_and_are_unique() {
        let ok = run(
            "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"pwm\"\n\
             labels = [\"AUX1\", \"AUX2\"]",
        );
        assert!(!ok.has_errors(), "{:?}", ok.diagnostics);
        for (labels, why) in [
            ("[\"AUX1\"]", "1 entries for 2 pins"),
            ("[\"AUX1\", \"AUX1\"]", "names more than one output"),
            ("[\"AUX1\", \"\"]", "must be 1..=16 ASCII"),
            (
                "[\"AUX1\", \"A_VERY_LONG_LABEL_X\"]",
                "must be 1..=16 ASCII",
            ),
        ] {
            let r = run(&std::format!(
                "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"pwm\"\nlabels = {labels}"
            ));
            assert!(
                r.diagnostics.iter().any(|d| d.message.contains(why)),
                "{labels}: {:?}",
                r.diagnostics
            );
        }
    }

    #[test]
    fn the_same_frequency_shares_a_timer() {
        let r =
            run("[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"brushed\"\npwm_hz = 32000");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
    }

    #[test]
    fn an_application_offset_off_the_vector_table_alignment_is_rejected() {
        let r = run("app_offset = 0x4100");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("board.app_offset")),
            "{:?}",
            r.diagnostics
        );
        assert!(!run("app_offset = 0x4000").has_errors());
    }

    #[test]
    fn a_loop_rate_out_of_range_is_rejected() {
        assert!(run("loop_hz = 10").has_errors());
        assert!(!run("loop_hz = 500").has_errors());
    }

    #[test]
    fn a_loop_rate_the_firmware_does_not_run_is_a_warning() {
        let warned = |text: &str| {
            run(text)
                .diagnostics
                .iter()
                .any(|d| d.severity == Severity::Warning && d.message.contains("board.loop_hz"))
        };
        assert!(warned("loop_hz = 400"));
        assert!(!run("loop_hz = 400").has_errors());
        assert!(!warned("loop_hz = 500"));
        assert!(!warned("loop_hz = 1000"));
        assert!(!warned(""));
    }

    #[test]
    fn the_flow_pin_counts_as_a_used_pin() {
        let r = run("[out.motor]\npins = [\"PA0\"]\nprotocol = \"pwm\"\n\
             [uart.usart9]\ntx = \"PA1\"\nflow = \"PA0\"");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("used in two places")),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn external_sets_must_exist_and_want_an_external_i2c_bus() {
        let i2c = "[bus.i2c1]\nscl = \"PA0\"\nsda = \"PA1\"\nexternal = true\n";
        let ok = run(&std::format!(
            "{i2c}[drivers]\nexternal = [\"mag-small\"]\n"
        ));
        assert!(!says(&ok, "drivers.external") && !says(&ok, "external = true"));
        assert!(!says(&ok, "nothing probes them"));
        let unknown = run(&std::format!(
            "{i2c}[drivers]\nexternal = [\"mag-huge\", \"mag-small\", \"mag-small\"]\n"
        ));
        assert!(says(&unknown, "no set `mag-huge`"));
        assert!(says(&unknown, "`mag-small` is listed twice"));
        let unprobed = run("[drivers]\nexternal = [\"baro-common\"]\n");
        assert!(!unprobed.has_errors(), "{:?}", unprobed.diagnostics); // a warning only
        assert!(says(&unprobed, "nothing probes them"));
        let spi =
            run("[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PA2\"\nexternal = true\n");
        assert!(says(&spi, "only an I2C bus is probed"));
    }

    #[test]
    fn same_board_gives_the_same_assignment() {
        let k = "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"dshot600\"";
        assert_eq!(run(k).assignment, run(k).assignment);
    }

    fn says(r: &Report, text: &str) -> bool {
        r.diagnostics.iter().any(|d| d.message.contains(text))
    }

    /// An MCU with a DMA multiplexer and a power block (schema S1).
    const MUX: &str = r#"
[mcu]
name = "muxmcu"
source = "test"
[power]
supplies = ["ldo", "direct_smps"]
verified = true
[dma_mux]
pool = [{ dma = 1, streams = 2, channel = 0 }, { dma = 2, streams = 1, channel = 2 }]
verified = true
[pin.PA0]
af = { spi1_sck = 5 }
verified = true
[pin.PA1]
af = { spi1_miso = 5 }
verified = true
[pin.PA2]
af = { spi1_mosi = 5 }
verified = true
[pin.PB0]
af = { usart2_tx = 7 }
verified = true
[pin.PB1]
af = { usart2_rx = 7 }
verified = true
[pin.PB2]
af = { usart3_rx = 7 }
verified = true
[pin.PC0]
af = {}
verified = true
[pin.PC1]
af = {}
verified = true
[pin.PC2]
af = {}
verified = true
[pin.PC3]
af = {}
verified = true
[dma.spi1_rx]
request = 37
verified = true
[dma.spi1_tx]
request = 38
verified = true
[dma.usart2_rx]
request = 43
verified = true
"#;

    const SPI1: &str = "[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PA2\"\n";

    fn run_on(mcu: &str, board_text: &str) -> Report {
        let mcu = crate::mcu::parse(mcu).unwrap();
        let text = std::format!(
            "[board]\nname = \"T\"\nmcu = \"{}\"\nuid = \"t\"\n{board_text}",
            mcu.mcu.name
        );
        let drivers =
            crate::drivers::DriverCatalog::parse(include_str!("../../drivers/manifest.toml"))
                .unwrap();
        lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers)
    }

    fn errors(r: &Report) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| d.message.clone())
            .collect()
    }

    #[test]
    fn a_multiplexer_board_takes_pool_streams_for_spi_and_uart_receive() {
        let r = run_on(
            MUX,
            &std::format!("supply = \"ldo\"\n{SPI1}[uart.usart2]\ntx = \"PB0\"\nrx = \"PB1\"\n"),
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert_eq!(
            r.assignment,
            std::vec![
                ("spi1_rx".into(), "dma1.s0.r37".into()),
                ("spi1_tx".into(), "dma1.s1.r38".into()),
                ("usart2_rx".into(), "dma2.s0.r43".into()),
            ]
        );
        // Every request verified, the pool too: no warning.
        assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
    }

    #[test]
    fn a_multiplexer_board_runs_out_of_streams_or_requests() {
        // usart3 has no request number in the table.
        let r = run_on(MUX, "supply = \"ldo\"\n[uart.usart3]\nrx = \"PB2\"\n");
        assert!(says(
            &r,
            "uart.usart3: DMA request usart3_rx is not in the muxmcu table"
        ));
        // Three streams in the pool: two SPI buses and a UART need four.
        let mux = MUX.replace("streams = 2", "streams = 1");
        let r = run_on(
            &mux,
            &std::format!("supply = \"ldo\"\n{SPI1}[uart.usart2]\ntx = \"PB0\"\nrx = \"PB1\"\n"),
        );
        assert!(
            says(&r, "usart2_rx: no timer/DMA choice without a conflict"),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn the_supply_must_be_one_the_mcu_offers() {
        assert!(says(
            &run_on(MUX, "supply = \"smps\""),
            "unknown supply configuration"
        ));
        assert!(says(
            &run_on(MUX, "supply = \"bypass\""),
            "the muxmcu table offers ldo, direct_smps"
        ));
        assert!(says(&run_on(MUX, ""), "board.supply is required"));
        assert!(says(
            &run("supply = \"ldo\""),
            "offers no supply configuration"
        ));
        assert!(!run_on(MUX, "supply = \"direct_smps\"").has_errors());
        // A table without a power block needs none.
        assert!(!run("").has_errors());
    }

    #[test]
    fn power_switches_are_named_once_timed_and_own_their_pins() {
        let sw = |name: &str, pin: &str, settle: u16| {
            std::format!(
                "[[power]]\nname = \"{name}\"\npin = \"{pin}\"\nactive_low = true\nsettle_ms = {settle}\n"
            )
        };
        let ok = std::format!(
            "supply = \"ldo\"\n{}{}",
            sw("a_5v", "PC0", 0),
            sw("b", "PC1", 20)
        );
        assert!(
            !run_on(MUX, &ok).has_errors(),
            "{:?}",
            run_on(MUX, &ok).diagnostics
        );
        let bad = std::format!(
            "supply = \"ldo\"\n{}{}{}{}",
            sw("Rail", "PC0", 0),
            sw("b", "PC1", 2000),
            sw("b", "PC2", 0),
            sw("c", "PC2", 0)
        );
        let e = errors(&run_on(MUX, &bad));
        for want in [
            "power[0].name = \"Rail\"",
            "power[1].settle_ms = 2000",
            "power[2].name = \"b\": listed twice",
            "PC2 is used in two places: power[2] b and power[3] c",
        ] {
            assert!(e.iter().any(|m| m.contains(want)), "{want}: {e:?}");
        }
        // active_low is required.
        assert!(
            crate::board::parse("[board]\nname = \"T\"\nmcu = \"x\"\nuid = \"t\"\n[[power]]\nname = \"a\"\npin = \"PC0\"\n")
                .is_err()
        );
    }

    #[test]
    fn idle_selects_belong_to_an_spi_bus_and_to_no_one_else() {
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"\n{SPI1}idle_cs = [\"PC0\", \"PC1\"]\n[sensor.imu0]\ntype = \"icm42688p\"\nbus = \"spi1\"\ncs = \"PC2\"\n"
            ),
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"\n{SPI1}idle_cs = [\"PC2\"]\n[sensor.imu0]\ntype = \"icm42688p\"\nbus = \"spi1\"\ncs = \"PC2\"\n"
            ),
        );
        assert!(says(&r, "PC2 is used in two places"), "{:?}", r.diagnostics);
        let r = run("[bus.i2c1]\nscl = \"PA0\"\nsda = \"PA1\"\nidle_cs = [\"PC1\"]\n");
        assert!(says(
            &r,
            "bus.i2c1.idle_cs: chip selects belong to an SPI bus"
        ));
    }

    #[test]
    fn a_storage_chip_needs_a_known_kind_and_an_spi_bus_without_an_imu() {
        let st = |kind: &str, bus: &str| {
            std::format!("[storage.params]\nkind = \"{kind}\"\nbus = \"{bus}\"\ncs = \"PC0\"\n")
        };
        let ok = std::format!("supply = \"ldo\"\n{SPI1}{}", st("fram", "spi1"));
        assert!(
            !run_on(MUX, &ok).has_errors(),
            "{:?}",
            run_on(MUX, &ok).diagnostics
        );
        assert!(says(
            &run_on(
                MUX,
                &std::format!("supply = \"ldo\"\n{SPI1}{}", st("eeprom", "spi1"))
            ),
            "unknown storage kind"
        ));
        assert!(says(
            &run_on(
                MUX,
                &std::format!("supply = \"ldo\"\n{}", st("fram", "spi2"))
            ),
            "no such [bus.spi2]"
        ));
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"\n{SPI1}{}[sensor.imu0]\ntype = \"icm42688p\"\nbus = \"spi1\"\ncs = \"PC1\"\n",
                st("fram", "spi1")
            ),
        );
        assert!(says(&r, "storage.params and sensor.imu0 share bus `spi1`"));
        let r = run_on(
            MUX,
            &std::format!("supply = \"ldo\"\n{SPI1}{}size = 0\n", st("fram", "spi1")),
        );
        assert!(says(&r, "storage.params.size = 0"));
        let r = run(
            "[bus.i2c1]\nscl = \"PA0\"\nsda = \"PA1\"\n[storage.params]\nkind = \"fram\"\nbus = \"i2c1\"\ncs = \"PC1\"\n",
        );
        assert!(says(&r, "the storage chip needs an SPI bus"));
    }

    #[test]
    fn a_heater_is_a_pin_or_the_coprocessor_not_both() {
        assert!(!run("[heater]\ncoprocessor = true\ntarget_c = 45").has_errors());
        assert!(!run("[heater]\npin = \"PC1\"\nactive_low = false").has_errors());
        for (text, want) in [
            (
                "[heater]\ntarget_c = 45",
                "either a pin of this MCU or coprocessor",
            ),
            (
                "[heater]\npin = \"PC1\"\nactive_low = true\ncoprocessor = true",
                "either a pin",
            ),
            ("[heater]\npin = \"PC1\"", "heater.active_low is required"),
            (
                "[heater]\ncoprocessor = true\nactive_low = true",
                "belongs to heater.pin",
            ),
            (
                "[heater]\ncoprocessor = true\ntarget_c = 90",
                "heater.target_c = 90",
            ),
            (
                "[heater]\npin = \"PC1\"\nactive_low = true\n[adc]\nbattery = \"PC1\"",
                "PC1 is used in two places",
            ),
        ] {
            assert!(
                says(&run(text), want),
                "{want}: {:?}",
                run(text).diagnostics
            );
        }
    }

    #[test]
    fn alternatives_are_checked_like_the_type_and_an_unknown_chip_is_a_warning() {
        let imu = |alts: &str| {
            run_on(
                MUX,
                &std::format!(
                    "supply = \"ldo\"\n{SPI1}[sensor.imu0]\ntype = \"icm42688p\"\nalternatives = [{alts}]\nbus = \"spi1\"\ncs = \"PC0\"\n"
                ),
            )
        };
        let r = imu("\"icm20602\", \"icm45686\"");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert!(r.diagnostics.iter().any(|d| {
            d.severity == Severity::Warning
                && d.message
                    .contains("alternatives[1] = \"icm45686\": no imu driver for this chip yet")
        }));
        assert!(says(&imu("\"icm42688p\""), "listed twice"));
        assert!(says(&imu("\"icm20602\", \"icm20602\""), "listed twice"));
        assert!(says(
            &imu("\"dps310\""),
            "a driver of another family, not imu"
        ));
        assert!(says(&imu("\"ICM 45686\""), "a chip id is lowercase"));
        assert!(says(&imu("\"bmi088\""), "driver expects a i2c bus"));
        assert!(says(&imu("\"mock-imu\""), "test-only driver"));
    }

    #[test]
    fn a_compass_inside_an_imu_shares_its_chip_select_and_needs_that_imu_listed() {
        let imu = "[sensor.imu0]
type = \"icm20948\"
bus = \"spi1\"
cs = \"PC0\"
";
        let mag = "[sensor.mag0]
type = \"ak09916\"
bus = \"spi1\"
cs = \"PC0\"
";
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"
{SPI1}{imu}{mag}"
            ),
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert!(!says(&r, "used in two places"));
        // Without the IMU that holds it, the compass cannot be reached.
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"
{SPI1}{mag}"
            ),
        );
        assert!(says(
            &r,
            "\"ak09916\" on SPI is read through an icm20948: no icm20948 is listed on spi1 at cs PC0"
        ));
        // Any other chip at the IMU's select is still a conflict.
        let baro = "[sensor.baro0]
type = \"ms5611\"
bus = \"spi1\"
cs = \"PC0\"
";
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"
{SPI1}{imu}{baro}"
            ),
        );
        assert!(says(&r, "PC0 is used in two places"));
    }

    #[test]
    fn a_chip_on_an_interface_its_driver_does_not_read_yet_is_a_warning() {
        // A manifest whose MS5611 has no SPI module (as before BC7f).
        let manifest = include_str!("../../drivers/manifest.toml").replace(
            "spi_module = \"baro::ms5611_spi\"",
            "other_buses = [\"spi\"]",
        );
        let drivers = crate::drivers::DriverCatalog::parse(&manifest).unwrap();
        let mcu = crate::mcu::parse(MUX).unwrap();
        let text = std::format!(
            "[board]\nname = \"T\"\nmcu = \"{}\"\nuid = \"t\"\nsupply = \"ldo\"\n{SPI1}[sensor.baro0]\ntype = \"ms5611\"\nbus = \"spi1\"\ncs = \"PC0\"\n",
            mcu.mcu.name
        );
        let r = lint(&crate::board::parse(&text).unwrap(), &mcu, &drivers);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert!(says(
            &r,
            "the chip also has an SPI interface, but the driver reads it over I2C only"
        ));
        // With its SPI module (the real manifest): read there, no warning.
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"\n{SPI1}[sensor.baro0]\ntype = \"ms5611\"\nbus = \"spi1\"\ncs = \"PC0\"\n"
            ),
        );
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        assert!(!says(&r, "the chip also has an SPI interface"));
        // DPS310: no other interface listed, still an error.
        let r = run_on(
            MUX,
            &std::format!(
                "supply = \"ldo\"\n{SPI1}[sensor.baro0]\ntype = \"dps310\"\nbus = \"spi1\"\ncs = \"PC0\"\n"
            ),
        );
        assert!(says(&r, "driver expects a i2c bus, sensor is on spi"));
    }

    #[test]
    fn a_broken_mcu_table_is_reported_on_its_boards() {
        let r = run_on(
            &MUX.replace(
                "[dma.spi1_rx]\nrequest = 37",
                "[dma.spi1_rx]\noptions = [{ dma = 1, stream = 0, channel = 3 }]",
            ),
            "supply = \"ldo\"",
        );
        assert!(
            says(
                &r,
                "mcu/muxmcu.toml: [dma.spi1_rx] options: the table has a [dma_mux]"
            ),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn the_vector_table_alignment_comes_from_the_table() {
        let mcu = MCU.replace("vector_table_align = 512", "vector_table_align = 1024");
        assert!(says(
            &run_on(&mcu, "app_offset = 0x4200"),
            "multiple of 0x400"
        ));
        // Without the field: the architecture's 128 bytes.
        let mcu = MCU.replace("vector_table_align = 512\n", "");
        assert!(!run_on(&mcu, "app_offset = 0x4080").has_errors());
        assert!(says(
            &run_on(&mcu, "app_offset = 0x4040"),
            "multiple of 0x80"
        ));
    }

    #[test]
    fn a_usb_stream_alone_is_a_valid_log_destination() {
        let r = run("[log.dest.usb]\nmax_mode = 2");
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
    }

    #[test]
    fn a_flash_destination_needs_a_flash_sensor() {
        let r = run("[log]\ndefault = \"usb\"\n[log.dest.flash]\n[log.dest.usb]");
        assert!(says(&r, "no flash sensor"), "{:?}", r.diagnostics);
        assert!(!says(&r, "log.default"));
    }

    #[test]
    fn unknown_or_unready_destinations_and_bad_limits_are_rejected() {
        assert!(says(&run("[log.dest.sd]"), "unknown log destination"));
        let r = run("[log.dest.internal]\naddress = 0x080E0000\nsize = 131072\nmax_mode = 1");
        assert!(says(&r, "not supported by the firmware yet"));
        assert!(says(
            &run("[log.dest.usb]\nmax_mode = 3"),
            "expected 1 (normal) or 2"
        ));
        assert!(says(
            &run("[log.dest.usb]\nsize = 4096"),
            "belong to a memory region only"
        ));
        assert!(says(&run("[log]"), "lists no destination"));
    }

    #[test]
    fn two_destinations_need_a_default_that_is_one_of_them() {
        let base = "[bus.spi1]\nsck = \"PA0\"\nmiso = \"PA1\"\nmosi = \"PA2\"\n\
                    [sensor.flash0]\ntype = \"w25q\"\nbus = \"spi1\"\ncs = \"PC1\"\n";
        let r = run(&std::format!("{base}[log.dest.flash]\n[log.dest.usb]"));
        assert!(says(&r, "log.default is required"));
        let r = run(&std::format!(
            "{base}[log]\ndefault = \"sd\"\n[log.dest.flash]\n[log.dest.usb]"
        ));
        assert!(says(&r, "not one of the listed"));
        // (The test MCU table has no SPI functions: only the log findings
        // are looked at.)
        let r = run(&std::format!(
            "{base}[log]\ndefault = \"flash\"\n[log.dest.flash]\n[log.dest.usb]"
        ));
        assert!(!says(&r, "log."), "{:?}", r.diagnostics);
        // A flash the board has but does not offer is worth a look.
        let r = run(&std::format!("{base}[log.dest.usb]"));
        assert!(r.diagnostics.iter().any(|d| d.severity == Severity::Warning
            && d.message.contains("not offered as a log destination")));
    }
}
