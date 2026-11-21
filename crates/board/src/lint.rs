// SPDX-License-Identifier: Apache-2.0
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
    fn schema(&mut self, m: String) {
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
    pin: Pin,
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
        Some(d) => {
            if let Some(b) = bus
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

    check_board_values(board, &mut r);
    let usages = collect_usages(board, mcu, &mut r);
    check_conflicts(&usages, mcu, &mut r);
    check_i2c_addresses(board, &mut r);
    check_adc(board, mcu, &mut r);
    check_drivers(board, drivers, &mut r);
    warn_unverified_drivers(board, drivers, &mut r);
    check_log_flash_bus(board, &mut r);
    check_log_dests(board, &mut r);
    check_osd(board, &mut r);
    check_port_functions(board, mcu, &mut r);
    let requests = build_requests(board, mcu, &mut r);
    if !r.has_errors() {
        solve_and_report(&requests, &mut r);
        if !r.has_errors() {
            solve_capture(board, mcu, &requests, &mut r);
        }
    }
    warn_unverified(&usages, &requests, board, mcu, &mut r);
    r
}

/// The Cortex-M vector table must sit on a boundary of its size rounded up
/// to a power of two; 512 bytes covers every STM32F4 (up to 128 vectors).
const VECTOR_TABLE_ALIGN: u32 = 512;

/// Plain values: the application offset, the loop rate, output
/// frequencies, UART extras.
fn check_board_values(board: &BoardDef, r: &mut Report) {
    if let Some(off) = board.board.app_offset
        && off % VECTOR_TABLE_ALIGN != 0
    {
        r.schema(format!(
            "board.app_offset = {off:#x}: must be a multiple of {VECTOR_TABLE_ALIGN:#x} (vector table alignment)"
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
        match (o.protocol.takes_pwm_hz(), o.pwm_hz) {
            (true, Some(0)) => r.schema(format!("out.{name}.pwm_hz = 0: must be above 0")),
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

fn collect_usages(board: &BoardDef, mcu: &McuDef, r: &mut Report) -> Vec<Usage> {
    let mut out = Vec::new();
    let mut add = |r: &mut Report, text: &str, place: String, af: Option<String>| {
        let Some(pin) = Pin::parse(text) else {
            r.schema(format!(
                "{place} = \"{text}\": invalid pin name (expected: PA0..PK15)"
            ));
            return;
        };
        if !mcu.pin.contains_key(text) {
            r.schema(format!(
                "{place} = \"{text}\": pin is not in the {} table (if the pin exists, fix mcu/{}.toml)",
                mcu.mcu.name, mcu.mcu.name
            ));
            return;
        }
        out.push(Usage { pin, place, af });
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
        if let Some(cs) = &s.cs {
            add(r, cs, format!("sensor.{name}.cs"), None);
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
    let mut seen: BTreeMap<Pin, &str> = BTreeMap::new();
    for u in usages {
        if let Some(first) = seen.get(&u.pin) {
            r.resource(format!(
                "{} is used in two places: {first} and {}",
                u.pin, u.place
            ));
        } else {
            seen.insert(u.pin, &u.place);
        }
        let Some(af) = &u.af else { continue };
        let pin_name = u.pin.to_string();
        let caps = &mcu.pin[&pin_name];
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

    for name in board.bus.keys().filter(|n| bus_kind(n) == Some("spi")) {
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
                options: d
                    .options
                    .iter()
                    .map(|s| Choice {
                        label: s.to_string(),
                        res: std::vec![Res::Exclusive(stream_key(s))],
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
                if !o.protocol.needs_dma() {
                    options.push(Choice {
                        label: ch.to_string(),
                        res: base,
                    });
                    continue;
                }
                match mcu.dma.get(ch) {
                    None => missing_dma.push(ch),
                    Some(d) => {
                        for s in &d.options {
                            let mut res = base.clone();
                            res.push(Res::Exclusive(stream_key(s)));
                            options.push(Choice {
                                label: format!("{ch} + {s}"),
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

fn stream_key(s: &crate::DmaSlot) -> String {
    format!("dma{}.s{}", s.dma, s.stream)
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
    r.resource(format!(
        "{}: no timer/DMA choice without a conflict; choices: {}",
        bad.name,
        detail.join("; ")
    ));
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
            for s in d
                .options
                .iter()
                .filter(|s| mcu.mcu.gpio_dma.contains(&s.dma))
            {
                options.push(Choice {
                    label: format!("{name} + {s}"),
                    res: std::vec![
                        Res::Exclusive(stream_key(s)),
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
    let mut pins: Vec<Pin> = usages
        .iter()
        .map(|u| u.pin)
        .filter(|p| mcu.pin.get(&p.to_string()).is_some_and(|c| !c.verified))
        .collect();
    pins.sort();
    pins.dedup();
    let pins: Vec<String> = pins.iter().map(Pin::to_string).collect();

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

    if !pins.is_empty() || !dma.is_empty() {
        r.push(
            Severity::Warning,
            Level::Resource,
            format!(
                "unverified {} entries in use — pin: [{}], dma: [{}]",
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
    fn same_board_gives_the_same_assignment() {
        let k = "[out.motor]\npins = [\"PA0\", \"PA1\"]\nprotocol = \"dshot600\"";
        assert_eq!(run(k).assignment, run(k).assignment);
    }

    fn says(r: &Report, text: &str) -> bool {
        r.diagnostics.iter().any(|d| d.message.contains(text))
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
