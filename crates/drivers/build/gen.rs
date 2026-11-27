// SPDX-License-Identifier: BSD-3-Clause
//! Driver enum generator (ADR-0007): `manifest.toml` -> `devices.rs`.
//!
//! Shared by `build.rs` and the library's unit tests (schema tests), so it
//! must only use `std` + `serde` + `toml`.
//!
//! Two kinds of driver families exist:
//! - **attached** (`imu`, `baro`, `mag`, `flash`): a register-mapped chip on SPI or I2C. The
//!   generated enum is generic over the bus types and `create()` takes a
//!   `BusHandle`.
//! - **stream** (`gnss`, `rc`): a byte-stream protocol on a UART. The
//!   platform owns the UART and feeds bytes; `create()` takes no bus.
//!
//! Adding a new family = one `Kind` constant + one manifest table + the
//! trait module. Adding a driver to an existing family = module + manifest
//! entry only.
//!
//! Two forms of entry are read (ADR-0047 DM1): the family tables above
//! (`[[imu]]`, ...) and `[[chip]]`, which declares what a chip measures
//! (`measures`), the buses it accepts (`buses`), its dies and the chips it
//! hosts. Until the per-measurement contracts (DM4) a `[[chip]]` entry
//! still lands in one family enum, derived from its measurements; within a
//! family the chips follow that family's table entries, so a mechanical
//! move from one form to the other generates the same code. `[set.*]`
//! tables name the driver sets a board picks; they are checked here.
//!
//! Which IMU, barometer and compass drivers an image compiles is the
//! board's (ADR-0047 DM2): `build.rs` hands [`generate`] the chip ids of the
//! board file and its external sets (`oxi_board::drivers::image_chips`), or
//! `None` for every driver (host builds). GNSS, RC and storage drivers are
//! always compiled.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use serde::Deserialize;

#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct Manifest {
    #[serde(default)]
    imu: Vec<Entry>,
    #[serde(default)]
    baro: Vec<Entry>,
    #[serde(default)]
    mag: Vec<Entry>,
    #[serde(default)]
    gnss: Vec<Entry>,
    #[serde(default)]
    rc: Vec<Entry>,
    #[serde(default)]
    flash: Vec<Entry>,
    #[serde(default)]
    chip: Vec<Chip>,
    #[serde(default)]
    set: BTreeMap<String, Set>,
}

/// Measurements a chip can declare (ADR-0047 §3.1).
const MEASURES: &[&str] = &["accel", "gyro", "mag", "baro", "temp"];

/// A `[[chip]]` entry (ADR-0047 §3.1-3.3).
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Chip {
    id: String,
    module: String,
    /// Bus kinds the chip is read over; the first is `module`'s, a second
    /// (`spi`) is read by `spi_module` until the bus adapters (DM4).
    buses: Vec<String>,
    measures: Vec<String>,
    /// Die name -> the measurements of that die (a two-die package).
    #[serde(default)]
    dies: BTreeMap<String, Vec<String>>,
    /// Chips this one holds behind it (`icm20948` -> `ak09916`).
    #[serde(default)]
    hosts: Vec<String>,
    #[serde(default)]
    test_only: bool,
    #[serde(default)]
    verified: bool,
    #[serde(default)]
    other_buses: Vec<String>,
    spi_module: Option<String>,
    spi_via: Option<String>,
}

/// A `[set.<name>]` table: chips a board's external buses are probed for.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Set {
    chips: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    id: String,
    module: String,
    bus: String,
    #[serde(default)]
    test_only: bool,
    /// Run on a real board (read by boardlint, not by the generator).
    #[serde(default)]
    #[allow(dead_code)]
    verified: bool,
    /// Interfaces the chip has beyond `bus` that the driver does not use
    /// yet (read by boardlint, not by the generator).
    #[serde(default)]
    #[allow(dead_code)]
    other_buses: Vec<String>,
    /// Module that reads an `i2c` chip over SPI (compiled with the chip).
    spi_module: Option<String>,
    /// The chip the SPI module reaches this one through (read by
    /// boardlint, not by the generator).
    #[serde(default)]
    #[allow(dead_code)]
    spi_via: Option<String>,
}

/// How a driver family reaches its hardware.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Attach {
    /// SPI device or I2C bus + address.
    Bus,
    /// UART byte stream owned by the platform.
    Stream,
}

struct Kind {
    key: &'static str,
    enum_name: &'static str,
    trait_path: &'static str,
    attach: Attach,
    /// Every driver of the family has `release(self) -> bus`: the enum gets
    /// `release(self, addr)`, handing the bus back after a failed probe.
    releases: bool,
    /// `(signature, call)` pairs forwarded by the generated trait impl.
    methods: &'static [(&'static str, &'static str)],
}

const IMU: Kind = Kind {
    key: "imu",
    enum_name: "ImuDevice",
    trait_path: "crate::imu::Imu",
    attach: Attach::Bus,
    releases: false,
    methods: &[
        ("fn init(&mut self) -> Result<(), DriverError>", "init()"),
        (
            "fn read(&mut self, t: Timestamp) -> Result<ImuSample, DriverError>",
            "read(t)",
        ),
        ("fn caps(&self) -> ImuCaps", "caps()"),
    ],
};

const BARO: Kind = Kind {
    key: "baro",
    enum_name: "BaroDevice",
    trait_path: "crate::baro::Baro",
    attach: Attach::Bus,
    releases: true,
    methods: &[
        ("fn init(&mut self) -> Result<(), DriverError>", "init()"),
        (
            "fn read(&mut self, t: Timestamp) -> Result<BaroSample, DriverError>",
            "read(t)",
        ),
        ("fn caps(&self) -> BaroCaps", "caps()"),
    ],
};

const MAG: Kind = Kind {
    key: "mag",
    enum_name: "MagDevice",
    trait_path: "crate::mag::Mag",
    attach: Attach::Bus,
    releases: false,
    methods: &[
        ("fn init(&mut self) -> Result<(), DriverError>", "init()"),
        (
            "fn read(&mut self, t: Timestamp) -> Result<MagSample, DriverError>",
            "read(t)",
        ),
        ("fn caps(&self) -> MagCaps", "caps()"),
    ],
};

const FLASH: Kind = Kind {
    key: "flash",
    enum_name: "FlashDevice",
    trait_path: "crate::flash::Flash",
    attach: Attach::Bus,
    releases: false,
    methods: &[
        ("fn init(&mut self) -> Result<(), DriverError>", "init()"),
        ("fn capacity(&self) -> u32", "capacity()"),
        ("fn busy(&mut self) -> Result<bool, DriverError>", "busy()"),
        (
            "fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), DriverError>",
            "read(addr, buf)",
        ),
        (
            "fn program(&mut self, addr: u32, data: &[u8]) -> Result<(), DriverError>",
            "program(addr, data)",
        ),
        (
            "fn erase_block(&mut self, addr: u32) -> Result<(), DriverError>",
            "erase_block(addr)",
        ),
    ],
};

const GNSS: Kind = Kind {
    key: "gnss",
    enum_name: "GnssDevice",
    trait_path: "crate::gnss::Gnss",
    attach: Attach::Stream,
    releases: false,
    methods: &[
        (
            "fn configure(&self, out: &mut [u8]) -> usize",
            "configure(out)",
        ),
        (
            "fn push(&mut self, byte: u8, t: Timestamp) -> Option<GnssFix>",
            "push(byte, t)",
        ),
    ],
};

const RC: Kind = Kind {
    key: "rc",
    enum_name: "RcDevice",
    trait_path: "crate::rc::Rc",
    attach: Attach::Stream,
    releases: false,
    methods: &[
        (
            "fn push(&mut self, byte: u8, t: Timestamp) -> Option<RcInput>",
            "push(byte, t)",
        ),
        ("fn idle(&mut self)", "idle()"),
    ],
};

/// The families whose drivers a board selects (ADR-0047 §4.1); the others
/// (GNSS, RC, storage) are always compiled.
const SELECTED_FAMILIES: &[&str] = &["imu", "baro", "mag"];

/// What [`generate`] produced.
pub struct Generated {
    /// `devices.rs`.
    pub code: String,
    /// Ids compiled into the enums (test-only drivers excluded): each
    /// becomes `cfg(oxi_driver = "<id>")` for hand-written code that names
    /// a driver (the compass probe).
    pub compiled: Vec<String>,
    /// Every id of the manifest (the cfg's allowed values).
    pub all: Vec<String>,
}

/// Generates `devices.rs` from the manifest text. `selected`: the IMU,
/// barometer and compass ids the image compiles (an id of another family
/// or of no driver is ignored); `None` compiles every driver.
///
/// # Errors
/// Schema violation, with the offending table and id in the message.
pub fn generate(manifest: &str, selected: Option<&BTreeSet<String>>) -> Result<Generated, String> {
    let mut m: Manifest = toml::from_str(manifest).map_err(|e| format!("manifest.toml: {e}"))?;

    let mut seen = BTreeSet::new();
    for (kind, entries) in [
        (&IMU, &m.imu),
        (&BARO, &m.baro),
        (&MAG, &m.mag),
        (&GNSS, &m.gnss),
        (&RC, &m.rc),
        (&FLASH, &m.flash),
    ] {
        for e in entries {
            validate(&format!("[[{}]]", kind.key), kind, e)?;
            if !seen.insert(e.id.clone()) {
                return Err(format!("manifest.toml: `{}` is defined twice", e.id));
            }
        }
    }
    let chips = std::mem::take(&mut m.chip);
    check_chip_links(&chips)?;
    for c in chips {
        let (kind, e) = chip_entry(c)?;
        validate("[[chip]]", kind, &e)?;
        if !seen.insert(e.id.clone()) {
            return Err(format!("manifest.toml: `{}` is defined twice", e.id));
        }
        match kind.key {
            "imu" => m.imu.push(e),
            "baro" => m.baro.push(e),
            _ => m.mag.push(e),
        }
    }
    check_sets(&m)?;

    let kinds: [(&Kind, &Vec<Entry>); 6] = [
        (&IMU, &m.imu),
        (&BARO, &m.baro),
        (&MAG, &m.mag),
        (&GNSS, &m.gnss),
        (&RC, &m.rc),
        (&FLASH, &m.flash),
    ];

    let mut out = String::new();
    let (mut compiled, mut all) = (Vec::new(), Vec::new());
    out.push_str("// Generated by build.rs from manifest.toml; do not edit.\n\n");
    for (kind, entries) in kinds {
        let pick = |e: &Entry| {
            e.test_only
                || !SELECTED_FAMILIES.contains(&kind.key)
                || selected.is_none_or(|s| s.contains(&e.id))
        };
        let chosen: Vec<&Entry> = entries.iter().filter(|e| pick(e)).collect();
        compiled.extend(chosen.iter().filter(|e| !e.test_only).map(|e| e.id.clone()));
        all.extend(entries.iter().map(|e| e.id.clone()));
        emit_kind(&mut out, kind, entries, &chosen);
    }
    Ok(Generated {
        code: out,
        compiled,
        all,
    })
}

/// The family enum a chip lands in until the per-measurement contracts
/// (DM4): `accel` + `gyro` is an IMU, otherwise `baro` or `mag`; exactly
/// one of the three (`temp` goes with any).
fn chip_kind(c: &Chip) -> Result<&'static Kind, String> {
    let has = |m: &str| c.measures.iter().any(|x| x == m);
    let found: Vec<&'static Kind> = [
        (has("accel") && has("gyro"), &IMU),
        (has("baro"), &BARO),
        (has("mag"), &MAG),
    ]
    .into_iter()
    .filter_map(|(yes, k)| yes.then_some(k))
    .collect();
    // A lone accelerometer or gyro beside a compass is a split chip.
    let part = (has("accel") || has("gyro")) && !(has("accel") && has("gyro"));
    match found.as_slice() {
        [k] if !part => Ok(*k),
        _ => Err(format!(
            "manifest.toml [[chip]] `{}`: measures {:?} names no single driver family \
             (accel + gyro, baro or mag); split and part chips come with ADR-0047 DM4-DM7",
            c.id, c.measures
        )),
    }
}

/// Checks a `[[chip]]` entry's own fields and turns it into the family
/// entry the enums are generated from.
fn chip_entry(c: Chip) -> Result<(&'static Kind, Entry), String> {
    let at = format!("manifest.toml [[chip]] `{}`", c.id);
    let mut m_seen = BTreeSet::new();
    for m in &c.measures {
        if !MEASURES.contains(&m.as_str()) {
            return Err(format!(
                "{at}: unknown measurement `{m}` (one of {MEASURES:?})"
            ));
        }
        if !m_seen.insert(m.as_str()) {
            return Err(format!("{at}: `{m}` is listed twice in measures"));
        }
    }
    let kind = chip_kind(&c)?;
    let bus = match c.buses.as_slice() {
        [b] => b.clone(),
        [a, b] if a == "i2c" && b == "spi" => {
            if c.spi_module.is_none() {
                return Err(format!(
                    "{at}: a second bus needs `spi_module` until the bus adapters (DM4)"
                ));
            }
            a.clone()
        }
        _ => {
            return Err(format!(
                "{at}: buses must be [\"spi\"], [\"i2c\"] or [\"i2c\", \"spi\"], got {:?}",
                c.buses
            ));
        }
    };
    if c.spi_module.is_some() && c.buses.len() != 2 {
        return Err(format!("{at}: `spi_module` needs \"spi\" in buses"));
    }
    if !c.dies.is_empty() {
        let mut on_die = BTreeSet::new();
        for (die, ms) in &c.dies {
            for x in ms {
                if !m_seen.contains(x.as_str()) {
                    return Err(format!(
                        "{at}: die `{die}` measures `{x}`, which the chip's measures lack"
                    ));
                }
                if !on_die.insert(x.as_str()) {
                    return Err(format!("{at}: `{x}` is on two dies"));
                }
            }
        }
        if on_die != m_seen {
            return Err(format!("{at}: every measurement belongs to one die"));
        }
        if c.dies.len() < 2 {
            return Err(format!("{at}: `dies` lists two or more dies"));
        }
    }
    Ok((
        kind,
        Entry {
            id: c.id,
            module: c.module,
            bus,
            test_only: c.test_only,
            verified: c.verified,
            other_buses: c.other_buses,
            spi_module: c.spi_module,
            spi_via: c.spi_via,
        },
    ))
}

/// `hosts` names other chips, and `spi_via` a chip that hosts this one.
fn check_chip_links(chips: &[Chip]) -> Result<(), String> {
    let by_id: BTreeMap<&str, &Chip> = chips.iter().map(|c| (c.id.as_str(), c)).collect();
    for c in chips {
        for h in &c.hosts {
            if h == &c.id || !by_id.contains_key(h.as_str()) {
                return Err(format!(
                    "manifest.toml [[chip]] `{}`: hosts `{h}`, which is not another [[chip]]",
                    c.id
                ));
            }
        }
        if let Some(v) = &c.spi_via
            && !by_id
                .get(v.as_str())
                .is_some_and(|h| h.hosts.contains(&c.id))
        {
            return Err(format!(
                "manifest.toml [[chip]] `{}`: spi_via `{v}` must be a [[chip]] whose hosts list `{}`",
                c.id, c.id
            ));
        }
    }
    Ok(())
}

/// A set is named like an id and lists compass or barometer drivers that
/// reach firmware, each once (IMUs enter through a board file, never a
/// set: ADR-0047 §5).
fn check_sets(m: &Manifest) -> Result<(), String> {
    let probed: BTreeMap<&str, &Entry> = m
        .baro
        .iter()
        .chain(&m.mag)
        .map(|e| (e.id.as_str(), e))
        .collect();
    for (name, set) in &m.set {
        let at = format!("manifest.toml [set.{name}]");
        if !is_id(name) {
            return Err(format!(
                "{at}: a set name starts with a lowercase letter and contains only [a-z0-9] and single dashes"
            ));
        }
        if set.chips.is_empty() {
            return Err(format!("{at}: lists no chips"));
        }
        let mut seen = BTreeSet::new();
        for c in &set.chips {
            if !seen.insert(c.as_str()) {
                return Err(format!("{at}: `{c}` is listed twice"));
            }
            if probed.get(c.as_str()).is_none_or(|e| e.test_only) {
                return Err(format!(
                    "{at}: `{c}` is not a compass or barometer driver of this manifest"
                ));
            }
        }
    }
    Ok(())
}

fn is_id(id: &str) -> bool {
    !id.is_empty()
        && id.starts_with(|c: char| c.is_ascii_lowercase())
        && id.split('-').all(|p| {
            !p.is_empty()
                && p.chars()
                    .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit())
        })
}

fn validate(table: &str, kind: &Kind, e: &Entry) -> Result<(), String> {
    let at = format!("manifest.toml {table} `{}`", e.id);
    if !is_id(&e.id) {
        return Err(format!(
            "{at}: id must start with a lowercase letter and contain only [a-z0-9] and single dashes"
        ));
    }
    let module_ok = e.module.split("::").all(|p| {
        p.starts_with(|c: char| c.is_ascii_lowercase() || c == '_')
            && p.chars()
                .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
    });
    if !module_ok {
        return Err(format!(
            "{at}: module must be a path from the crate root (e.g. `imu::mock`)"
        ));
    }
    let bus_ok = match kind.attach {
        Attach::Bus => e.bus == "spi" || e.bus == "i2c",
        Attach::Stream => e.bus == "uart",
    };
    if !bus_ok {
        let allowed = match kind.attach {
            Attach::Bus => "\"spi\" or \"i2c\"",
            Attach::Stream => "\"uart\"",
        };
        return Err(format!("{at}: bus must be {allowed}, got `{}`", e.bus));
    }
    if e.spi_module.is_some() && (e.bus != "i2c" || e.test_only) {
        return Err(format!(
            "{at}: `spi_module` is for an i2c chip that reaches firmware"
        ));
    }
    Ok(())
}

fn variant_name(id: &str) -> String {
    id.split('-')
        .map(|p| {
            let mut c = p.chars();
            c.next()
                .map(|f| f.to_ascii_uppercase().to_string() + c.as_str())
                .unwrap_or_default()
        })
        .collect()
}

fn emit_kind(out: &mut String, kind: &Kind, entries: &[Entry], compiled: &[&Entry]) {
    let gate = |e: &Entry| {
        if e.test_only {
            "#[cfg(any(test, feature = \"mock\"))]\n"
        } else {
            ""
        }
    };
    let en = kind.enum_name;
    let bus = kind.attach == Attach::Bus;
    // I2C chips that a second module reads over SPI.
    let spi_extra: Vec<(&Entry, &str)> = compiled
        .iter()
        .filter(|e| bus && e.bus == "i2c" && !e.test_only)
        .filter_map(|e| Some((*e, e.spi_module.as_deref()?)))
        .collect();
    // Generic parameters on the enum and its impls.
    let (params, bounds) = if bus {
        ("<S, I>", "<S: SpiDevice, I: I2c>")
    } else {
        ("", "")
    };

    let _ = writeln!(
        out,
        "/// Compiled-in `{key}` drivers{note}.\npub enum {en}{params} {{",
        key = kind.key,
        note = if bus {
            "; `S` is the SPI and `I` the I2C device type"
        } else {
            ""
        },
    );
    for e in compiled {
        let ty = match (bus, e.bus.as_str()) {
            (true, "spi") => "<S>",
            (true, _) => "<I>",
            (false, _) => "",
        };
        let _ = writeln!(
            out,
            "    /// `{id}` (`{b}`)\n    {g}    {v}(crate::{m}::Driver{ty}),",
            id = e.id,
            b = e.bus,
            g = gate(e),
            v = variant_name(&e.id),
            m = e.module
        );
    }
    for (e, m) in &spi_extra {
        let _ = writeln!(
            out,
            "    /// `{id}` (`spi`)\n    {v}Spi(crate::{m}::Driver<S>),",
            id = e.id,
            v = variant_name(&e.id),
        );
    }
    if bus {
        out.push_str(
            "    #[doc(hidden)]\n    \
             __Never(core::convert::Infallible, core::marker::PhantomData<(S, I)>),\n}\n\n",
        );
    } else {
        out.push_str("    #[doc(hidden)]\n    __Never(core::convert::Infallible),\n}\n\n");
    }

    let _ = writeln!(
        out,
        "impl{bounds} {en}{params} {{\n    \
         /// Ids compiled into this binary.\n    \
         pub const IDS: &'static [&'static str] = &["
    );
    for e in compiled {
        let _ = writeln!(out, "        {}\"{}\",", gate(e).trim_end(), e.id);
    }
    out.push_str(
        "    ];\n\n    \
         /// All ids in the manifest, compiled in or not.\n    \
         pub const MANIFEST_IDS: &'static [&'static str] = &[",
    );
    for e in entries {
        let _ = write!(out, "\"{}\", ", e.id);
    }
    out.push_str("];\n\n");
    // The id of the driver in use (for status lines and logs).
    out.push_str(
        "    /// The manifest id of this driver.\n    \
         #[must_use]\n    \
         pub fn id(&self) -> &'static str {\n        match self {\n",
    );
    for e in compiled {
        let _ = writeln!(
            out,
            "            {}Self::{}(_) => \"{}\",",
            gate(e).trim_end(),
            variant_name(&e.id),
            e.id
        );
    }
    for (e, _) in &spi_extra {
        let _ = writeln!(
            out,
            "            Self::{}Spi(_) => \"{}\",",
            variant_name(&e.id),
            e.id
        );
    }
    let never_id = if bus {
        "Self::__Never(n, _)"
    } else {
        "Self::__Never(n)"
    };
    let _ = writeln!(
        out,
        "            {never_id} => match *n {{}},\n        }}\n    }}\n"
    );
    if bus && kind.releases {
        out.push_str(
            "    /// Ends the driver and hands its bus back; an I2C driver's with\n    \
             /// `addr` (the address it was created at).\n    \
             #[allow(unused_variables)]\n    \
             pub fn release(self, addr: u8) -> BusHandle<S, I> {\n        match self {\n",
        );
        for e in compiled {
            let hand = if e.bus == "spi" {
                "BusHandle::Spi(d.release())"
            } else {
                "BusHandle::I2c(d.release(), addr)"
            };
            let _ = writeln!(
                out,
                "            {}Self::{}(d) => {hand},",
                gate(e).trim_end(),
                variant_name(&e.id)
            );
        }
        for (e, _) in &spi_extra {
            let _ = writeln!(
                out,
                "            Self::{}Spi(d) => BusHandle::Spi(d.release()),",
                variant_name(&e.id)
            );
        }
        out.push_str("            Self::__Never(n, _) => match n {},\n        }\n    }\n\n");
    }

    if bus {
        out.push_str(
            "    /// Builds the driver named by `id` on `bus`; on failure the bus is\n    \
             /// handed back.\n    \
             ///\n    \
             /// # Errors\n    \
             /// Unknown id, id not compiled in, or wrong bus type.\n    \
             #[allow(unused_variables)]\n    \
             pub fn create(\n        id: &str,\n        bus: BusHandle<S, I>,\n        \
             sensor: SensorId,\n    ) -> Result<Self, (DriverError, BusHandle<S, I>)> {\n        \
             match (id, bus) {\n",
        );
        for e in compiled {
            let v = variant_name(&e.id);
            let arm = if e.bus == "spi" {
                format!(
                    "BusHandle::Spi(b)) => Ok(Self::{v}(crate::{}::Driver::new(b, sensor)))",
                    e.module
                )
            } else {
                format!(
                    "BusHandle::I2c(b, addr)) => Ok(Self::{v}(crate::{}::Driver::new(b, addr, sensor)))",
                    e.module
                )
            };
            let _ = writeln!(
                out,
                "            {}(\"{}\", {arm},",
                gate(e).trim_end(),
                e.id
            );
        }
        for (e, m) in &spi_extra {
            let _ = writeln!(
                out,
                "            (\"{}\", BusHandle::Spi(b)) => Ok(Self::{}Spi(crate::{m}::Driver::new(b, sensor))),",
                e.id,
                variant_name(&e.id)
            );
        }
        out.push_str(
            "            (id, bus) if Self::IDS.contains(&id) => Err((DriverError::BusMismatch, bus)),\n            \
             (id, bus) if Self::MANIFEST_IDS.contains(&id) => Err((DriverError::NotCompiled, bus)),\n            \
             (_, bus) => Err((DriverError::UnknownDriver, bus)),\n        }\n    }\n}\n\n",
        );
    } else {
        out.push_str(
            "    /// Builds the protocol driver named by `id`.\n    \
             ///\n    \
             /// # Errors\n    \
             /// Unknown id or id not compiled in.\n    \
             #[allow(unused_variables)]\n    \
             pub fn create(id: &str, sensor: SensorId) -> Result<Self, DriverError> {\n        \
             match id {\n",
        );
        for e in compiled {
            let _ = writeln!(
                out,
                "            {}\"{}\" => Ok(Self::{}(crate::{}::Driver::new(sensor))),",
                gate(e).trim_end(),
                e.id,
                variant_name(&e.id),
                e.module
            );
        }
        out.push_str(
            "            id if Self::MANIFEST_IDS.contains(&id) => Err(DriverError::NotCompiled),\n            \
             _ => Err(DriverError::UnknownDriver),\n        }\n    }\n}\n\n",
        );
    }

    // Trait impl: one match per method. With no variants (a board with no
    // driver of this family) the arguments are unused.
    let _ = writeln!(
        out,
        "#[allow(unused_variables)]\nimpl{bounds} {} for {en}{params} {{",
        kind.trait_path
    );
    let never = if bus {
        "Self::__Never(n, _)"
    } else {
        "Self::__Never(n)"
    };
    for (sig, call) in kind.methods {
        let _ = writeln!(out, "    {sig} {{\n        match self {{");
        for e in compiled {
            let _ = writeln!(
                out,
                "            {}Self::{}(d) => d.{call},",
                gate(e).trim_end(),
                variant_name(&e.id)
            );
        }
        for (e, _) in &spi_extra {
            let _ = writeln!(
                out,
                "            Self::{}Spi(d) => d.{call},",
                variant_name(&e.id)
            );
        }
        let _ = writeln!(
            out,
            "            {never} => match *n {{}},\n        }}\n    }}"
        );
    }
    out.push_str("}\n\n");
}
