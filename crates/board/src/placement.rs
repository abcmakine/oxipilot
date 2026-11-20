// SPDX-License-Identifier: Apache-2.0
//! Which task runs on which core and executor (ADR-0031, stage P2), and
//! which bus lane each topic needs for it (stage P4).
//!
//! Three tables are joined here, at build time and in boardlint, never at
//! run time:
//!
//! - the firmware's **task manifest** (`crates/firmware/tasks.toml`,
//!   [`TaskManifest`]): every task, what it publishes and reads, which
//!   peripheral classes it needs, which executor kind it runs on, and how
//!   it is started;
//! - the **MCU file** (`mcu/*.toml`): its cores (`[[core]]`,
//!   [`crate::mcu::CoreDef`]) and the arrangement a board without a
//!   `[placement]` gets (`[placement_default]`);
//! - the **board file**: an optional `[placement]` ([`Placement`]).
//!
//! [`lint`] checks the arrangement and returns it resolved ([`Resolved`]):
//! per core and executor kind, the tasks to spawn **in manifest order**
//! and the one awaited last as the executor's root, and per topic its lane
//! (`Local` on one core, `Smp` across cores of one image, `Shm` across
//! images). The firmware's `build.rs` turns that into code, the topic
//! types through [`topics_rs`]. Placement decides **where** a task
//! runs; **whether** it runs (the GNSS is in the board image) stays a boot
//! decision of the firmware (ADR-0008).

use std::collections::{BTreeMap, BTreeSet};
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use serde::Deserialize;

use crate::board::BoardDef;
use crate::lint::Report;
use crate::mcu::McuDef;

/// Peripheral classes a task can need (`needs`) and a core can reach
/// (`[[core]] peripherals`).
pub const PERIPHERAL_CLASSES: &[&str] = &[
    "usb", "uart", "spi", "i2c", "adc", "timer", "dma", "gpio", "flash",
];

/// The executor kinds of a core: `io` is an interrupt executor pended by
/// one of the core's `swi` interrupts; `thread` is thread mode.
pub const EXECUTOR_KINDS: &[&str] = &["io", "thread"];

/// The firmware's task manifest (`crates/firmware/tasks.toml`).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TaskManifest {
    /// The tasks, in start order (an array: TOML tables have no order).
    #[serde(default)]
    pub task: Vec<TaskDef>,
    /// The bus topics, by name.
    #[serde(default)]
    pub topic: BTreeMap<String, TopicDef>,
    /// The control interrupt, as a task (always on the control core).
    pub control: ControlDef,
}

/// One `[[task]]` of the manifest.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TaskDef {
    /// The name a placement uses.
    pub name: String,
    /// Topics it publishes.
    #[serde(default)]
    pub publishes: Vec<String>,
    /// Topics it reads.
    #[serde(default)]
    pub reads: Vec<String>,
    /// Peripheral classes its core must reach ([`PERIPHERAL_CLASSES`]).
    #[serde(default)]
    pub needs: Vec<String>,
    /// May run on a core other than the control core (default true).
    #[serde(default = "yes")]
    pub movable: bool,
    /// The executor kind it runs on ([`EXECUTOR_KINDS`], default `io`).
    #[serde(default = "io")]
    pub executor: String,
    /// Awaited as its executor's root after the spawns, instead of being
    /// spawned; at most one per executor.
    #[serde(default)]
    pub root: bool,
    /// Spawned by another task's start code, not by the generated list;
    /// it must be placed with that task (same core and executor).
    #[serde(default)]
    pub started_by: Option<String>,
}

/// One `[topic.<name>]` of the manifest.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TopicDef {
    /// The message type (Rust path).
    #[serde(rename = "type")]
    pub kind: String,
    /// Ring depth.
    pub depth: u16,
    /// The message type implements `oxi_plain::Plain`, so the topic may
    /// cross a core (ADR-0031 §4). A topic whose ends are on two cores is
    /// rejected without it, and the generated `Smp` alias would not compile
    /// for a type that lacks the trait: the manifest, the lint and the
    /// compiler agree.
    #[serde(default)]
    pub plain: bool,
}

/// The manifest's `[control]` section.
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ControlDef {
    /// Topics the control interrupt publishes.
    #[serde(default)]
    pub publishes: Vec<String>,
    /// Topics it reads.
    #[serde(default)]
    pub reads: Vec<String>,
}

const fn yes() -> bool {
    true
}

fn io() -> String {
    "io".to_string()
}

/// A board's `[placement]` or an MCU's `[placement_default]`: the control
/// core and, per core, the tasks of each executor kind.
#[derive(Debug, Deserialize, Clone)]
pub struct Placement {
    /// The core that runs the control interrupt.
    pub control: String,
    /// Core id -> its tasks.
    #[serde(flatten)]
    pub cores: BTreeMap<String, CoreTasks>,
}

/// The tasks of one core, per executor kind.
#[derive(Debug, Deserialize, Clone, Default)]
#[serde(deny_unknown_fields)]
pub struct CoreTasks {
    /// Tasks on the core's interrupt executor.
    #[serde(default)]
    pub io: Option<TaskList>,
    /// Tasks in thread mode.
    #[serde(default)]
    pub thread: Option<TaskList>,
}

/// A list of task names, or `"*"`: every task not named elsewhere.
#[derive(Debug, Deserialize, Clone)]
#[serde(untagged)]
pub enum TaskList {
    /// `"*"`.
    Rest(String),
    /// Named tasks.
    Names(Vec<String>),
}

/// The arrangement after [`lint`]: one entry per core of the MCU, in MCU
/// order, and one per topic of the manifest, in name order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Resolved {
    /// The control core's id.
    pub control: String,
    /// Every core of the MCU.
    pub cores: Vec<CorePlan>,
    /// Every topic of the manifest, with the lane its placement needs.
    pub topics: Vec<TopicPlan>,
}

/// The `oxi-bus` lane of a topic, from where its ends run (ADR-0031 §3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopicLane {
    /// The publishers and every reader are on one core (or nobody uses it).
    Local,
    /// Ends on more than one core of one image.
    Smp,
    /// Ends on more than one image; the lane does not exist yet (ADR-0031
    /// P6), so no topic source can be generated for it.
    Shm,
}

impl TopicLane {
    /// The lane type's name in `oxi_bus`.
    pub fn name(self) -> &'static str {
        match self {
            TopicLane::Local => "Local",
            TopicLane::Smp => "Smp",
            TopicLane::Shm => "Shm",
        }
    }
}

/// One topic after [`lint`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TopicPlan {
    /// The manifest name (`[topic.<name>]`).
    pub name: String,
    /// The message type (Rust path, as in the manifest).
    pub kind: String,
    /// Ring depth.
    pub depth: u16,
    /// Marked `plain = true` in the manifest.
    pub plain: bool,
    /// The lane its ends need.
    pub lane: TopicLane,
    /// The cores its publishers and readers run on, in MCU order (the
    /// control core when the control interrupt is an end).
    pub cores: Vec<String>,
    /// The images of those cores, ascending.
    pub images: Vec<u8>,
}

/// One core's executors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CorePlan {
    /// Core id.
    pub id: String,
    /// The image (build) it belongs to.
    pub image: u8,
    /// Its software interrupts, in MCU order.
    pub swi: Vec<String>,
    /// The interrupt executor.
    pub io: Slot,
    /// Thread mode.
    pub thread: Slot,
}

/// The tasks of one executor.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Slot {
    /// Spawned by the generated list, in manifest order.
    pub spawns: Vec<String>,
    /// Awaited last, as the executor's root.
    pub root: Option<String>,
    /// `(task, starter)`: spawned by another task's start code.
    pub started: Vec<(String, String)>,
}

impl Slot {
    /// No task at all.
    pub fn is_empty(&self) -> bool {
        self.spawns.is_empty() && self.root.is_none() && self.started.is_empty()
    }
}

impl TaskManifest {
    /// Manifest from TOML text.
    pub fn parse(text: &str) -> Result<TaskManifest, toml::de::Error> {
        toml::from_str(text)
    }

    fn get(&self, name: &str) -> Option<&TaskDef> {
        self.task.iter().find(|t| t.name == name)
    }
}

/// Checks the manifest itself; a broken manifest stops the placement
/// checks (their messages would be noise).
fn check_manifest(m: &TaskManifest, r: &mut Report) -> bool {
    let before = r.diagnostics.len();
    let mut seen = BTreeSet::new();
    for t in &m.task {
        let n = &t.name;
        if !seen.insert(n.as_str()) {
            r.placement(format!("tasks.toml: task \"{n}\" is listed twice"));
        }
        if n == "control" {
            r.placement(
                "tasks.toml: \"control\" is the control interrupt ([control]), not a task".into(),
            );
        }
        if !EXECUTOR_KINDS.contains(&t.executor.as_str()) {
            r.placement(format!(
                "tasks.toml: task \"{n}\": executor = \"{}\" is unknown (known: {})",
                t.executor,
                EXECUTOR_KINDS.join(", ")
            ));
        }
        for need in &t.needs {
            if !PERIPHERAL_CLASSES.contains(&need.as_str()) {
                r.placement(format!(
                    "tasks.toml: task \"{n}\": needs \"{need}\", an unknown peripheral class (known: {})",
                    PERIPHERAL_CLASSES.join(", ")
                ));
            }
        }
        for topic in t.publishes.iter().chain(&t.reads) {
            if !m.topic.contains_key(topic) {
                r.placement(format!(
                    "tasks.toml: task \"{n}\" names topic \"{topic}\", which has no [topic.{topic}]"
                ));
            }
        }
        if let Some(s) = &t.started_by {
            match m.get(s) {
                None => r.placement(format!(
                    "tasks.toml: task \"{n}\": started_by = \"{s}\" is not a task"
                )),
                Some(st) if st.started_by.is_some() || s == n => r.placement(format!(
                    "tasks.toml: task \"{n}\": started_by = \"{s}\", which is itself started by another task"
                )),
                Some(_) => {}
            }
            if t.root {
                r.placement(format!(
                    "tasks.toml: task \"{n}\" cannot be both a root and started by \"{s}\""
                ));
            }
        }
    }
    for name in m.topic.keys() {
        // The generated alias is the name in upper camel case.
        let ident = name.starts_with(|c: char| c.is_ascii_lowercase())
            && name
                .bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_');
        if !ident {
            r.placement(format!(
                "tasks.toml: [topic.{name}]: a topic name is lower snake case (a-z, 0-9, _), starting with a letter"
            ));
        }
    }
    for topic in m.control.publishes.iter().chain(&m.control.reads) {
        if !m.topic.contains_key(topic) {
            r.placement(format!(
                "tasks.toml: [control] names topic \"{topic}\", which has no [topic.{topic}]"
            ));
        }
    }
    r.diagnostics.len() == before
}

/// Checks the placement of `board` (its `[placement]`, else the MCU's
/// `[placement_default]`) against the MCU's cores and the task manifest,
/// pushing findings into `r`. `board` may be absent (a build without a
/// board file): the MCU default applies, and the checks that need the
/// board are skipped. Returns the arrangement when nothing was wrong.
pub fn lint(
    board: Option<&BoardDef>,
    mcu: &McuDef,
    manifest: &TaskManifest,
    r: &mut Report,
) -> Option<Resolved> {
    if !check_manifest(manifest, r) {
        return None;
    }
    let before = r.diagnostics.len();
    if mcu.core.is_empty() {
        r.placement(format!(
            "mcu/{}.toml names no core ([[core]])",
            mcu.mcu.name
        ));
        return None;
    }
    let mut ids = BTreeSet::new();
    for c in &mcu.core {
        if !ids.insert(c.id.as_str()) {
            r.placement(format!(
                "mcu/{}.toml: core \"{}\" is listed twice",
                mcu.mcu.name, c.id
            ));
        }
        for p in c.peripherals.iter().flatten() {
            if !PERIPHERAL_CLASSES.contains(&p.as_str()) {
                r.placement(format!(
                    "mcu/{}.toml: core \"{}\": peripheral class \"{p}\" is unknown",
                    mcu.mcu.name, c.id
                ));
            }
        }
    }
    let (placement, origin) = match (
        board.and_then(|b| b.placement.as_ref()),
        &mcu.placement_default,
    ) {
        (Some(p), _) => (p, "placement".to_string()),
        (None, Some(p)) => (p, format!("mcu/{}.toml [placement_default]", mcu.mcu.name)),
        (None, None) => {
            r.placement(format!(
                "no [placement] and mcu/{}.toml has no [placement_default]",
                mcu.mcu.name
            ));
            return None;
        }
    };

    // The control core.
    match mcu.core.iter().find(|c| c.id == placement.control) {
        None => r.placement(format!(
            "{origin}.control = \"{}\": the MCU has no such core (cores: {})",
            placement.control,
            core_ids(mcu)
        )),
        Some(c) if !c.control => r.placement(format!(
            "{origin}.control = \"{}\": that core cannot host the control interrupt (control = false in the MCU file)",
            placement.control
        )),
        Some(_) => {}
    }

    // Who is placed where: (task) -> (core, kind).
    let mut at: BTreeMap<&str, (&str, &str)> = BTreeMap::new();
    let mut rest: Vec<(&str, &str)> = Vec::new();
    for (core, tasks) in &placement.cores {
        if !mcu.core.iter().any(|c| &c.id == core) {
            r.placement(format!(
                "{origin}.{core}: the MCU has no core \"{core}\" (cores: {})",
                core_ids(mcu)
            ));
            continue;
        }
        for (kind, list) in [("io", &tasks.io), ("thread", &tasks.thread)] {
            match list {
                None => {}
                Some(TaskList::Rest(s)) if s == "*" => rest.push((core, kind)),
                Some(TaskList::Rest(s)) => r.placement(format!(
                    "{origin}.{core}.{kind} = \"{s}\": a list of tasks or \"*\""
                )),
                Some(TaskList::Names(names)) => {
                    for n in names {
                        if n == "control" {
                            r.placement(format!(
                                "{origin}.{core}.{kind}: \"control\" is not a task; the control core is {origin}.control"
                            ));
                        } else if manifest.get(n).is_none() {
                            r.placement(format!(
                                "{origin}.{core}.{kind}: unknown task \"{n}\" (not in crates/firmware/tasks.toml)"
                            ));
                        } else if let Some((c0, k0)) = at.insert(n, (core, kind)) {
                            r.placement(format!(
                                "{origin}: task \"{n}\" is placed twice ({c0}.{k0} and {core}.{kind})"
                            ));
                        }
                    }
                }
            }
        }
    }
    if rest.len() > 1 {
        r.placement(format!(
            "{origin}: \"*\" appears {} times; it may stand for the remaining tasks once",
            rest.len()
        ));
    }
    for t in &manifest.task {
        if at.contains_key(t.name.as_str()) {
            continue;
        }
        match rest.first() {
            Some(&(c, k)) if rest.len() == 1 => {
                at.insert(&t.name, (c, k));
            }
            _ => r.placement(format!("{origin}: task \"{}\" is not placed", t.name)),
        }
    }
    if r.diagnostics.len() != before {
        return None;
    }

    // Per task.
    for t in &manifest.task {
        let n = t.name.as_str();
        let (core, kind) = at[n];
        if t.executor != kind {
            r.placement(format!(
                "{origin}: task \"{n}\" runs on the {} executor (tasks.toml), not on {core}.{kind}",
                t.executor
            ));
        }
        if !t.movable && core != placement.control {
            r.placement(format!(
                "{origin}: task \"{n}\" must stay on the control core ({}), not {core} (movable = false)",
                placement.control
            ));
        }
        if let Some(s) = &t.started_by
            && at.get(s.as_str()) != Some(&(core, kind))
        {
            let (sc, sk) = at[s.as_str()];
            r.placement(format!(
                "{origin}: task \"{n}\" is started by \"{s}\" and must be placed with it ({sc}.{sk}, not {core}.{kind})"
            ));
        }
        let def = mcu.core.iter().find(|c| c.id == core);
        if let Some(reach) = def.and_then(|c| c.peripherals.as_ref()) {
            for need in &t.needs {
                if !reach.contains(need) {
                    r.placement(format!(
                        "{origin}: task \"{n}\" needs \"{need}\", which core {core} does not reach (peripherals: {})",
                        reach.join(", ")
                    ));
                }
            }
        }
    }

    // Roots: at most one per executor.
    let mut roots: BTreeMap<(&str, &str), &str> = BTreeMap::new();
    for t in manifest.task.iter().filter(|t| t.root) {
        let place = at[t.name.as_str()];
        if let Some(other) = roots.insert(place, &t.name) {
            r.placement(format!(
                "{origin}: {}.{} has two root tasks (\"{other}\" and \"{}\")",
                place.0, place.1, t.name
            ));
        }
    }

    // Topics: one publishing core each; a topic used on more than one core
    // must be plain. The lane follows from the cores and images of its ends.
    let control = placement.control.as_str();
    let mut topics = Vec::new();
    for (name, def) in &manifest.topic {
        let mut writers = BTreeSet::new();
        let mut ends = BTreeSet::new();
        if manifest.control.publishes.contains(name) {
            writers.insert(control);
        }
        if manifest.control.publishes.contains(name) || manifest.control.reads.contains(name) {
            ends.insert(control);
        }
        for t in &manifest.task {
            let core = at[t.name.as_str()].0;
            if t.publishes.contains(name) {
                writers.insert(core);
            }
            if t.publishes.contains(name) || t.reads.contains(name) {
                ends.insert(core);
            }
        }
        if writers.len() > 1 {
            r.placement(format!(
                "{origin}: topic \"{name}\" is published from more than one core ({}); split it into one instance per core",
                writers.iter().copied().collect::<Vec<_>>().join(", ")
            ));
        }
        if ends.len() > 1 && !def.plain {
            r.placement(format!(
                "{origin}: topic \"{name}\" crosses cores ({}) but its type {} is not plain = true",
                ends.iter().copied().collect::<Vec<_>>().join(", "),
                def.kind
            ));
        }
        let cores: Vec<String> = mcu
            .core
            .iter()
            .filter(|c| ends.contains(c.id.as_str()))
            .map(|c| c.id.clone())
            .collect();
        let images: Vec<u8> = mcu
            .core
            .iter()
            .filter(|c| ends.contains(c.id.as_str()))
            .map(|c| c.image)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let lane = match (cores.len(), images.len()) {
            (0 | 1, _) => TopicLane::Local,
            (_, 1) => TopicLane::Smp,
            _ => TopicLane::Shm,
        };
        topics.push(TopicPlan {
            name: name.clone(),
            kind: def.kind.clone(),
            depth: def.depth,
            plain: def.plain,
            lane,
            cores,
            images,
        });
    }

    // Executors against the software interrupts.
    let mut cores = Vec::new();
    for c in &mcu.core {
        let mut plan = CorePlan {
            id: c.id.clone(),
            image: c.image,
            swi: c.swi.clone(),
            io: Slot::default(),
            thread: Slot::default(),
        };
        for t in &manifest.task {
            let (core, kind) = at[t.name.as_str()];
            if core != c.id {
                continue;
            }
            let slot = if kind == "io" {
                &mut plan.io
            } else {
                &mut plan.thread
            };
            if let Some(s) = &t.started_by {
                slot.started.push((t.name.clone(), s.clone()));
            } else if t.root {
                slot.root = Some(t.name.clone());
            } else {
                slot.spawns.push(t.name.clone());
            }
        }
        let executors = usize::from(!plan.io.is_empty());
        if executors > c.swi.len() {
            r.placement(format!(
                "{origin}: core {} has {executors} interrupt executor(s) but {} software interrupt(s) (swi) in the MCU file",
                c.id,
                c.swi.len()
            ));
        }
        for s in &c.swi {
            if !s
                .bytes()
                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
                || s.is_empty()
            {
                r.placement(format!(
                    "mcu/{}.toml: core {}: swi \"{s}\" is not an interrupt name",
                    mcu.mcu.name, c.id
                ));
            }
            if let Some(b) = board {
                let lower = s.to_ascii_lowercase();
                // A bus driver takes its peripheral's interrupt; the UART
                // driver does not (polled transmit, DMA receive), so a
                // `[uart.*]` port does not claim its vector.
                let claimed = b.bus.contains_key(&lower)
                    || b.sensor.values().any(|x| x.bus == lower)
                    || b.osd.as_ref().is_some_and(|o| o.bus == lower);
                if claimed {
                    r.placement(format!(
                        "core {}: software interrupt {s} belongs to a peripheral this board uses ({lower})",
                        c.id
                    ));
                }
            }
        }
        cores.push(plan);
    }

    if r.diagnostics.len() != before {
        return None;
    }
    Some(Resolved {
        control: placement.control.clone(),
        cores,
        topics,
    })
}

/// The firmware's topic types for `image`, as Rust source (the body of
/// `OUT_DIR/topics.rs`, ADR-0031 P4): per topic that has an end on a core
/// of the image (or no end at all), a `Topic` alias with the manifest's
/// message type and depth and the lane of its placement, and the matching
/// `Subscriber` alias (`<Name>Rx<'a>`). Names are the manifest names in
/// upper camel case (`gnss_fix` -> `GnssFix`). Message types are written as
/// the manifest gives them, so a path into the firmware itself starts with
/// `crate::`.
///
/// Refused: a topic that needs `Shm` (ADR-0031 P6), and one that needs
/// `Smp` without `plain = true` (which [`lint`] already rejects; checked
/// again so that the generator never writes a lane the lint did not allow).
pub fn topics_rs(plan: &Resolved, image: u8) -> Result<String, String> {
    let mut s = String::new();
    for t in &plan.topics {
        if !(t.images.is_empty() || t.images.contains(&image)) {
            continue;
        }
        match t.lane {
            TopicLane::Shm => {
                return Err(format!(
                    "topic \"{}\" crosses images ({}): the Shm lane is ADR-0031 P6, not built yet",
                    t.name,
                    t.cores.join(", ")
                ));
            }
            TopicLane::Smp if !t.plain => {
                return Err(format!(
                    "topic \"{}\" crosses cores ({}) but its type {} is not plain = true",
                    t.name,
                    t.cores.join(", "),
                    t.kind
                ));
            }
            _ => {}
        }
        let alias = camel(&t.name);
        let (kind, depth, lane) = (&t.kind, t.depth, t.lane.name());
        let ends = if t.cores.is_empty() {
            "no end".to_string()
        } else {
            format!("ends on {}", t.cores.join(", "))
        };
        s.push_str(&format!(
            "\n/// Topic `{}` (tasks.toml): `{kind}`, depth {depth}, lane `{lane}` ({ends}).\n\
             pub(crate) type {alias} = ::oxi_bus::Topic<{kind}, {depth}, ::oxi_bus::{lane}>;\n\
             /// A subscriber of [`{alias}`].\n\
             pub(crate) type {alias}Rx<'a> = ::oxi_bus::Subscriber<'a, {kind}, {depth}, ::oxi_bus::{lane}>;\n",
            t.name
        ));
    }
    Ok(s)
}

/// `gnss_fix` -> `GnssFix`.
fn camel(name: &str) -> String {
    name.split('_')
        .filter(|w| !w.is_empty())
        .map(|w| {
            let mut c = w.chars();
            c.next().map_or_else(String::new, |f| {
                f.to_ascii_uppercase().to_string() + c.as_str()
            })
        })
        .collect()
}

fn core_ids(mcu: &McuDef) -> String {
    mcu.core
        .iter()
        .map(|c| c.id.as_str())
        .collect::<Vec<_>>()
        .join(", ")
}

#[cfg(test)]
mod tests;
