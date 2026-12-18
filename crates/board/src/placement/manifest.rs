// SPDX-License-Identifier: BSD-3-Clause
//! The firmware's task manifest and a board's `[placement]`: their
//! types, and the checks of the manifest alone.

use super::plan::CoreTasks;
use super::statics::check_shared;
use crate::lint::Report;
use serde::Deserialize;
use std::collections::{BTreeMap, BTreeSet};
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

/// Peripheral classes a task can need (`needs`) and a core can reach
/// (`[[core]] peripherals`).
pub const PERIPHERAL_CLASSES: &[&str] = &[
    "usb", "uart", "spi", "i2c", "adc", "timer", "dma", "gpio", "flash",
];

/// The executor kinds of a core: `io` is an interrupt executor pended by
/// the core's first `swi` interrupt; `nn` a second interrupt executor, at a
/// lower priority, pended by its next `swi` (the neural-network task,
/// ADR-0054 section 8); `thread` is thread mode.
pub const EXECUTOR_KINDS: &[&str] = &["io", "nn", "thread"];

/// The capabilities a manifest entry may require (`when`): an entry whose
/// capability the image lacks is not in that image (no task, no topic, no
/// reference to it), so the image is the one built without it.
pub const CAPABILITIES: &[&str] = &[crate::nn::CAPABILITY];

/// The firmware's task manifest (`crates/firmware/tasks.toml`).
#[derive(Debug, Deserialize, Clone)]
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
    /// The shared state outside the bus (ADR-0031 P5): every static of the
    /// firmware and its platform layer that is not a topic.
    #[serde(default)]
    pub shared: Vec<SharedDef>,
}

/// The `share` values of a `[[shared]]` entry: `core` (every task touching
/// it on one core), `image` (several cores of one image may touch it as it
/// is), `const` (no interior mutability).
pub const SHARE_KINDS: &[&str] = &["core", "image", "const"];

/// Ends of a shared static that are not tasks: the control interrupt and
/// the boot code in `main` before the executors start. Both run on the
/// control core.
pub const CONTROL_CORE_ENDS: &[&str] = &["control", "boot"];

/// One `[[shared]]` of the manifest: statics outside the bus with the same
/// ends and the same declaration.
#[derive(Debug, Deserialize, Clone)]
#[serde(deny_unknown_fields)]
pub struct SharedDef {
    /// `<file module>::<NAME>`, with `platform_embassy::` in front for the
    /// platform layer.
    pub statics: Vec<String>,
    /// Tasks (or [`CONTROL_CORE_ENDS`]) that store into it.
    #[serde(default)]
    pub writes: Vec<String>,
    /// Tasks (or [`CONTROL_CORE_ENDS`]) that only load it.
    #[serde(default)]
    pub reads: Vec<String>,
    /// One of [`SHARE_KINDS`].
    pub share: String,
    /// `share = "core"` only: what it needs before its tasks may run on
    /// different cores.
    #[serde(default)]
    pub work: Option<String>,
}

/// The class of a shared static (the P5 inventory's (b), (c), (d); (a) is
/// a topic and has no `[[shared]]`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum SharedClass {
    /// (b) single-core, and the manifest pins its tasks to one core.
    SingleCore,
    /// (c) may be shared by the cores of one image as it is.
    OneImage,
    /// (d) single-core until the stated work is done.
    NeedsWork,
    /// No interior mutability.
    Const,
}

impl SharedDef {
    /// Its class, from `share` and `work`.
    pub fn class(&self) -> SharedClass {
        match (self.share.as_str(), self.work.is_some()) {
            ("core", false) => SharedClass::SingleCore,
            ("core", true) => SharedClass::NeedsWork,
            ("image", _) => SharedClass::OneImage,
            _ => SharedClass::Const,
        }
    }

    pub(super) fn ends(&self) -> impl Iterator<Item = &String> {
        self.writes.iter().chain(&self.reads)
    }
}

/// One `[[task]]` of the manifest.
#[derive(Debug, Deserialize, Clone)]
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
    /// The capability the image needs to carry it ([`CAPABILITIES`]).
    #[serde(default)]
    pub when: Option<String>,
}

/// One `[topic.<name>]` of the manifest.
#[derive(Debug, Deserialize, Clone)]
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
    /// The message image's word count (`<T as oxi_plain::Field>::WORDS`).
    /// Required for a topic that crosses images: the shared region's
    /// layout is computed from it at build time, before the type is
    /// compiled, and the generated code asserts it against the type.
    #[serde(default)]
    pub words: Option<u32>,
    /// The capability the image needs to carry it ([`CAPABILITIES`]).
    #[serde(default)]
    pub when: Option<String>,
}

/// The manifest's `[control]` section.
#[derive(Debug, Deserialize, Clone)]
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

pub(super) fn io() -> String {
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

impl TaskManifest {
    /// Manifest from TOML text.
    pub fn parse(text: &str) -> Result<TaskManifest, toml::de::Error> {
        toml::from_str(text)
    }

    pub(super) fn get(&self, name: &str) -> Option<&TaskDef> {
        self.task.iter().find(|t| t.name == name)
    }

    /// The manifest of an image with `caps`: every task and topic whose
    /// `when` is not among them is dropped, with every reference to it
    /// (a task's publishes and reads, the control interrupt's, a shared
    /// static's ends).
    #[must_use]
    pub fn for_capabilities(&self, caps: &[&str]) -> TaskManifest {
        let keep = |w: &Option<String>| w.as_deref().is_none_or(|c| caps.contains(&c));
        let mut m = self.clone();
        m.topic.retain(|_, t| keep(&t.when));
        m.task.retain(|t| keep(&t.when));
        let topics: BTreeSet<String> = m.topic.keys().cloned().collect();
        let tasks: BTreeSet<String> = m.task.iter().map(|t| t.name.clone()).collect();
        for t in &mut m.task {
            t.publishes.retain(|x| topics.contains(x));
            t.reads.retain(|x| topics.contains(x));
        }
        m.control.publishes.retain(|x| topics.contains(x));
        m.control.reads.retain(|x| topics.contains(x));
        let end = |e: &String| CONTROL_CORE_ENDS.contains(&e.as_str()) || tasks.contains(e);
        for s in &mut m.shared {
            s.writes.retain(end);
            s.reads.retain(end);
        }
        m
    }

    /// On the control core whatever the placement: the control interrupt,
    /// boot, and a task with `movable = false`.
    pub(super) fn on_control_core(&self, end: &str) -> bool {
        CONTROL_CORE_ENDS.contains(&end) || self.get(end).is_some_and(|t| !t.movable)
    }

    /// The task that starts `end` (`started_by`), else `end` itself: a task
    /// is always placed with its starter.
    fn start_group<'a>(&'a self, end: &'a str) -> &'a str {
        self.get(end)
            .and_then(|t| t.started_by.as_deref())
            .unwrap_or(end)
    }

    /// No placement can put these ends on different cores.
    pub(super) fn pinned_together<'a>(&'a self, ends: &[&'a str]) -> bool {
        ends.iter().all(|e| self.on_control_core(e))
            || (!ends.iter().any(|e| CONTROL_CORE_ENDS.contains(e))
                && ends
                    .iter()
                    .map(|e| self.start_group(e))
                    .collect::<BTreeSet<_>>()
                    .len()
                    <= 1)
    }
}

/// Checks the manifest itself; a broken manifest stops the placement
/// checks (their messages would be noise).
pub(super) fn check_manifest(m: &TaskManifest, r: &mut Report) -> bool {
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
        if let Some(w) = &t.when
            && !CAPABILITIES.contains(&w.as_str())
        {
            r.placement(format!(
                "tasks.toml: task \"{n}\": when = \"{w}\" is not a capability (known: {})",
                CAPABILITIES.join(", ")
            ));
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
    for (name, def) in &m.topic {
        if let Some(w) = &def.when
            && !CAPABILITIES.contains(&w.as_str())
        {
            r.placement(format!(
                "tasks.toml: [topic.{name}]: when = \"{w}\" is not a capability (known: {})",
                CAPABILITIES.join(", ")
            ));
        }
        if def.words.is_some() && !def.plain {
            r.placement(format!(
                "tasks.toml: [topic.{name}]: words is the word image of a plain type; set plain = true or drop it"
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
    check_shared(m, r);
    r.diagnostics.len() == before
}
