// SPDX-License-Identifier: BSD-3-Clause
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
//!
//! The manifest also lists the state the tasks share outside the bus
//! (stage P5, `[[shared]]`, [`SharedDef`]): every other static, who writes
//! and reads it, and whether it is single-core. [`lint`] rejects a
//! placement that puts a single-core static's tasks on two cores, or any
//! of these statics' tasks on two images; [`scan_statics`] and
//! [`check_inventory`] (boardlint `--statics`) keep the list complete
//! against the source.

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

    fn ends(&self) -> impl Iterator<Item = &String> {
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
    /// Tasks on the core's neural-network executor (a second interrupt
    /// executor at a lower priority).
    #[serde(default)]
    pub nn: Option<TaskList>,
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
    /// The control core's image (it formats the shared region).
    pub control_image: u8,
    /// Every core of the MCU.
    pub cores: Vec<CorePlan>,
    /// Every topic of the manifest, with the lane its placement needs.
    pub topics: Vec<TopicPlan>,
    /// The shared region's layout, when a topic crosses images.
    pub shm: Option<ShmPlan>,
}

/// The `oxi_bus::shm` protocol version the layout is computed for; the
/// generated code asserts it equals the bus's.
pub const SHM_PROTOCOL: u32 = 1;
/// Words of the region's header (`oxi_bus::shm::HEADER_WORDS`).
pub const SHM_HEADER_WORDS: usize = 8;
/// Words of a topic's message count (`oxi_bus::shm::COUNT_WORDS`).
pub const SHM_COUNT_WORDS: usize = 3;

/// Words a cross-image topic takes in the region
/// (`oxi_bus::shm::topic_words`).
pub fn shm_topic_words(msg_words: u32, depth: u16) -> usize {
    SHM_COUNT_WORDS + usize::from(depth) * (1 + msg_words as usize)
}

/// The shared region's bus layout (ADR-0031 P6): after the HAL's record
/// (`hal_bytes` of `[shared]`), the header, then every topic that crosses
/// images, in name order, back to back. Offsets count words from the bus's
/// first byte, `origin + hal_bytes`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShmPlan {
    /// The MCU's `[shared]` region.
    pub region: crate::mcu::SharedRegion,
    /// The cross-image topics, in offset order.
    pub topics: Vec<ShmTopic>,
    /// Words used, header included.
    pub words: usize,
    /// The hash of the layout as the manifest gives it ([`shm_hash`]);
    /// the generated code folds the message types' shape fingerprints
    /// into it.
    pub hash: u64,
}

/// One topic in the shared region.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ShmTopic {
    /// The manifest name.
    pub name: String,
    /// The message type.
    pub kind: String,
    /// Its first word in the bus's part of the region.
    pub offset: usize,
    /// Words of one message image (manifest `words`).
    pub msg_words: u32,
    /// Ring depth.
    pub depth: u16,
}

impl ShmTopic {
    /// Words it takes in the region.
    pub fn words(&self) -> usize {
        shm_topic_words(self.msg_words, self.depth)
    }
}

impl ShmPlan {
    /// The layout of `topics` (cross-image topics, in name order) in
    /// `region`; the fit is not checked here.
    pub fn new(region: crate::mcu::SharedRegion, topics: &[&TopicPlan]) -> ShmPlan {
        let mut at = SHM_HEADER_WORDS;
        let mut out = Vec::new();
        for t in topics {
            let st = ShmTopic {
                name: t.name.clone(),
                kind: t.kind.clone(),
                offset: at,
                msg_words: t.words.unwrap_or(0),
                depth: t.depth,
            };
            at += st.words();
            out.push(st);
        }
        let hash = shm_hash(&out, at);
        ShmPlan {
            region,
            topics: out,
            words: at,
            hash,
        }
    }

    /// The bus's part of the region in words (the region less the HAL's
    /// record, `hal_bytes`).
    pub fn region_words(&self) -> usize {
        self.region.bus_length() as usize / 4
    }
}

/// The manifest part of the layout hash: FNV-1a (64 bit) over the
/// protocol version, the header size, and per topic in offset order its
/// name, offset, message words and depth, then the words used. A function
/// of the manifest and the placement only, so every image of one placement
/// computes the same value.
pub fn shm_hash(topics: &[ShmTopic], words: usize) -> u64 {
    let mut h = Fnv::new();
    h.text("oxi-shm");
    h.num(u64::from(SHM_PROTOCOL));
    h.num(SHM_HEADER_WORDS as u64);
    for t in topics {
        h.text(&t.name);
        h.num(t.offset as u64);
        h.num(u64::from(t.msg_words));
        h.num(u64::from(t.depth));
    }
    h.num(words as u64);
    h.0
}

/// FNV-1a, 64 bit.
struct Fnv(u64);

impl Fnv {
    fn new() -> Fnv {
        Fnv(0xcbf2_9ce4_8422_2325)
    }
    fn byte(&mut self, b: u8) {
        self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3);
    }
    fn text(&mut self, s: &str) {
        s.bytes().for_each(|b| self.byte(b));
        self.byte(0xff);
    }
    fn num(&mut self, v: u64) {
        v.to_le_bytes().into_iter().for_each(|b| self.byte(b));
    }
}

/// The `oxi-bus` lane of a topic, from where its ends run (ADR-0031 §3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TopicLane {
    /// The publishers and every reader are on one core (or nobody uses it).
    Local,
    /// Ends on more than one core of one image.
    Smp,
    /// Ends on more than one image: laid out in the MCU's shared region
    /// ([`ShmPlan`]).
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
    /// The manifest's `words`, the message image's word count.
    pub words: Option<u32>,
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
    /// The neural-network executor (its `swi` is the one after the I/O
    /// executor's).
    pub nn: Slot,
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
    fn on_control_core(&self, end: &str) -> bool {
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
    fn pinned_together<'a>(&'a self, ends: &[&'a str]) -> bool {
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

/// The end that drives a sensor of the board file: the IMU the control
/// interrupt, a barometer the `baro` task, a compass on I2C the `mag`
/// task and one on SPI `mag_frame` (the board's compass, ADR-0031 P8c);
/// `None` for a family no task drives.
fn sensor_end(key: &str, bus: &str) -> Option<&'static str> {
    let family = key.trim_end_matches(|c: char| c.is_ascii_digit());
    match family {
        "imu" => Some("control"),
        "baro" => Some("baro"),
        "mag" if bus.starts_with("spi") => Some("mag_frame"),
        "mag" => Some("mag"),
        _ => None,
    }
}

/// A bus is driven from one core (ADR-0031 P8c): its peripheral, its pins
/// and the guard against the control interrupt (`share_with_interrupt`,
/// which masks an interrupt of its own core only) are one core's. So the
/// ends that drive the sensors of one bus are placed on one core.
fn check_buses(
    b: &BoardDef,
    at: &BTreeMap<&str, (&str, &str)>,
    control: &str,
    origin: &str,
    r: &mut Report,
) {
    let mut by_bus: BTreeMap<&str, BTreeMap<&str, BTreeSet<&str>>> = BTreeMap::new();
    for (key, s) in &b.sensor {
        let Some(end) = sensor_end(key, &s.bus) else {
            continue;
        };
        let core = if CONTROL_CORE_ENDS.contains(&end) {
            control
        } else if let Some(&(core, _)) = at.get(end) {
            core
        } else {
            continue;
        };
        by_bus
            .entry(s.bus.as_str())
            .or_default()
            .entry(core)
            .or_default()
            .insert(end);
    }
    for (bus, on) in by_bus.iter().filter(|(_, on)| on.len() > 1) {
        let where_ = on
            .iter()
            .map(|(core, ends)| {
                format!(
                    "{core} ({})",
                    ends.iter().copied().collect::<Vec<_>>().join(", ")
                )
            })
            .collect::<Vec<_>>()
            .join(" and ");
        r.placement(format!(
            "{origin}: bus {bus} carries sensors driven from more than one core, {where_}: a bus is driven from one core"
        ));
    }
}

/// `[[shared]]` checks of the manifest alone (names, declarations).
fn check_shared(m: &TaskManifest, r: &mut Report) {
    let mut seen = BTreeSet::new();
    for (i, s) in m.shared.iter().enumerate() {
        let first = s.statics.first().map_or("(none)", String::as_str);
        let at = format!("tasks.toml: [[shared]] {first}");
        if s.statics.is_empty() {
            r.placement(format!("tasks.toml: [[shared]] #{}: no statics", i + 1));
        }
        for st in &s.statics {
            if !static_path_ok(st) {
                r.placement(format!(
                    "{at}: \"{st}\" is not <module>::<NAME> (lower snake case modules, an upper case name)"
                ));
            }
            if !seen.insert(st.as_str()) {
                r.placement(format!(
                    "tasks.toml: [[shared]]: static \"{st}\" is listed twice"
                ));
            }
        }
        if !SHARE_KINDS.contains(&s.share.as_str()) {
            r.placement(format!(
                "{at}: share = \"{}\" is unknown (known: {})",
                s.share,
                SHARE_KINDS.join(", ")
            ));
            continue;
        }
        let mut ends = BTreeSet::new();
        for e in s.ends() {
            if !CONTROL_CORE_ENDS.contains(&e.as_str()) && m.get(e).is_none() {
                r.placement(format!(
                    "{at}: \"{e}\" is neither a task nor {}",
                    CONTROL_CORE_ENDS.join(" nor ")
                ));
            }
            if !ends.insert(e.as_str()) {
                r.placement(format!("{at}: \"{e}\" is listed twice in writes and reads"));
            }
        }
        if s.work.is_some() && s.share != "core" {
            r.placement(format!(
                "{at}: work is stated for share = \"core\" only (share = \"{}\")",
                s.share
            ));
        }
        match s.share.as_str() {
            "const" if !ends.is_empty() => r.placement(format!(
                "{at}: share = \"const\" has no writes and no reads (nothing to check)"
            )),
            "image" => {
                let writers: Vec<&str> = s
                    .writes
                    .iter()
                    .map(String::as_str)
                    .filter(|w| *w != "boot")
                    .collect();
                if writers.len() > 1 && !writers.iter().all(|w| m.on_control_core(w)) {
                    r.placement(format!(
                        "{at}: share = \"image\" needs one writer, or writers all on the control core by the manifest; written by {}",
                        writers.join(", ")
                    ));
                }
            }
            "core" if s.work.is_none() => {
                let ends: Vec<&str> = ends.into_iter().collect();
                if !m.pinned_together(&ends) {
                    r.placement(format!(
                        "{at}: share = \"core\" but a placement may put {} on different cores; state what it needs (work = \"...\")",
                        ends.join(", ")
                    ));
                }
            }
            _ => {}
        }
    }
}

/// `module::NAME` (one or more lower snake case modules, an upper snake
/// case name).
fn static_path_ok(p: &str) -> bool {
    let parts: Vec<&str> = p.split("::").collect();
    let lower = |s: &str| {
        s.starts_with(|c: char| c.is_ascii_lowercase())
            && s.bytes()
                .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_')
    };
    let upper = |s: &str| {
        s.starts_with(|c: char| c.is_ascii_uppercase())
            && s.bytes()
                .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
    };
    parts.len() >= 2
        && parts[..parts.len() - 1].iter().all(|s| lower(s))
        && parts.last().is_some_and(|s| upper(s))
}

/// One `static` item found in a source file by [`scan_statics`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FoundStatic {
    /// `<module>::<NAME>`, as `[[shared]]` names it.
    pub path: String,
    /// Its type as written (whitespace collapsed).
    pub kind: String,
    /// `file:line`.
    pub at: String,
}

impl FoundStatic {
    /// A topic: its type is a generated alias (`crate::topic::<Name>`), so
    /// its definition is a `[topic.*]` of the manifest.
    pub fn is_topic(&self) -> bool {
        self.kind.starts_with("crate::topic::")
    }
}

/// Every `static` item of a Rust source file (`pub`, `pub(..)`, `mut`, at
/// any indentation, inside a function too), with comments, string and
/// character literals left out. `module` is the path the manifest uses for
/// the file (`main`, `platform_embassy::bdshot`).
///
/// A text scan, not a parser: it sees every `static` written in the file,
/// whatever its type (a new wrapper type cannot hide one), but not statics
/// that a macro expands to (task pools, `bind_interrupts!`), nor generated
/// files (`OUT_DIR`), nor a `static` keyword at the end of a line with its
/// name on the next.
pub fn scan_statics(module: &str, file: &str, src: &str) -> Vec<FoundStatic> {
    let code = strip_comments_and_literals(src);
    let mut found = Vec::new();
    let mut offset = 0;
    for (i, line) in code.split('\n').enumerate() {
        let start = offset;
        offset += line.len() + 1;
        let mut rest = line.trim_start();
        if let Some(r) = rest.strip_prefix("pub") {
            let r2 = r.trim_start();
            rest = match r2.strip_prefix('(') {
                Some(x) => match x.find(')') {
                    Some(k) if x[k + 1..].starts_with(char::is_whitespace) => {
                        x[k + 1..].trim_start()
                    }
                    _ => continue,
                },
                None if r.starts_with(char::is_whitespace) => r2,
                None => continue,
            };
        }
        let Some(r) = rest.strip_prefix("static") else {
            continue;
        };
        if !r.starts_with(char::is_whitespace) {
            continue;
        }
        let mut r = r.trim_start();
        if let Some(x) = r.strip_prefix("mut")
            && x.starts_with(char::is_whitespace)
        {
            r = x.trim_start();
        }
        let name: String = r
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        if name.is_empty() {
            continue;
        }
        // The type runs from the colon to the `=`, possibly over lines.
        let after = start + (line.len() - r.len()) + name.len();
        let tail = &code[after..];
        let kind = match (tail.find(':'), tail.find('=')) {
            (Some(c), Some(e)) if c < e => tail[c + 1..e]
                .split_whitespace()
                .collect::<Vec<_>>()
                .join(" "),
            _ => String::new(),
        };
        found.push(FoundStatic {
            path: format!("{module}::{name}"),
            kind,
            at: format!("{file}:{}", i + 1),
        });
    }
    found
}

/// The text with comments and the contents of string and character
/// literals blanked (line breaks kept, so line numbers stay).
fn strip_comments_and_literals(src: &str) -> String {
    let b = src.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let blank = |c: u8| if c == b'\n' { b'\n' } else { b' ' };
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        let next = b.get(i + 1).copied();
        if c == b'/' && next == Some(b'/') {
            while i < b.len() && b[i] != b'\n' {
                out.push(b' ');
                i += 1;
            }
        } else if c == b'/' && next == Some(b'*') {
            let mut depth = 0;
            while i < b.len() {
                if b[i] == b'/' && b.get(i + 1) == Some(&b'*') {
                    depth += 1;
                    out.extend_from_slice(b"  ");
                    i += 2;
                } else if b[i] == b'*' && b.get(i + 1) == Some(&b'/') {
                    depth -= 1;
                    out.extend_from_slice(b"  ");
                    i += 2;
                    if depth == 0 {
                        break;
                    }
                } else {
                    out.push(blank(b[i]));
                    i += 1;
                }
            }
        } else if c == b'r'
            && matches!(next, Some(b'"' | b'#'))
            && !(i > 0 && (b[i - 1].is_ascii_alphanumeric() || b[i - 1] == b'_'))
        {
            // A raw string: r"..", r#".."#.
            let mut j = i + 1;
            let mut hashes = 0;
            while b.get(j) == Some(&b'#') {
                hashes += 1;
                j += 1;
            }
            if b.get(j) != Some(&b'"') {
                out.push(c);
                i += 1;
                continue;
            }
            out.extend(core::iter::repeat_n(b' ', j + 1 - i));
            i = j + 1;
            while i < b.len() {
                if b[i] == b'"' && (0..hashes).all(|k| b.get(i + 1 + k) == Some(&b'#')) {
                    out.extend(core::iter::repeat_n(b' ', 1 + hashes));
                    i += 1 + hashes;
                    break;
                }
                out.push(blank(b[i]));
                i += 1;
            }
        } else if c == b'"' {
            out.push(b' ');
            i += 1;
            while i < b.len() && b[i] != b'"' {
                if b[i] == b'\\' && i + 1 < b.len() {
                    out.push(b' ');
                    i += 1;
                }
                out.push(blank(b[i]));
                i += 1;
            }
            out.push(b' ');
            i += 1;
        } else if c == b'\'' {
            // A character literal ('x', '\n', '\u{..}'); a lifetime has no
            // closing quote right after its first character.
            let close = if next == Some(b'\\') {
                b.get(i + 3..)
                    .and_then(|t| t.iter().position(|&x| x == b'\''))
                    .map(|p| i + 3 + p)
            } else if b.get(i + 2) == Some(&b'\'') {
                Some(i + 2)
            } else {
                None
            };
            match close {
                Some(e) if e > i + 1 => {
                    out.extend(core::iter::repeat_n(b' ', e + 1 - i));
                    i = e + 1;
                }
                _ => {
                    out.push(c);
                    i += 1;
                }
            }
        } else {
            out.push(c);
            i += 1;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Checks the manifest's `[[shared]]` inventory against the statics found
/// in the source ([`scan_statics`]): every static that is not a topic is
/// listed, no listed static is missing from the source, and a topic static
/// is not listed (its definition is its `[topic.*]`).
pub fn check_inventory(m: &TaskManifest, found: &[FoundStatic], r: &mut Report) {
    let listed: BTreeSet<&str> = m
        .shared
        .iter()
        .flat_map(|s| &s.statics)
        .map(String::as_str)
        .collect();
    let mut paths: BTreeMap<&str, &str> = BTreeMap::new();
    for f in found {
        if let Some(other) = paths.insert(&f.path, &f.at) {
            r.placement(format!(
                "{}: a second static named {} (first at {other}); the inventory names statics by file and name",
                f.at, f.path
            ));
        }
        match (f.is_topic(), listed.contains(f.path.as_str())) {
            (false, false) => r.placement(format!(
                "{}: static {} ({}) is not in the tasks.toml inventory ([[shared]], ADR-0031 P5): state who writes and reads it and how it may be shared",
                f.at, f.path, f.kind
            )),
            (true, true) => r.placement(format!(
                "{}: static {} is a topic ({}); its definition is its [topic.*], not [[shared]]",
                f.at, f.path, f.kind
            )),
            _ => {}
        }
    }
    for p in listed {
        if !paths.contains_key(p) {
            r.placement(format!(
                "tasks.toml: [[shared]] names {p}, which the scanned sources do not have"
            ));
        }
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
    let full = manifest;
    let image_manifest = manifest.for_capabilities(&crate::nn::capabilities(board, mcu));
    let manifest = &image_manifest;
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
    check_shared_region(mcu, r);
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
        for (kind, list) in [
            ("io", &tasks.io),
            ("nn", &tasks.nn),
            ("thread", &tasks.thread),
        ] {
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
                        } else if manifest.get(n).is_none() && full.get(n).is_some() {
                            // A task of a capability this image lacks:
                            // placed nowhere, as if not named.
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
            words: def.words,
            lane,
            cores,
            images,
        });
    }

    // The shared region: every topic across images laid out in it.
    let crossing: Vec<&TopicPlan> = topics.iter().filter(|t| t.lane == TopicLane::Shm).collect();
    let mut shm = None;
    if let Some(first) = crossing.first() {
        for t in crossing.iter().filter(|t| t.words.is_none()) {
            r.placement(format!(
                "{origin}: topic \"{}\" crosses images ({}) but has no words = <the word count of {}> in tasks.toml; the shared region's layout needs it",
                t.name,
                t.cores.join(", "),
                t.kind
            ));
        }
        match &mcu.shared {
            None => r.placement(format!(
                "{origin}: topic \"{}\" crosses images ({}), but mcu/{}.toml has no [shared] region to hold it",
                first.name,
                first.cores.join(", "),
                mcu.mcu.name
            )),
            Some(region) => {
                let plan = ShmPlan::new(region.clone(), &crossing);
                if plan.words > plan.region_words() {
                    r.placement(format!(
                        "{origin}: the cross-image topics ({}) need {} words ({} bytes) with the header, but mcu/{}.toml [shared] {} has {} bytes{}",
                        plan.topics
                            .iter()
                            .map(|t| format!("{} {} words", t.name, t.words()))
                            .collect::<Vec<_>>()
                            .join(", "),
                        plan.words,
                        plan.words * 4,
                        mcu.mcu.name,
                        region.region,
                        region.bus_length(),
                        if region.hal_bytes == 0 {
                            String::new()
                        } else {
                            format!(" after its hal_bytes = {:#x}", region.hal_bytes)
                        }
                    ));
                }
                shm = Some(plan);
            }
        }
    }

    // Shared state outside the bus (P5): never across images (each image
    // has its own copy); a single-core static on one core.
    for s in manifest.shared.iter().filter(|s| s.share != "const") {
        let mut on: BTreeMap<&str, Vec<&str>> = BTreeMap::new();
        for e in s.ends() {
            let core = if CONTROL_CORE_ENDS.contains(&e.as_str()) {
                control
            } else {
                at[e.as_str()].0
            };
            on.entry(core).or_default().push(e);
        }
        let images: BTreeSet<u8> = mcu
            .core
            .iter()
            .filter(|c| on.contains_key(c.id.as_str()))
            .map(|c| c.image)
            .collect();
        let where_ = mcu
            .core
            .iter()
            .filter_map(|c| {
                on.get(c.id.as_str())
                    .map(|e| format!("{} (image {}: {})", c.id, c.image, e.join(", ")))
            })
            .collect::<Vec<_>>()
            .join(" and ");
        let list = s.statics.join(", ");
        if images.len() > 1 {
            r.placement(format!(
                "{origin}: static {list} is touched by tasks of more than one image, on {where_}: each image has its own copy, so it must become a topic first (ADR-0031 P5)"
            ));
        } else if s.share == "core" && on.len() > 1 {
            r.placement(format!(
                "{origin}: static {list} is single-core (share = \"core\") but is touched on {where_}: {}",
                s.work.as_deref().unwrap_or("its tasks must share a core")
            ));
        }
    }

    // One bus, one core (ADR-0031 P8c).
    if let Some(b) = board {
        check_buses(b, &at, control, &origin, r);
    }

    // Executors against the software interrupts.
    let mut cores = Vec::new();
    for c in &mcu.core {
        let mut plan = CorePlan {
            id: c.id.clone(),
            image: c.image,
            swi: c.swi.clone(),
            io: Slot::default(),
            nn: Slot::default(),
            thread: Slot::default(),
        };
        for t in &manifest.task {
            let (core, kind) = at[t.name.as_str()];
            if core != c.id {
                continue;
            }
            let slot = match kind {
                "io" => &mut plan.io,
                "nn" => &mut plan.nn,
                _ => &mut plan.thread,
            };
            if let Some(s) = &t.started_by {
                slot.started.push((t.name.clone(), s.clone()));
            } else if t.root {
                slot.root = Some(t.name.clone());
            } else {
                slot.spawns.push(t.name.clone());
            }
        }
        // The I/O executor takes the first `swi`, the NN executor the
        // second (an NN executor needs the I/O one before it).
        let executors = if plan.nn.is_empty() {
            usize::from(!plan.io.is_empty())
        } else {
            2
        };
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
    let control_image = mcu
        .core
        .iter()
        .find(|c| c.id == placement.control)
        .map_or(0, |c| c.image);
    Some(Resolved {
        control: placement.control.clone(),
        control_image,
        cores,
        topics,
        shm,
    })
}

/// `[shared]` of the MCU file, on its own: a linker region name, a word
/// aligned origin, a whole number of words that holds at least the header
/// after the HAL's record (`hal_bytes`: whole words, below the length),
/// inside the 32-bit address space, not cacheable.
fn check_shared_region(mcu: &McuDef, r: &mut Report) {
    let Some(s) = &mcu.shared else { return };
    let at = format!("mcu/{}.toml [shared]", mcu.mcu.name);
    let name_ok = s.region.starts_with(|c: char| c.is_ascii_uppercase())
        && s.region
            .bytes()
            .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_');
    if !name_ok {
        r.placement(format!(
            "{at}: region = \"{}\" is not a linker region name (upper case, digits, _)",
            s.region
        ));
    }
    if s.origin % 4 != 0 {
        r.placement(format!("{at}: origin {:#x} is not word aligned", s.origin));
    }
    if s.length % 4 != 0 || (s.length as usize / 4) < SHM_HEADER_WORDS {
        r.placement(format!(
            "{at}: length {:#x} is not a whole number of words of at least the {SHM_HEADER_WORDS}-word header",
            s.length
        ));
    }
    if s.hal_bytes % 4 != 0 {
        r.placement(format!(
            "{at}: hal_bytes {:#x} is not a whole number of words",
            s.hal_bytes
        ));
    }
    if s.hal_bytes >= s.length {
        r.placement(format!(
            "{at}: hal_bytes {:#x} leaves the bus nothing of length {:#x}; it must be below length",
            s.hal_bytes, s.length
        ));
    } else if (s.bus_length() as usize / 4) < SHM_HEADER_WORDS {
        r.placement(format!(
            "{at}: length {:#x} less hal_bytes {:#x} does not hold the {SHM_HEADER_WORDS}-word header",
            s.length, s.hal_bytes
        ));
    }
    if u64::from(s.origin) + u64::from(s.length) > 1 << 32 {
        r.placement(format!(
            "{at}: origin {:#x} + length {:#x} is past the 32-bit address space",
            s.origin, s.length
        ));
    }
    if s.cacheable {
        r.placement(format!(
            "{at}: cacheable = true: the Shm lane needs every image to see the others' stores; mark the region non-cacheable at boot (cacheable = false)"
        ));
    }
}

/// The linker script fragment that reserves the MCU's shared region in an
/// image (ADR-0031 P6): a `MEMORY` entry and a `NOLOAD` section spanning
/// it, with `__oxi_shared_start` / `__oxi_shared_end`. `None` without a
/// `[shared]`. Not linked by any build yet (the first two-image target,
/// P8, includes it).
pub fn shared_memory_x(mcu: &McuDef) -> Option<String> {
    let s = mcu.shared.as_ref()?;
    Some(format!(
        "/* The shared region (mcu/{name}.toml [shared], ADR-0031 P6): every image\n   maps it at the same address; the bus's Shm topics are laid out in it. */\n\
         MEMORY\n{{\n  {region} : ORIGIN = {origin:#010x}, LENGTH = {length:#x}\n}}\n\
         SECTIONS\n{{\n  .oxi_shared (NOLOAD) : ALIGN(4)\n  {{\n    __oxi_shared_start = .;\n    . += {length:#x};\n    __oxi_shared_end = .;\n  }} > {region}\n}}\n",
        name = mcu.mcu.name,
        region = s.region,
        origin = s.origin,
        length = s.length
    ))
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
/// When a topic crosses images, a module `shm` follows with the shared
/// region's layout ([`shm_rs`]); it is the same in every image of the
/// placement except for `FORMATS`.
///
/// Refused: a topic that needs `Smp` or `Shm` without `plain = true`, and
/// `Shm` topics without a shared region that holds them or without their
/// `words` (all of which [`lint`] already rejects; checked again so that
/// the generator never writes a lane the lint did not allow).
pub fn topics_rs(plan: &Resolved, image: u8) -> Result<String, String> {
    topics_rs_with(plan, image, None)
}

/// [`topics_rs`], with each `Shm` topic's alias naming `holder` when given:
/// `pub(crate) type <Name> = <holder><<type>, <depth>>;` instead of the
/// bare `oxi_bus::Topic<<type>, <depth>, oxi_bus::Shm>`. An `Shm` topic is
/// a view made at init from the checked region (`Topic::attach`), so a
/// firmware that keeps its topics in `static`s names a type that holds the
/// attached view once it exists and a detached one until then (the
/// firmware's `remote::Remote`, ADR-0031 P8b). The subscriber alias is the
/// bus's own either way.
///
/// # Errors
///
/// As [`topics_rs`].
pub fn topics_rs_with(plan: &Resolved, image: u8, holder: Option<&str>) -> Result<String, String> {
    let mut s = String::new();
    for t in &plan.topics {
        if !(t.images.is_empty() || t.images.contains(&image)) {
            continue;
        }
        match t.lane {
            TopicLane::Smp | TopicLane::Shm if !t.plain => {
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
        let topic = match holder {
            Some(h) if t.lane == TopicLane::Shm => format!("{h}<{kind}, {depth}>"),
            _ => format!("::oxi_bus::Topic<{kind}, {depth}, ::oxi_bus::{lane}>"),
        };
        s.push_str(&format!(
            "\n/// Topic `{}` (tasks.toml): `{kind}`, depth {depth}, lane `{lane}` ({ends}).\n\
             pub(crate) type {alias} = {topic};\n\
             /// A subscriber of [`{alias}`].\n\
             pub(crate) type {alias}Rx<'a> = ::oxi_bus::Subscriber<'a, {kind}, {depth}, ::oxi_bus::{lane}>;\n",
            t.name
        ));
    }
    if plan.topics.iter().any(|t| t.lane == TopicLane::Shm) {
        s.push_str(&shm_rs(plan, image)?);
    }
    Ok(s)
}

/// The module `shm` of `topics.rs`: the layout (`LAYOUT`, an
/// `oxi_bus::shm::Layout`: the manifest hash folded with every
/// cross-image message type's shape fingerprint), the origin and length of
/// the bus's part of the region (after `hal_bytes`), whether this image formats the region (`FORMATS`: the control
/// core's image) and every cross-image topic's first word, plus
/// compile-time checks that the bus's protocol constants and each type's
/// word count are the ones the layout was computed with.
fn shm_rs(plan: &Resolved, image: u8) -> Result<String, String> {
    let Some(shm) = &plan.shm else {
        return Err(
            "a topic crosses images but the placement has no shared region ([shared] in the MCU file)"
                .to_string(),
        );
    };
    if let Some(t) = plan
        .topics
        .iter()
        .find(|t| t.lane == TopicLane::Shm && t.words.is_none())
    {
        return Err(format!(
            "topic \"{}\" crosses images but has no words in tasks.toml",
            t.name
        ));
    }
    if shm.words > shm.region_words() {
        return Err(format!(
            "the cross-image topics need {} words, the shared region {} has {}",
            shm.words,
            shm.region.region,
            shm.region_words()
        ));
    }
    let schemas: Vec<String> = shm
        .topics
        .iter()
        .map(|t| format!("::oxi_bus::shm::schema::<{}>()", t.kind))
        .collect();
    let mut s = format!(
        "\n/// The bus's layout of the shared region (ADR-0031 P6): `[shared]` {region} at {origin}, {length} bytes{hal};\n\
         /// header and topics use {words} words. The same in every image of this placement but `FORMATS`.\n\
         pub(crate) mod shm {{\n\
         /// The layout and its hash, checked against the region's header.\n\
         pub(crate) const LAYOUT: ::oxi_bus::shm::Layout =\n    ::oxi_bus::shm::Layout::new({hash}, &[{schemas}], {words});\n\
         /// The region's first byte.\n\
         pub(crate) const ORIGIN: usize = {origin};\n\
         /// The region's length in bytes.\n\
         pub(crate) const LENGTH: usize = {length};\n\
         /// This image formats the region at boot (the control core's image); the others attach to it.\n\
         pub(crate) const FORMATS: bool = {formats};\n\
         const _: () = assert!(\n    ::oxi_bus::shm::PROTOCOL == {SHM_PROTOCOL}\n        && ::oxi_bus::shm::HEADER_WORDS == {SHM_HEADER_WORDS}\n        && ::oxi_bus::shm::COUNT_WORDS == {SHM_COUNT_WORDS},\n    \"oxi-bus's shared region protocol is not the one oxi-board laid out\"\n);\n",
        region = shm.region.region,
        origin = hex(u64::from(shm.region.bus_origin())),
        length = hex(u64::from(shm.region.bus_length())),
        hal = if shm.region.hal_bytes == 0 {
            String::new()
        } else {
            format!(
                " (after the HAL's record: {} bytes from {})",
                hex(u64::from(shm.region.hal_bytes)),
                hex(u64::from(shm.region.origin))
            )
        },
        words = shm.words,
        hash = hex(shm.hash),
        schemas = schemas.join(", "),
        formats = image == plan.control_image,
    );
    for t in &shm.topics {
        s.push_str(&format!(
            "/// Topic `{name}`: its first word in the region ({size} words).\n\
             pub(crate) const {upper}: usize = {offset};\n\
             const _: () = assert!(\n    ::oxi_bus::shm::image_words::<{kind}>() == {w}\n        && ::oxi_bus::shm::topic_words({w}, {depth}) == {size},\n    \"tasks.toml: [topic.{name}] words = {w} is not the word image of {kind}\"\n);\n",
            name = t.name,
            upper = t.name.to_ascii_uppercase(),
            offset = t.offset,
            size = t.words(),
            kind = t.kind,
            w = t.msg_words,
            depth = t.depth,
        ));
    }
    s.push_str("}\n");
    Ok(s)
}

/// `0x3800_0000`: hexadecimal in groups of four digits (a Rust literal
/// that clippy's `unreadable_literal` accepts).
fn hex(v: u64) -> String {
    let digits = format!("{v:x}");
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i) % 4 == 0 {
            out.push('_');
        }
        out.push(c);
    }
    format!("0x{out}")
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
