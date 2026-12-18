// SPDX-License-Identifier: BSD-3-Clause
//! The resolved arrangement: per core its executors and tasks, per topic
//! its lane.

use super::shm::ShmPlan;
use serde::Deserialize;
use std::string::String;
use std::vec::Vec;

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
