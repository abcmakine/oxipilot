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

mod codegen;
mod manifest;
mod plan;
mod resolve;
mod shm;
mod statics;

pub use codegen::{topics_rs, topics_rs_with};
pub use manifest::{
    CAPABILITIES, CONTROL_CORE_ENDS, ControlDef, EXECUTOR_KINDS, PERIPHERAL_CLASSES, Placement,
    SHARE_KINDS, SharedClass, SharedDef, TaskDef, TaskManifest, TopicDef,
};
pub use plan::{CorePlan, CoreTasks, Resolved, Slot, TaskList, TopicLane, TopicPlan};
pub use resolve::lint;
pub use shm::{
    SHM_COUNT_WORDS, SHM_HEADER_WORDS, SHM_PROTOCOL, ShmPlan, ShmTopic, shared_memory_x, shm_hash,
    shm_topic_words,
};
pub use statics::{FoundStatic, check_inventory, scan_statics};

#[cfg(test)]
mod tests;
