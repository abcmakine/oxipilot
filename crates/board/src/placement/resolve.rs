// SPDX-License-Identifier: BSD-3-Clause
//! The placement check that resolves the arrangement.

use super::codegen::core_ids;
use super::manifest::{CONTROL_CORE_ENDS, PERIPHERAL_CLASSES, TaskManifest, check_manifest};
use super::plan::{CorePlan, Resolved, Slot, TaskList, TopicLane, TopicPlan};
use super::shm::{ShmPlan, check_shared_region};
use crate::board::BoardDef;
use crate::lint::Report;
use crate::mcu::McuDef;
use std::collections::{BTreeMap, BTreeSet};
use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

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
