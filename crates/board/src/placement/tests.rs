// SPDX-License-Identifier: BSD-3-Clause
//! Placement checks: the real F405 tables, and good and bad tables for a
//! two-core MCU (fixtures; no such MCU file is in the repository).

use std::collections::{BTreeMap, BTreeSet};
use std::string::{String, ToString};
use std::vec::Vec;
use std::{format, vec};

use super::*;
use crate::board::BoardDef;
use crate::lint::Report;

mod lanes;
mod shm;
mod statics;

const REAL_MCU: &str = include_str!("../../../../mcu/stm32f405.toml");
const REAL_TASKS: &str = include_str!("../../../firmware/tasks.toml");

/// A two-core MCU: two images, only the first may host the control step;
/// the second reaches no USB and no timer.
const DUAL_MCU: &str = r#"
[mcu]
name = "dual"
source = "test"

[[core]]
id = "m7"
target = "thumbv7em-none-eabihf"
image = 0
control = true
swi = ["SWI0"]

[[core]]
id = "m4"
target = "thumbv7em-none-eabihf"
image = 1
swi = ["SWI1"]
peripherals = ["uart", "i2c", "spi", "gpio"]

[placement_default]
control = "m7"
m7 = { io = "*", thread = ["writer"] }

[shared]
region = "SRAM4"
origin = 0x38000000
length = 0x10000
"#;

const DUAL_TASKS: &str = r#"
[[task]]
name = "usbdev"
needs = ["usb"]
started_by = "link"

[[task]]
name = "gps"
publishes = ["fix"]
needs = ["uart"]

[[task]]
name = "motor"
needs = ["timer"]
movable = false

[[task]]
name = "osd"
reads = ["out"]
needs = ["spi"]

[[task]]
name = "link"
publishes = ["cmd"]
reads = ["out", "fix"]
needs = ["usb"]
root = true

[[task]]
name = "writer"
executor = "thread"
root = true

[control]
publishes = ["out"]
reads = ["fix", "cmd"]

[topic.out]
type = "Out"
depth = 2

[topic.fix]
type = "Fix"
depth = 2
plain = true
words = 3

[topic.cmd]
type = "Cmd"
depth = 4
"#;

/// A good two-core placement: the GNSS on the second core.
const DUAL_GOOD: &str = r#"
[placement]
control = "m7"

[placement.m7]
io = ["link", "usbdev", "motor", "osd"]
thread = ["writer"]

[placement.m4]
io = ["gps"]
"#;

fn board(mcu: &str, extra: &str) -> BoardDef {
    let text = format!("[board]\nname = \"T\"\nmcu = \"{mcu}\"\nuid = \"t\"\n{extra}");
    crate::board::parse(&text).unwrap()
}

fn run(mcu: &str, tasks: &str, b: Option<&BoardDef>) -> (Option<Resolved>, Vec<String>) {
    let mcu = crate::mcu::parse(mcu).unwrap();
    let tasks = TaskManifest::parse(tasks).unwrap();
    let mut r = Report::default();
    let resolved = lint(b, &mcu, &tasks, &mut r);
    let msgs = r.diagnostics.iter().map(ToString::to_string).collect();
    (resolved, msgs)
}

fn dual(placement: &str) -> Vec<String> {
    let b = board("dual", placement);
    let (resolved, msgs) = run(DUAL_MCU, DUAL_TASKS, Some(&b));
    assert!(resolved.is_none(), "{placement}: must be rejected");
    msgs
}

fn rejected_with(placement: &str, want: &str) {
    let msgs = dual(placement);
    assert!(
        msgs.iter().any(|m| m.contains(want)),
        "{placement}\nexpected '{want}' in {msgs:#?}"
    );
}

fn names(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| (*s).to_string()).collect()
}

/// The arrangement `io_main` had before P2 (crates/firmware/src/main.rs,
/// 2026-11-20): it spawned the USB device, the log encoder, escid,
/// hover_save, bdshot, led, battery, osd, rc, vtx, gnss, mag, baro,
/// syslink (with the radio link), then awaited MAVLink over USB; thread
/// mode ran the log writer.
fn todays_f405(r: &Resolved) {
    assert_eq!(r.control, "m4");
    assert_eq!(r.cores.len(), 1);
    let c = &r.cores[0];
    assert_eq!((c.id.as_str(), c.image), ("m4", 0));
    // UART5, the second, is the NN executor's in an NN-capable image.
    assert_eq!(c.swi, names(&["UART4", "UART5"]));
    assert_eq!(
        c.io.spawns,
        names(&[
            "log_encoder",
            "escid",
            "hover_save",
            "bdshot",
            "led",
            "stack",
            "battery",
            "osd",
            "rc",
            "vtx",
            "gnss",
            "adsb",
            "mag",
            "baro",
            "syslink",
        ])
    );
    assert_eq!(c.io.root.as_deref(), Some("mavlink_usb"));
    assert_eq!(
        c.io.started,
        vec![
            ("usb".to_string(), "mavlink_usb".to_string()),
            ("usb_rx".to_string(), "mavlink_usb".to_string()),
            ("radio_link".to_string(), "syslink".to_string()),
        ]
    );
    assert_eq!(c.thread.spawns, Vec::<String>::new());
    assert_eq!(c.thread.root.as_deref(), Some("log_writer"));
    assert!(c.thread.started.is_empty());
    // Every topic of the firmware, every one on the one core (the NN
    // topics only in an NN-capable image).
    let m = TaskManifest::parse(REAL_TASKS).unwrap();
    for (name, t) in &m.topic {
        let here = r.topics.iter().any(|p| &p.name == name);
        assert!(here || t.when.is_some(), "{name} is missing");
    }
    assert!(r.topics.iter().all(|p| m.topic.contains_key(&p.name)));
    for t in &r.topics {
        assert_eq!(t.lane, TopicLane::Local, "{}", t.name);
        assert!(t.cores.len() <= 1, "{}: {:?}", t.name, t.cores);
    }
}

#[test]
fn the_f405_default_is_todays_spawn_order() {
    let (resolved, msgs) = run(REAL_MCU, REAL_TASKS, None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    todays_f405(&resolved.unwrap());
}

#[test]
fn every_board_resolves_to_todays_arrangement_with_and_without_an_explicit_placement() {
    // The ADR-0031 example: the GEPRC board stating exactly today's
    // arrangement, in another order than the manifest's.
    let explicit = r#"
[placement]
control = "m4"

[placement.m4]
io = ["usb", "usb_rx", "mavlink_usb", "radio_link", "log_encoder", "escid", "hover_save",
      "bdshot", "led", "stack", "battery", "osd", "rc", "vtx", "gnss", "adsb", "mag", "baro", "syslink"]
nn = ["nn"]
thread = ["log_writer"]
"#;
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../boards");
    let mut n = 0;
    for e in std::fs::read_dir(dir).unwrap() {
        let path = e.unwrap().path();
        if path.extension().is_none_or(|x| x != "toml") {
            continue;
        }
        let text = std::fs::read_to_string(&path).unwrap();
        // A board with a placement of its own is on a two-core MCU (the
        // Cube Orange+): `the_cube_orange_plus_runs_its_gnss_on_the_m4`.
        if crate::board::parse(&text).unwrap().placement.is_some() {
            continue;
        }
        for t in [text.clone(), format!("{text}\n{explicit}")] {
            let b = crate::board::parse(&t).unwrap();
            let (resolved, msgs) = run(REAL_MCU, REAL_TASKS, Some(&b));
            assert!(msgs.is_empty(), "{}: {msgs:#?}", path.display());
            todays_f405(&resolved.unwrap());
        }
        n += 1;
    }
    assert!(n >= 3);
}

#[test]
fn the_cube_orange_plus_runs_its_gnss_on_the_m4() {
    // ADR-0031 P8b: the board file's placement with the real MCU table and
    // the firmware's manifest.
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mcu = crate::mcu::load(&root.join("mcu/stm32h757.toml")).unwrap();
    let text = std::fs::read_to_string(root.join("boards/cube-orange-plus.toml")).unwrap();
    let b = crate::board::parse(&text).unwrap();
    let tasks = TaskManifest::parse(REAL_TASKS).unwrap();
    let mut rep = Report::default();
    let r = lint(Some(&b), &mcu, &tasks, &mut rep);
    let msgs: Vec<String> = rep.diagnostics.iter().map(ToString::to_string).collect();
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = r.unwrap();
    let (m7, m4) = (&r.cores[0], &r.cores[1]);
    assert_eq!((m7.id.as_str(), m7.image), ("m7", 0));
    assert_eq!((m4.id.as_str(), m4.image), ("m4", 1));
    assert_eq!(m4.io.spawns, names(&["gnss"]));
    assert!(m4.io.root.is_none() && m4.thread.is_empty() && m4.nn.is_empty());
    assert!(!m7.io.spawns.contains(&"gnss".to_string()));
    assert_eq!(m7.io.root.as_deref(), Some("mavlink_usb"));
    // Exactly the GNSS topics cross; the M7 formats the region.
    let shm: Vec<&str> = r
        .topics
        .iter()
        .filter(|t| t.lane == TopicLane::Shm)
        .map(|t| t.name.as_str())
        .collect();
    assert_eq!(shm, ["gnss_fix", "gnss_health", "gnss_raw", "gnss_status"]);
    assert!(
        r.topics
            .iter()
            .all(|t| t.lane == TopicLane::Shm || t.lane == TopicLane::Local)
    );
    assert_eq!(r.control_image, 0);
    let plan = r.shm.as_ref().unwrap();
    assert!(plan.words <= plan.region_words());
    // The M4 image gets the four topics only, and does not format.
    let m4_src = topics_rs_with(&r, 1, Some("crate::remote::Remote")).unwrap();
    assert_eq!(m4_src.matches("pub(crate) type ").count(), 8, "{m4_src}");
    assert!(m4_src.contains("FORMATS: bool = false"), "{m4_src}");
    assert!(
        m4_src.contains("pub(crate) type GnssFix = crate::remote::Remote<core_types::GnssFix, 2>;"),
        "{m4_src}"
    );
}

#[test]
fn a_good_two_core_placement_resolves_per_core() {
    let b = board("dual", DUAL_GOOD);
    let (resolved, msgs) = run(DUAL_MCU, DUAL_TASKS, Some(&b));
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = resolved.unwrap();
    assert_eq!(r.control, "m7");
    let (m7, m4) = (&r.cores[0], &r.cores[1]);
    // Manifest order, not the board's.
    assert_eq!(m7.io.spawns, names(&["motor", "osd"]));
    assert_eq!(m7.io.root.as_deref(), Some("link"));
    assert_eq!(m7.thread.root.as_deref(), Some("writer"));
    assert_eq!((m4.image, m4.io.spawns.clone()), (1, names(&["gps"])));
    assert!(m4.thread.is_empty());
}

#[test]
fn the_mcu_default_of_the_fixture_resolves_on_one_core() {
    let (resolved, msgs) = run(DUAL_MCU, DUAL_TASKS, None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = resolved.unwrap();
    assert!(r.cores[1].io.is_empty() && r.cores[1].thread.is_empty());
}

#[test]
fn an_unknown_task_is_rejected() {
    rejected_with(
        &DUAL_GOOD.replace("io = [\"gps\"]", "io = [\"gps\", \"sonar\"]"),
        "unknown task \"sonar\"",
    );
}

#[test]
fn an_unknown_core_is_rejected() {
    rejected_with(
        &DUAL_GOOD.replace("[placement.m4]", "[placement.m0]"),
        "the MCU has no core \"m0\"",
    );
    rejected_with(
        &DUAL_GOOD.replace("control = \"m7\"", "control = \"a53\""),
        "control = \"a53\": the MCU has no such core",
    );
}

#[test]
fn a_task_placed_twice_is_rejected() {
    rejected_with(
        &DUAL_GOOD.replace("io = [\"gps\"]", "io = [\"gps\", \"osd\"]"),
        "task \"osd\" is placed twice",
    );
}

#[test]
fn a_task_left_out_is_rejected() {
    rejected_with(
        &DUAL_GOOD.replace("io = [\"gps\"]", "io = []"),
        "task \"gps\" is not placed",
    );
}

#[test]
fn a_control_core_that_cannot_host_the_step_is_rejected() {
    rejected_with(
        &DUAL_GOOD.replace("control = \"m7\"", "control = \"m4\""),
        "that core cannot host the control interrupt",
    );
}

#[test]
fn two_control_cores_cannot_be_written() {
    let text = "[board]\nname = \"T\"\nmcu = \"dual\"\nuid = \"t\"\n".to_string()
        + &DUAL_GOOD.replace("control = \"m7\"", "control = [\"m7\", \"m4\"]");
    assert!(crate::board::parse(&text).is_err());
}

#[test]
fn control_is_not_a_task() {
    rejected_with(
        &DUAL_GOOD.replace("io = [\"gps\"]", "io = [\"gps\", \"control\"]"),
        "\"control\" is not a task",
    );
}

#[test]
fn a_task_whose_needs_the_core_lacks_is_rejected() {
    rejected_with(
        &DUAL_GOOD
            .replace("\"link\", \"usbdev\", ", "")
            .replace("io = [\"gps\"]", "io = [\"gps\", \"link\", \"usbdev\"]"),
        "task \"link\" needs \"usb\", which core m4 does not reach",
    );
}

#[test]
fn a_task_pinned_to_the_control_core_cannot_move() {
    rejected_with(
        &DUAL_GOOD
            .replace("\"motor\", ", "")
            .replace("io = [\"gps\"]", "io = [\"gps\", \"motor\"]"),
        "task \"motor\" must stay on the control core",
    );
}

#[test]
fn a_task_and_its_starter_stay_together() {
    rejected_with(
        &DUAL_GOOD
            .replace("\"usbdev\", ", "")
            .replace("io = [\"gps\"]", "io = [\"gps\", \"usbdev\"]"),
        "task \"usbdev\" is started by \"link\" and must be placed with it",
    );
}

#[test]
fn a_task_on_the_wrong_executor_kind_is_rejected() {
    rejected_with(
        &DUAL_GOOD
            .replace("thread = [\"writer\"]", "thread = [\"osd\", \"writer\"]")
            .replace(", \"osd\"]", "]"),
        "task \"osd\" runs on the io executor",
    );
}

#[test]
fn two_roots_on_one_executor_are_rejected() {
    let tasks = DUAL_TASKS.replace(
        "name = \"osd\"\nreads = [\"out\"]",
        "name = \"osd\"\nroot = true\nreads = [\"out\"]",
    );
    let b = board("dual", DUAL_GOOD);
    let (resolved, msgs) = run(DUAL_MCU, &tasks, Some(&b));
    assert!(resolved.is_none());
    assert!(
        msgs.iter().any(|m| m.contains("m7.io has two root tasks")),
        "{msgs:#?}"
    );
}

#[test]
fn a_topic_published_from_two_cores_is_rejected() {
    // `cmd` from `link` (m7) and from `gps` (m4).
    let tasks = DUAL_TASKS.replace("publishes = [\"fix\"]", "publishes = [\"fix\", \"cmd\"]");
    let b = board("dual", DUAL_GOOD);
    let (_, msgs) = run(DUAL_MCU, &tasks, Some(&b));
    assert!(
        msgs.iter()
            .any(|m| m.contains("topic \"cmd\" is published from more than one core")),
        "{msgs:#?}"
    );
}

#[test]
fn a_topic_that_crosses_cores_must_be_plain() {
    // `osd` on m4 reads `out`, which is not plain.
    rejected_with(
        &DUAL_GOOD
            .replace(", \"osd\"]", "]")
            .replace("io = [\"gps\"]", "io = [\"gps\", \"osd\"]"),
        "topic \"out\" crosses cores (m4, m7) but its type Out is not plain = true",
    );
}

#[test]
fn a_wildcard_may_appear_once() {
    rejected_with(
        &DUAL_GOOD
            .replace(
                "io = [\"link\", \"usbdev\", \"motor\", \"osd\"]",
                "io = \"*\"",
            )
            .replace("io = [\"gps\"]", "io = \"*\""),
        "\"*\" appears 2 times",
    );
}

#[test]
fn executors_must_fit_the_software_interrupts() {
    let mcu = DUAL_MCU.replace("swi = [\"SWI1\"]", "swi = []");
    let b = board("dual", DUAL_GOOD);
    let (resolved, msgs) = run(&mcu, DUAL_TASKS, Some(&b));
    assert!(resolved.is_none());
    assert!(
        msgs.iter()
            .any(|m| m.contains("core m4 has 1 interrupt executor(s) but 0 software interrupt(s)")),
        "{msgs:#?}"
    );
}

#[test]
fn a_software_interrupt_of_a_bus_the_board_uses_is_rejected() {
    let mcu = DUAL_MCU.replace("swi = [\"SWI1\"]", "swi = [\"SPI1\"]");
    let b = board(
        "dual",
        &format!("[bus.spi1]\nsck = \"PA5\"\nmiso = \"PA6\"\nmosi = \"PA7\"\n{DUAL_GOOD}"),
    );
    let (resolved, msgs) = run(&mcu, DUAL_TASKS, Some(&b));
    assert!(resolved.is_none());
    assert!(
        msgs.iter()
            .any(|m| m.contains("software interrupt SPI1 belongs to a peripheral this board uses")),
        "{msgs:#?}"
    );
}

#[test]
fn a_uart_port_does_not_claim_its_vector() {
    // The F405 pends its I/O executor with UART4 and the GEPRC board has a
    // `[uart.uart4]` port: the UART driver takes no interrupt.
    let mcu = DUAL_MCU.replace("swi = [\"SWI1\"]", "swi = [\"UART4\"]");
    let b = board(
        "dual",
        &format!("[uart.uart4]\ntx = \"PA0\"\nrx = \"PA1\"\n{DUAL_GOOD}"),
    );
    let (resolved, msgs) = run(&mcu, DUAL_TASKS, Some(&b));
    assert!(msgs.is_empty(), "{msgs:#?}");
    assert!(resolved.is_some());
}

#[test]
fn a_broken_manifest_is_reported_before_the_placement() {
    let tasks = DUAL_TASKS
        .replace("needs = [\"uart\"]", "needs = [\"can\"]")
        .replace("reads = [\"out\"]", "reads = [\"video\"]")
        .replace("started_by = \"link\"", "started_by = \"nobody\"");
    let (resolved, msgs) = run(DUAL_MCU, &tasks, None);
    assert!(resolved.is_none());
    for want in [
        "needs \"can\", an unknown peripheral class",
        "names topic \"video\", which has no [topic.video]",
        "started_by = \"nobody\" is not a task",
    ] {
        assert!(msgs.iter().any(|m| m.contains(want)), "{want}: {msgs:#?}");
    }
}

#[test]
fn an_mcu_without_cores_or_default_cannot_place_anything() {
    let no_cores = "[mcu]\nname = \"dual\"\nsource = \"t\"\n";
    let (_, msgs) = run(no_cores, DUAL_TASKS, None);
    assert!(
        msgs.iter().any(|m| m.contains("names no core")),
        "{msgs:#?}"
    );
    let no_default = DUAL_MCU.split("[placement_default]").next().unwrap();
    let (_, msgs) = run(no_default, DUAL_TASKS, None);
    assert!(
        msgs.iter()
            .any(|m| m.contains("has no [placement_default]")),
        "{msgs:#?}"
    );
}
