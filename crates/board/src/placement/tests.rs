// SPDX-License-Identifier: BSD-3-Clause
//! Placement checks: the real F405 tables, and good and bad tables for a
//! two-core MCU (fixtures; no such MCU file is in the repository).

use std::string::{String, ToString};
use std::vec::Vec;
use std::{format, vec};

use super::*;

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
            "battery",
            "osd",
            "rc",
            "vtx",
            "gnss",
            "adsb",
            "mag",
            "mag_frame",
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
      "bdshot", "led", "battery", "osd", "rc", "vtx", "gnss", "adsb", "mag", "mag_frame", "baro", "syslink"]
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
        // Cube Orange+): `the_cube_orange_plus_runs_its_gnss_and_compass_on_the_m4`.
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

/// The Cube Orange+'s board file, MCU table and the firmware's manifest,
/// with the board's `[placement]` replaced when `placement` is given.
fn cube_orange_plus(placement: Option<&str>) -> (Option<Resolved>, Vec<String>) {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mcu = crate::mcu::load(&root.join("mcu/stm32h757.toml")).unwrap();
    let mut text = std::fs::read_to_string(root.join("boards/cube-orange-plus.toml")).unwrap();
    if let Some(p) = placement {
        let cut = text.find("\n[placement]").unwrap();
        text.truncate(cut);
        text.push_str(p);
    }
    let b = crate::board::parse(&text).unwrap();
    let tasks = TaskManifest::parse(REAL_TASKS).unwrap();
    let mut rep = Report::default();
    let r = lint(Some(&b), &mcu, &tasks, &mut rep);
    (r, rep.diagnostics.iter().map(ToString::to_string).collect())
}

#[test]
fn the_cube_orange_plus_runs_its_gnss_and_compass_on_the_m4() {
    // ADR-0031 P8b, P8c: the board file's placement with the real MCU
    // table and the firmware's manifest.
    let (r, msgs) = cube_orange_plus(None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = r.unwrap();
    let (m7, m4) = (&r.cores[0], &r.cores[1]);
    assert_eq!((m7.id.as_str(), m7.image), ("m7", 0));
    assert_eq!((m4.id.as_str(), m4.image), ("m4", 1));
    assert_eq!(m4.io.spawns, names(&["gnss", "mag"]));
    assert!(m4.io.root.is_none() && m4.thread.is_empty() && m4.nn.is_empty());
    assert!(!m7.io.spawns.contains(&"gnss".to_string()));
    assert!(!m7.io.spawns.contains(&"mag".to_string()));
    // The compass's frame (the parameters) and the barometers stay here.
    assert!(m7.io.spawns.contains(&"mag_frame".to_string()));
    assert!(m7.io.spawns.contains(&"baro".to_string()));
    assert_eq!(m7.io.root.as_deref(), Some("mavlink_usb"));
    // Exactly the GNSS and compass driver topics cross; the body-frame
    // compass topic stays on the M7; the M7 formats the region.
    let shm: Vec<&str> = r
        .topics
        .iter()
        .filter(|t| t.lane == TopicLane::Shm)
        .map(|t| t.name.as_str())
        .collect();
    assert_eq!(
        shm,
        [
            "gnss_fix",
            "gnss_health",
            "gnss_raw",
            "gnss_status",
            "mag_health",
            "mag_raw"
        ]
    );
    assert!(
        r.topics
            .iter()
            .all(|t| t.lane == TopicLane::Shm || t.lane == TopicLane::Local)
    );
    assert_eq!(r.control_image, 0);
    let plan = r.shm.as_ref().unwrap();
    assert!(plan.words <= plan.region_words());
    // The M4 image gets the six topics only, and does not format.
    let m4_src = topics_rs_with(&r, 1, Some("crate::remote::Remote")).unwrap();
    assert_eq!(m4_src.matches("pub(crate) type ").count(), 12, "{m4_src}");
    assert!(m4_src.contains("FORMATS: bool = false"), "{m4_src}");
    assert!(
        m4_src.contains("pub(crate) type GnssFix = crate::remote::Remote<core_types::GnssFix, 2>;"),
        "{m4_src}"
    );
    assert!(
        m4_src.contains("pub(crate) type MagRaw = crate::remote::Remote<crate::mag::Raw, 2>;"),
        "{m4_src}"
    );
}

#[test]
fn a_bus_is_driven_from_one_core() {
    // ADR-0031 P8c: the Cube Orange+'s baro0 shares SPI4 with both IMUs,
    // which the control interrupt reads; the barometer task on the M4
    // would drive that bus from the second core.
    let (r, msgs) = cube_orange_plus(Some(
        "\n[placement]\ncontrol = \"m7\"\nm7 = { io = \"*\", thread = [\"log_writer\"] }\nm4 = { io = [\"gnss\", \"mag\", \"baro\"] }\n",
    ));
    assert!(r.is_none() || !msgs.is_empty());
    assert!(
        msgs.iter().any(|m| m.contains(
            "bus spi4 carries sensors driven from more than one core, m4 (baro) and m7 (control): a bus is driven from one core"
        )),
        "{msgs:#?}"
    );
    // The board's own placement keeps every bus on one core.
    let (_, msgs) = cube_orange_plus(None);
    assert!(
        !msgs.iter().any(|m| m.contains("carries sensors")),
        "{msgs:#?}"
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

// --- Topic lanes and the generated topic types (ADR-0031 P4) ---

/// A symmetric two-core MCU: both cores in one image (an RP2350-like chip;
/// made up, no such file in the repository).
const SMP_MCU: &str = r#"
[mcu]
name = "dual"
source = "test"

[[core]]
id = "c0"
target = "thumbv8m.main-none-eabihf"
image = 0
control = true
swi = ["SWI0"]

[[core]]
id = "c1"
target = "thumbv8m.main-none-eabihf"
image = 0
swi = ["SWI1"]
peripherals = ["uart", "i2c", "spi", "gpio"]

[placement_default]
control = "c0"
c0 = { io = "*", thread = ["writer"] }
"#;

/// The GNSS and the OSD on the second core: `fix` (gps -> control, link)
/// and `out` (control -> osd, link) cross; `cmd` (link -> control) stays.
const SMP_PLACEMENT: &str = r#"
[placement]
control = "c0"

[placement.c0]
io = ["link", "usbdev", "motor"]
thread = ["writer"]

[placement.c1]
io = ["gps", "osd"]
"#;

fn smp_tasks() -> String {
    DUAL_TASKS.replace(
        "type = \"Out\"\ndepth = 2",
        "type = \"Out\"\ndepth = 2\nplain = true",
    )
}

fn lane(r: &Resolved, name: &str) -> TopicLane {
    r.topics.iter().find(|t| t.name == name).unwrap().lane
}

#[test]
fn every_f405_topic_is_generated_local_with_its_manifest_type_and_depth() {
    let (resolved, msgs) = run(REAL_MCU, REAL_TASKS, None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    let src = topics_rs(&resolved.unwrap(), 0).unwrap();
    // The F405's default is NN-capable: its three NN topics are in.
    assert_eq!(src.matches("pub(crate) type ").count(), 46, "{src}");
    assert_eq!(src.matches("::oxi_bus::Local>;").count(), 46, "{src}");
    assert!(!src.contains("Smp"), "{src}");
    assert!(src.contains(
        "pub(crate) type GnssFix = ::oxi_bus::Topic<core_types::GnssFix, 2, ::oxi_bus::Local>;"
    ));
    assert!(src.contains(
        "pub(crate) type CommandsRx<'a> = ::oxi_bus::Subscriber<'a, core_types::StampedCommand, 4, ::oxi_bus::Local>;"
    ));
}

#[test]
fn plain_topics_crossing_cores_of_one_image_are_smp_and_the_rest_local() {
    let tasks = smp_tasks();
    let b = board("dual", SMP_PLACEMENT);
    let (resolved, msgs) = run(SMP_MCU, &tasks, Some(&b));
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = resolved.unwrap();
    assert_eq!(lane(&r, "fix"), TopicLane::Smp);
    assert_eq!(lane(&r, "out"), TopicLane::Smp);
    assert_eq!(lane(&r, "cmd"), TopicLane::Local);
    let fix = r.topics.iter().find(|t| t.name == "fix").unwrap();
    assert_eq!(
        (fix.cores.clone(), fix.images.clone()),
        (names(&["c0", "c1"]), vec![0])
    );
    let src = topics_rs(&r, 0).unwrap();
    assert!(
        src.contains("pub(crate) type Fix = ::oxi_bus::Topic<Fix, 2, ::oxi_bus::Smp>;"),
        "{src}"
    );
    assert!(
        src.contains(
            "pub(crate) type OutRx<'a> = ::oxi_bus::Subscriber<'a, Out, 2, ::oxi_bus::Smp>;"
        ),
        "{src}"
    );
    assert!(
        src.contains("pub(crate) type Cmd = ::oxi_bus::Topic<Cmd, 4, ::oxi_bus::Local>;"),
        "{src}"
    );
}

#[test]
fn the_same_topics_on_one_core_are_all_local() {
    // The fixture's default puts everything on c0.
    let (resolved, msgs) = run(SMP_MCU, &smp_tasks(), None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = resolved.unwrap();
    assert!(
        r.topics.iter().all(|t| t.lane == TopicLane::Local),
        "{:?}",
        r.topics
    );
    assert!(!topics_rs(&r, 0).unwrap().contains("Smp"));
}

#[test]
fn an_unmarked_topic_crossing_cores_is_rejected() {
    // `out` without plain = true, with the OSD on the second core.
    let b = board("dual", SMP_PLACEMENT);
    let (resolved, msgs) = run(SMP_MCU, DUAL_TASKS, Some(&b));
    assert!(resolved.is_none());
    assert!(
        msgs.iter().any(|m| m
            .contains("topic \"out\" crosses cores (c0, c1) but its type Out is not plain = true")),
        "{msgs:#?}"
    );
    // And the generator refuses such a lane by itself.
    let (resolved, _) = run(SMP_MCU, &smp_tasks(), Some(&b));
    let mut r = resolved.unwrap();
    for t in &mut r.topics {
        t.plain = false;
    }
    let err = topics_rs(&r, 0).unwrap_err();
    assert!(err.contains("is not plain = true"), "{err}");
}

#[test]
fn a_topic_crossing_images_needs_a_shared_region_and_its_word_count() {
    // DUAL_GOOD: `fix` from the m4 image to the m7 image, without the
    // fixture's [shared] and `words`.
    let b = board("dual", DUAL_GOOD);
    let tasks = DUAL_TASKS.replace("words = 3\n", "");
    let (resolved, msgs) = run(&shm_mcu(""), &tasks, Some(&b));
    assert!(resolved.is_none());
    assert!(
        msgs.iter().any(|m| m.contains(
            "topic \"fix\" crosses images (m7, m4), but mcu/dual.toml has no [shared] region to hold it"
        )),
        "{msgs:#?}"
    );
    assert!(
        msgs.iter()
            .any(|m| m.contains("topic \"fix\" crosses images (m7, m4) but has no words")),
        "{msgs:#?}"
    );
}

// --- The shared region (ADR-0031 P6) ---

const SHARED: &str = "
[shared]
region = \"SRAM4\"
origin = 0x38000000
length = 0x10000
";

/// The fixture MCU with `shared` in place of its own shared region.
fn shm_mcu(shared: &str) -> String {
    let base = DUAL_MCU.split("[shared]").next().unwrap_or_default();
    format!("{base}{shared}")
}

/// The fixture's tasks with message types of the bus's own Shm test
/// (`crates/bus/src/tests_shm.rs`) and the word counts of their images.
fn shm_tasks() -> String {
    DUAL_TASKS
        .replace(
            "type = \"Out\"\ndepth = 2",
            "type = \"crate::tests_shm::Out\"\ndepth = 2\nplain = true\nwords = 5",
        )
        .replace("type = \"Fix\"", "type = \"crate::tests_shm::Fix\"")
        .replace("type = \"Cmd\"", "type = \"crate::tests_shm::Cmd\"")
}

/// The GNSS and the OSD in the m4 image: `fix` (m4 -> m7) and `out`
/// (m7 -> m4) cross images, `cmd` stays on the m7.
const SHM_PLACEMENT: &str = r#"
[placement]
control = "m7"

[placement.m7]
io = ["link", "usbdev", "motor"]
thread = ["writer"]

[placement.m4]
io = ["gps", "osd"]
"#;

fn shm_plan(mcu: &str, tasks: &str) -> (Option<Resolved>, Vec<String>) {
    let b = board("dual", SHM_PLACEMENT);
    run(mcu, tasks, Some(&b))
}

fn good_shm() -> Resolved {
    let (r, msgs) = shm_plan(&shm_mcu(SHARED), &shm_tasks());
    assert!(msgs.is_empty(), "{msgs:#?}");
    r.unwrap()
}

#[test]
fn cross_image_topics_are_laid_out_after_the_header_in_name_order() {
    let r = good_shm();
    assert_eq!(lane(&r, "fix"), TopicLane::Shm);
    assert_eq!(lane(&r, "out"), TopicLane::Shm);
    assert_eq!(lane(&r, "cmd"), TopicLane::Local);
    let shm = r.shm.as_ref().unwrap();
    let at: Vec<(&str, usize, usize)> = shm
        .topics
        .iter()
        .map(|t| (t.name.as_str(), t.offset, t.words()))
        .collect();
    // fix: 3 + 2 * (1 + 3) = 11 words; out: 3 + 2 * (1 + 5) = 15.
    assert_eq!(at, vec![("fix", 8, 11), ("out", 19, 15)]);
    assert_eq!(shm.words, 34);
    assert_eq!(r.control_image, 0);
}

#[test]
fn the_layout_hash_is_a_function_of_the_manifest() {
    let a = good_shm().shm.unwrap().hash;
    assert_eq!(
        a,
        good_shm().shm.unwrap().hash,
        "two builds of one manifest"
    );
    let changed = |from: &str, to: &str| {
        let (r, msgs) = shm_plan(&shm_mcu(SHARED), &shm_tasks().replace(from, to));
        assert!(msgs.is_empty(), "{msgs:#?}");
        r.unwrap().shm.unwrap().hash
    };
    let depth = changed("Fix\"\ndepth = 2", "Fix\"\ndepth = 3");
    let words = changed("words = 3", "words = 4");
    assert_ne!(a, depth, "a depth changed");
    assert_ne!(a, words, "a word count changed");
    assert_ne!(depth, words);
    // A topic renamed (and its users with it).
    let tasks = shm_tasks()
        .replace("[topic.fix]", "[topic.pos]")
        .replace("\"fix\"", "\"pos\"");
    let (r, msgs) = shm_plan(&shm_mcu(SHARED), &tasks);
    assert!(msgs.is_empty(), "{msgs:#?}");
    assert_ne!(a, r.unwrap().shm.unwrap().hash, "a topic renamed");
    // A topic that stops crossing images leaves the layout.
    let b = board(
        "dual",
        &SHM_PLACEMENT
            .replace("[\"gps\", \"osd\"]", "[\"gps\"]")
            .replace("\"motor\"]", "\"motor\", \"osd\"]"),
    );
    let (r, msgs) = run(&shm_mcu(SHARED), &shm_tasks(), Some(&b));
    assert!(msgs.is_empty(), "{msgs:#?}");
    let one = r.unwrap().shm.unwrap();
    assert_eq!(one.topics.len(), 1);
    assert_ne!(a, one.hash, "a topic left the region");
}

#[test]
fn the_cross_image_topics_must_fit_the_shared_region() {
    // 34 words = 136 bytes; 128 bytes is too small.
    let small = SHARED.replace("0x10000", "128");
    let (r, msgs) = shm_plan(&shm_mcu(&small), &shm_tasks());
    assert!(r.is_none());
    assert!(
        msgs.iter().any(|m| m.contains(
            "the cross-image topics (fix 11 words, out 15 words) need 34 words (136 bytes) with the header, but mcu/dual.toml [shared] SRAM4 has 128 bytes"
        )),
        "{msgs:#?}"
    );
    let exact = SHARED.replace("0x10000", "136");
    let (r, msgs) = shm_plan(&shm_mcu(&exact), &shm_tasks());
    assert!(r.is_some(), "{msgs:#?}");
}

#[test]
fn the_bus_layout_starts_after_the_hal_record() {
    let mcu = shm_mcu(&SHARED.replace("length = 0x10000", "length = 0x4000\nhal_bytes = 0x400"));
    let (r, msgs) = shm_plan(&mcu, &shm_tasks());
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = r.unwrap();
    let shm = r.shm.as_ref().unwrap();
    assert_eq!(
        (shm.region.bus_origin(), shm.region.bus_length()),
        (0x3800_0400, 0x3C00)
    );
    assert_eq!(shm.region_words(), 0x3C00 / 4);
    // Offsets count from the bus's first byte: the same as without the record.
    let good = good_shm();
    let plain = good.shm.as_ref().unwrap();
    assert_eq!(
        (&shm.topics, shm.words, shm.hash),
        (&plain.topics, plain.words, plain.hash)
    );
    let src = topics_rs(&r, 0).unwrap();
    assert!(
        src.contains("pub(crate) const ORIGIN: usize = 0x3800_0400;"),
        "{src}"
    );
    assert!(
        src.contains("pub(crate) const LENGTH: usize = 0x3c00;"),
        "{src}"
    );
}

#[test]
fn the_hal_record_counts_against_the_fit() {
    // 34 words = 136 bytes: 0x100 + 136 holds them, 0x100 + 128 does not.
    let fits = SHARED.replace("length = 0x10000", "length = 392\nhal_bytes = 0x100");
    let (r, msgs) = shm_plan(&shm_mcu(&fits), &shm_tasks());
    assert!(r.is_some(), "{msgs:#?}");
    let short = SHARED.replace("length = 0x10000", "length = 384\nhal_bytes = 0x100");
    let (r, msgs) = shm_plan(&shm_mcu(&short), &shm_tasks());
    assert!(r.is_none());
    assert!(
        msgs.iter()
            .any(|m| m.contains("[shared] SRAM4 has 128 bytes after its hal_bytes = 0x100")),
        "{msgs:#?}"
    );
}

#[test]
fn no_hal_record_gives_the_bus_the_whole_region() {
    let mcu = shm_mcu(&SHARED.replace("length = 0x10000", "length = 0x10000\nhal_bytes = 0"));
    let (r, msgs) = shm_plan(&mcu, &shm_tasks());
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = r.unwrap();
    assert_eq!(r.shm, good_shm().shm);
    let shm = r.shm.as_ref().unwrap();
    assert_eq!(
        (shm.region.bus_origin(), shm.region.bus_length()),
        (0x3800_0000, 0x10000)
    );
    assert_eq!(
        topics_rs(&r, 0).unwrap(),
        topics_rs(&good_shm(), 0).unwrap()
    );
}

#[test]
fn a_bad_shared_region_is_rejected() {
    for (bad, want) in [
        ("region = \"SRAM4\"", "region = \"sram-4\""),
        ("origin = 0x38000000", "origin = 0x38000002"),
        ("length = 0x10000", "length = 0x10002"),
        ("length = 0x10000", "length = 16"),
        ("origin = 0x38000000", "origin = 0xFFFFFF00"),
        ("length = 0x10000", "length = 0x10000\ncacheable = true"),
        ("length = 0x10000", "length = 0x10000\nhal_bytes = 0x402"),
        ("length = 0x10000", "length = 0x10000\nhal_bytes = 0x10000"),
        ("length = 0x10000", "length = 0x10000\nhal_bytes = 0x20000"),
        ("length = 0x10000", "length = 0x10000\nhal_bytes = 0xFFFC"),
    ] {
        let mcu = shm_mcu(&SHARED.replace(bad, want));
        let (_, msgs) = shm_plan(&mcu, &shm_tasks());
        assert!(
            msgs.iter().any(|m| m.contains("mcu/dual.toml [shared]")),
            "{want}: {msgs:#?}"
        );
    }
    // An unknown key is a schema error of the MCU file.
    assert!(crate::mcu::parse(&shm_mcu(&format!("{SHARED}size = 4\n"))).is_err());
}

#[test]
fn words_belong_to_a_plain_topic() {
    let tasks = DUAL_TASKS.replace("type = \"Cmd\"", "type = \"Cmd\"\nwords = 2");
    let (_, msgs) = run(DUAL_MCU, &tasks, None);
    assert!(
        msgs.iter()
            .any(|m| m.contains("[topic.cmd]: words is the word image of a plain type")),
        "{msgs:#?}"
    );
}

#[test]
fn the_generator_refuses_a_layout_the_lint_would_not_allow() {
    let good = good_shm();
    let mut r = good.clone();
    r.shm = None;
    assert!(topics_rs(&r, 0).unwrap_err().contains("no shared region"));
    let mut r = good.clone();
    if let Some(s) = &mut r.shm {
        s.region.length = 128;
    }
    assert!(topics_rs(&r, 1).unwrap_err().contains("need 34 words"));
    let mut r = good.clone();
    for t in &mut r.topics {
        t.words = None;
    }
    assert!(topics_rs(&r, 0).unwrap_err().contains("has no words"));
    let mut r = good;
    for t in &mut r.topics {
        t.plain = false;
    }
    assert!(
        topics_rs(&r, 0)
            .unwrap_err()
            .contains("is not plain = true")
    );
}

#[test]
fn every_image_gets_the_same_layout_but_only_one_formats() {
    let r = good_shm();
    let m7 = topics_rs(&r, 0).unwrap();
    let m4 = topics_rs(&r, 1).unwrap();
    let layout = |s: &str| s[s.find("pub(crate) mod shm").unwrap()..].to_string();
    assert_eq!(
        layout(&m7).replace("FORMATS: bool = true", "FORMATS: bool = false"),
        layout(&m4)
    );
    assert!(m7.contains("FORMATS: bool = true") && m4.contains("FORMATS: bool = false"));
    for src in [&m7, &m4] {
        assert!(
            src.contains(
                "pub(crate) type Fix = ::oxi_bus::Topic<crate::tests_shm::Fix, 2, ::oxi_bus::Shm>;"
            ),
            "{src}"
        );
        assert!(src.contains("pub(crate) const FIX: usize = 8;"), "{src}");
        assert!(src.contains("pub(crate) const OUT: usize = 19;"), "{src}");
    }
    assert!(m7.contains("type Cmd =") && !m4.contains("type Cmd ="));
}

#[test]
fn a_holder_wraps_only_the_topics_that_cross_images() {
    let r = good_shm();
    let m7 = topics_rs_with(&r, 0, Some("crate::remote::Remote")).unwrap();
    assert!(
        m7.contains("pub(crate) type Fix = crate::remote::Remote<crate::tests_shm::Fix, 2>;"),
        "{m7}"
    );
    // The subscriber is the bus's own; a topic on one image keeps its lane.
    assert!(
        m7.contains(
            "pub(crate) type FixRx<'a> = ::oxi_bus::Subscriber<'a, crate::tests_shm::Fix, 2, ::oxi_bus::Shm>;"
        ),
        "{m7}"
    );
    assert!(m7.contains("type Cmd = ::oxi_bus::Topic<"), "{m7}");
    // Without a holder the source is the plain generator's.
    assert_eq!(topics_rs_with(&r, 1, None), topics_rs(&r, 1));
}

#[test]
fn the_shared_region_gives_a_linker_fragment() {
    let mcu = crate::mcu::parse(&shm_mcu(SHARED)).unwrap();
    let x = shared_memory_x(&mcu).unwrap();
    assert!(
        x.contains("SRAM4 : ORIGIN = 0x38000000, LENGTH = 0x10000"),
        "{x}"
    );
    assert!(
        x.contains(".oxi_shared (NOLOAD)") && x.contains("} > SRAM4"),
        "{x}"
    );
    let f405 = crate::mcu::parse(REAL_MCU).unwrap();
    assert!(f405.shared.is_none() && shared_memory_x(&f405).is_none());
}

/// The bus's two-image test includes these generated sources: two images
/// of one placement, and an image built from a manifest whose `fix` is one
/// message deeper. `OXI_BLESS=1` rewrites them.
#[test]
fn the_bus_fixture_is_what_the_generator_writes() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../bus/src/shm_fixture");
    let r = good_shm();
    let (deeper, msgs) = shm_plan(
        &shm_mcu(SHARED),
        &shm_tasks().replace("Fix\"\ndepth = 2", "Fix\"\ndepth = 3"),
    );
    assert!(msgs.is_empty(), "{msgs:#?}");
    let deeper = deeper.unwrap();
    for (file, plan, image) in [
        ("image0.rs", &r, 0),
        ("image1.rs", &r, 1),
        ("image1_deeper.rs", &deeper, 1),
    ] {
        let want = format!(
            "// SPDX-License-Identifier: BSD-3-Clause\n\
             // Generated by oxi_board::placement::topics_rs (image {image}) from the Shm fixture of\n\
             // crates/board/src/placement/tests.rs; do not edit. OXI_BLESS=1 cargo test -p oxi-board\n\
             // --features std rewrites it.\n{}",
            topics_rs(plan, image).unwrap()
        );
        let path = dir.join(file);
        if std::env::var_os("OXI_BLESS").is_some() {
            std::fs::write(&path, &want).unwrap();
        }
        let have = std::fs::read_to_string(&path)
            .unwrap_or_default()
            .replace("\r\n", "\n");
        assert_eq!(
            have,
            want,
            "{} is stale; OXI_BLESS=1 rewrites it",
            path.display()
        );
    }
}

#[test]
fn an_image_gets_only_the_topics_it_has_an_end_of() {
    // Without the crossing `fix`, the m4 image (gps, which then publishes
    // nothing) has no topic, and the m7 image has `out` and `cmd`.
    let tasks = DUAL_TASKS
        .replace("publishes = [\"fix\"]", "")
        .replace("reads = [\"out\", \"fix\"]", "reads = [\"out\"]")
        .replace("reads = [\"fix\", \"cmd\"]", "reads = [\"cmd\"]");
    let b = board("dual", DUAL_GOOD);
    let (resolved, msgs) = run(DUAL_MCU, &tasks, Some(&b));
    assert!(msgs.is_empty(), "{msgs:#?}");
    let r = resolved.unwrap();
    let m7 = topics_rs(&r, 0).unwrap();
    let m4 = topics_rs(&r, 1).unwrap();
    assert!(
        m7.contains("type Out =") && m7.contains("type Cmd ="),
        "{m7}"
    );
    // `fix` has no end at all: Local, and in every image.
    assert!(
        m7.contains("type Fix =") && m4.contains("type Fix ="),
        "{m4}"
    );
    assert!(
        !m4.contains("type Out =") && !m4.contains("type Cmd ="),
        "{m4}"
    );
}

#[test]
fn a_topic_name_must_make_an_identifier() {
    let tasks = DUAL_TASKS
        .replace("[topic.cmd]", "[topic.Cmd-1]")
        .replace("\"cmd\"", "\"Cmd-1\"");
    let (_, msgs) = run(DUAL_MCU, &tasks, None);
    assert!(
        msgs.iter()
            .any(|m| m.contains("[topic.Cmd-1]: a topic name is lower snake case")),
        "{msgs:#?}"
    );
}

// --- Shared state outside the bus (ADR-0031 P5) ---

/// The fixture's tasks with shared statics: `CTR` written by the GNSS and
/// read by the link (may cross cores of one image), `BUF` touched by the
/// GNSS and the OSD (single-core until reworked), `HELD` by the control
/// interrupt and the motor task (pinned to the control core), and a
/// constant.
fn shared_tasks(extra: &str) -> String {
    format!(
        "{DUAL_TASKS}{}{extra}",
        r#"
[[shared]]
statics = ["gps::CTR"]
writes = ["gps"]
reads = ["link"]
share = "image"

[[shared]]
statics = ["gps::BUF"]
writes = ["gps"]
reads = ["osd"]
share = "core"
work = "a buffer the OSD reads as a set"

[[shared]]
statics = ["motor::HELD"]
writes = ["control", "motor"]
share = "core"

[[shared]]
statics = ["main::STAMP"]
share = "const"
"#
    )
}

/// The fixture with every topic plain, so that only the shared statics
/// can refuse a placement.
fn shared_msgs(mcu: &str, tasks: &str, placement: &str) -> (bool, Vec<String>) {
    let tasks = tasks.replace(
        "type = \"Out\"\ndepth = 2",
        "type = \"Out\"\ndepth = 2\nplain = true",
    );
    let b = board("dual", placement);
    let (resolved, msgs) = run(mcu, &tasks, Some(&b));
    (resolved.is_some(), msgs)
}

#[test]
fn the_f405_inventory_has_every_class() {
    // The real manifest's shared state (every board resolves with it, see
    // above). No totals are written here (parallel branches add statics):
    // every class is in use, no static is listed twice, and the classes
    // agree with `share` and `work`.
    let m = TaskManifest::parse(REAL_TASKS).unwrap();
    let mut n = BTreeMap::new();
    let mut seen = BTreeSet::new();
    for s in &m.shared {
        assert!(!s.statics.is_empty(), "a [[shared]] entry without statics");
        for st in &s.statics {
            assert!(seen.insert(st.as_str()), "{st} is listed twice");
        }
        let want = match (s.share.as_str(), s.work.is_some()) {
            ("core", false) => SharedClass::SingleCore,
            ("core", true) => SharedClass::NeedsWork,
            ("image", false) => SharedClass::OneImage,
            ("const", false) => SharedClass::Const,
            other => panic!("{:?}: share and work disagree: {other:?}", s.statics),
        };
        assert_eq!(s.class(), want, "{:?}", s.statics);
        *n.entry(s.class()).or_insert(0usize) += s.statics.len();
    }
    for c in [
        SharedClass::SingleCore,
        SharedClass::OneImage,
        SharedClass::NeedsWork,
        SharedClass::Const,
    ] {
        assert!(n.get(&c).is_some_and(|&k| k > 0), "no {c:?} static: {n:?}");
    }
    assert_eq!(n.values().sum::<usize>(), seen.len(), "{n:?}");
}

#[test]
fn a_static_shared_within_an_image_may_cross_its_cores() {
    // SMP: the GNSS and the OSD on c1, the link on c0; `CTR` crosses,
    // `BUF` does not.
    let (ok, msgs) = shared_msgs(SMP_MCU, &shared_tasks(""), SMP_PLACEMENT);
    assert!(ok, "{msgs:#?}");
}

#[test]
fn a_single_core_static_touched_from_two_cores_is_rejected() {
    // SMP: the GNSS on c1, the OSD on c0: `BUF` is split.
    let p = r#"
[placement]
control = "c0"

[placement.c0]
io = ["link", "usbdev", "motor", "osd"]
thread = ["writer"]

[placement.c1]
io = ["gps"]
"#;
    let (ok, msgs) = shared_msgs(SMP_MCU, &shared_tasks(""), p);
    assert!(!ok);
    assert!(
        msgs.iter().any(|m| m.contains(
            "static gps::BUF is single-core (share = \"core\") but is touched on c0 (image 0: osd) and c1 (image 0: gps): a buffer the OSD reads as a set"
        )),
        "{msgs:#?}"
    );
    assert!(!msgs.iter().any(|m| m.contains("gps::CTR")), "{msgs:#?}");
}

#[test]
fn any_static_touched_from_two_images_is_rejected() {
    // DUAL: the GNSS on the m4 image. `CTR` (shared within an image) and
    // `BUF` both have an end on each image; the constant has none.
    let (ok, msgs) = shared_msgs(DUAL_MCU, &shared_tasks(""), DUAL_GOOD);
    assert!(!ok);
    for name in ["gps::CTR", "gps::BUF"] {
        assert!(
            msgs.iter().any(|m| m.contains(&format!(
                "static {name} is touched by tasks of more than one image, on m7"
            )) && m.contains("each image has its own copy")),
            "{name}: {msgs:#?}"
        );
    }
    assert!(
        !msgs
            .iter()
            .any(|m| m.contains("STAMP") || m.contains("HELD")),
        "{msgs:#?}"
    );
}

#[test]
fn every_shared_static_passes_on_one_core() {
    let (resolved, msgs) = run(SMP_MCU, &shared_tasks(""), None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    assert!(resolved.is_some());
}

#[test]
fn a_bad_inventory_is_reported_before_the_placement() {
    for (extra, want) in [
        (
            "\n[[shared]]\nstatics = [\"gps::CTR\"]\nshare = \"const\"\n",
            "static \"gps::CTR\" is listed twice",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::Y\"]\nwrites = [\"sonar\"]\nshare = \"image\"\n",
            "\"sonar\" is neither a task nor control nor boot",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::Y\"]\nwrites = [\"gps\", \"link\"]\nshare = \"image\"\n",
            "share = \"image\" needs one writer, or writers all on the control core by the manifest; written by gps, link",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::Y\"]\nwrites = [\"gps\"]\nreads = [\"osd\"]\nshare = \"core\"\n",
            "share = \"core\" but a placement may put gps, osd on different cores; state what it needs",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::Y\"]\nwrites = [\"gps\"]\nshare = \"image\"\nwork = \"w\"\n",
            "work is stated for share = \"core\" only",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::Y\"]\nreads = [\"gps\"]\nshare = \"const\"\n",
            "share = \"const\" has no writes and no reads",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::y\"]\nshare = \"const\"\n",
            "\"x::y\" is not <module>::<NAME>",
        ),
        (
            "\n[[shared]]\nstatics = [\"x::Y\"]\nshare = \"cores\"\n",
            "share = \"cores\" is unknown",
        ),
    ] {
        let (resolved, msgs) = run(DUAL_MCU, &shared_tasks(extra), None);
        assert!(resolved.is_none(), "{extra}");
        assert!(
            msgs.iter().any(|m| m.contains(want)),
            "{extra}\nexpected '{want}' in {msgs:#?}"
        );
    }
}

#[test]
fn a_task_and_the_task_it_starts_may_share_a_single_core_static() {
    // `usbdev` is started by `link`, so it is always placed with it.
    let extra = "\n[[shared]]\nstatics = [\"usb::EP\"]\nwrites = [\"usbdev\", \"link\"]\nshare = \"core\"\n";
    let (resolved, msgs) = run(DUAL_MCU, &shared_tasks(extra), None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    assert!(resolved.is_some());
}

#[test]
fn the_scan_finds_every_static_item_and_nothing_else() {
    let src = r##"
// static IN_COMMENT: u8 = 0;
/* static IN_BLOCK: u8 = 0; /* nested */ static STILL_IN_BLOCK: u8 = 0; */
static PLAIN: AtomicU32 = AtomicU32::new(0);
pub static PUBLIC: crate::topic::Battery = crate::topic::Battery::new();
pub(crate) static CRATE: [AtomicU8; 4] = [const { AtomicU8::new(0) }; 4];
static mut RAW: u32 = 0;
static LONG: Mutex<CriticalSectionRawMutex, RefCell<Queue<4>>> =
    Mutex::new(RefCell::new(Queue::new()));
fn f(s: &'static str) -> &'static str {
    static LOCAL: StaticCell<[u8; 8]> = StaticCell::new();
    let _ = "static IN_STRING: u8 = 0;";
    let _ = r#"static IN_RAW: u8 = 0;"#;
    let _ = '"';
    let _ = '\'';
    s
}
const NOT_A_STATIC: u8 = 0;
let staticky = 1;
"##;
    let found = scan_statics("m", "m.rs", src);
    let got: Vec<(&str, &str, bool)> = found
        .iter()
        .map(|f| (f.path.as_str(), f.kind.as_str(), f.is_topic()))
        .collect();
    assert_eq!(
        got,
        vec![
            ("m::PLAIN", "AtomicU32", false),
            ("m::PUBLIC", "crate::topic::Battery", true),
            ("m::CRATE", "[AtomicU8; 4]", false),
            ("m::RAW", "u32", false),
            (
                "m::LONG",
                "Mutex<CriticalSectionRawMutex, RefCell<Queue<4>>>",
                false
            ),
            ("m::LOCAL", "StaticCell<[u8; 8]>", false),
        ]
    );
    assert_eq!(found[0].at, "m.rs:4");
    assert_eq!(found[5].at, "m.rs:11");
}

#[test]
fn the_inventory_must_match_the_source() {
    let m = TaskManifest::parse(&shared_tasks("")).unwrap();
    let f = |path: &str, kind: &str| FoundStatic {
        path: path.to_string(),
        kind: kind.to_string(),
        at: format!("{path}.rs:1"),
    };
    let mut r = Report::default();
    check_inventory(
        &m,
        &[
            f("gps::CTR", "AtomicU32"),
            f("gps::BUF", "Buf"),
            f("motor::HELD", "AtomicBool"),
            f("main::STAMP", "Stamp"),
            f("gps::FIX", "crate::topic::Fix"),
        ],
        &mut r,
    );
    assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);

    let mut r = Report::default();
    check_inventory(
        &m,
        &[
            f("gps::CTR", "crate::topic::Fix"),
            f("gps::BUF", "Buf"),
            f("main::STAMP", "Stamp"),
            f("osd::NEW", "AtomicU8"),
            f("osd::NEW", "AtomicU8"),
        ],
        &mut r,
    );
    let msgs: Vec<String> = r.diagnostics.iter().map(ToString::to_string).collect();
    for want in [
        "static gps::CTR is a topic (crate::topic::Fix); its definition is its [topic.*]",
        "static osd::NEW (AtomicU8) is not in the tasks.toml inventory",
        "a second static named osd::NEW",
        "[[shared]] names motor::HELD, which the scanned sources do not have",
    ] {
        assert!(
            msgs.iter().any(|m| m.contains(want)),
            "expected '{want}' in {msgs:#?}"
        );
    }
}
