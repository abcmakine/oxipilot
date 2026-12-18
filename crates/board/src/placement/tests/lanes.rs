// SPDX-License-Identifier: BSD-3-Clause
//! Topic lanes and the generated topic types (ADR-0031 P4).

use super::shm::shm_mcu;
use super::*;

/// A symmetric two-core MCU: both cores in one image (an RP2350-like chip;
/// made up, no such file in the repository).
pub(super) const SMP_MCU: &str = r#"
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
pub(super) const SMP_PLACEMENT: &str = r#"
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

pub(super) fn lane(r: &Resolved, name: &str) -> TopicLane {
    r.topics.iter().find(|t| t.name == name).unwrap().lane
}

#[test]
fn every_f405_topic_is_generated_local_with_its_manifest_type_and_depth() {
    let (resolved, msgs) = run(REAL_MCU, REAL_TASKS, None);
    assert!(msgs.is_empty(), "{msgs:#?}");
    let src = topics_rs(&resolved.unwrap(), 0).unwrap();
    // The F405's default is NN-capable: its three NN topics are in.
    assert_eq!(src.matches("pub(crate) type ").count(), 42, "{src}");
    assert_eq!(src.matches("::oxi_bus::Local>;").count(), 42, "{src}");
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
