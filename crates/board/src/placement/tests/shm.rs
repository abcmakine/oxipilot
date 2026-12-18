// SPDX-License-Identifier: BSD-3-Clause
//! The shared region (ADR-0031 P6).

use super::lanes::lane;
use super::*;

const SHARED: &str = "
[shared]
region = \"SRAM4\"
origin = 0x38000000
length = 0x10000
";

/// The fixture MCU with `shared` in place of its own shared region.
pub(super) fn shm_mcu(shared: &str) -> String {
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
