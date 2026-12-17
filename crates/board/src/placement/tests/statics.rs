// SPDX-License-Identifier: BSD-3-Clause
//! Shared state outside the bus (ADR-0031 P5).

use super::lanes::{SMP_MCU, SMP_PLACEMENT};
use super::*;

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
