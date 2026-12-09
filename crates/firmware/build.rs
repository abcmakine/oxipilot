// SPDX-License-Identifier: BSD-3-Clause
//! Link layout of the firmware, from `memory.x` and, when one is named, a
//! board definition.
//!
//! `memory.x` lives in `link/`, not in this crate's root: the linker
//! looks for an included script in its working directory (the crate root)
//! before the search paths, so a `memory.x` there would always win.
//!
//! `OXI_BOARD=<board.toml>` (a path, relative to this crate or absolute)
//! names a board file: it is linted like boardlint does. The FLASH region
//! the firmware links into comes from
//! `oxi_board::layout::firmware_link` (ADR-0042 OB3): on a chip whose
//! table has a `[boot_layout]`, slot A after the image header (OxiBoot
//! starts it), or slot A's start when the board file has a
//! `[boot.interim]` (a shipped bootloader still starts it). A board with
//! `board.app_offset` (the Crazyflie, until its deferred package) or a
//! chip without a layout links as before OB3: the flash region of
//! `link/memory.x` or the table's `[link]`, moved up by the offset. The
//! linked script is always a copy written to `OUT_DIR`, with the board
//! image's address as the symbol `__oxi_board_image`.
//!
//! `OUT_DIR/layout.rs` gives `main.rs` the vector table's address, the
//! firmware region's length, slot A, the layout's name, what starts the
//! firmware and the request word that keeps that bootloader on USB, so
//! the boot CRC, VTOR, the boot text and the reboot command use the
//! numbers the linker used. Nothing here knows a board: it is data.
//!
//! Task placement (ADR-0031): `tasks.toml` (the firmware's task manifest),
//! the MCU file's `[[core]]` entries and the board's `[placement]` (or,
//! without one or without `OXI_BOARD`, the MCU's `[placement_default]`)
//! are joined and checked by `oxi_board::placement::lint`, then written as
//! `OUT_DIR/placement.rs` (the I/O executor's software interrupt and the
//! start lists as macros) and `OUT_DIR/executors.rs` (the executor static
//! and its interrupt handler), and the topic types as `OUT_DIR/topics.rs`
//! (`oxi_board::placement::topics_rs`: per topic a `Topic` and a
//! `Subscriber` alias with the manifest's message type and depth and the
//! lane its placement needs; every lane is `Local` while one image has
//! one core). The image built is the one of the core
//! `OXI_CORE` names, by default the control core; this stage generates one
//! core per image (no multi-core executor yet).
//!
//! The ground station's metadata (ADR-0048 AO1): `OUT_DIR/metadata/`
//! holds `general.json` and `actuators.json` of the board file (the
//! default board without `OXI_BOARD`), and `OUT_DIR/metadata.rs` the
//! general file's CRC that `COMPONENT_METADATA` sends.
//!
//! The MCU (ADR-0033 Decision 1) is the one `mcu-<name>` feature enabled
//! (`mcu-stm32f405` by default); its table is `mcu/<name>.toml`. The build
//! stops when the feature's `embassy-stm32/<chip>` (in Cargo.toml) is not
//! the table's `embassy_chip`, its `platform-embassy/<family>` is not the
//! table's `family`, the image's core is not built for `TARGET`, or the
//! board file (`OXI_BOARD`) names another MCU.

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use oxi_board::board::BoardDef;
use oxi_board::placement::{self, Slot};

/// The neural-network door (ADR-0054 section 6): the build carries the
/// feature `nn` exactly when the board's budget (its MCU's `[nn]`, lowered
/// by the board file) makes the image NN-capable; `tools/fw-build.sh`
/// passes it from the same files.
fn check_nn(def: Option<&oxi_board::board::BoardDef>, mcu: &oxi_board::mcu::McuDef) {
    let built = env::var_os("CARGO_FEATURE_NN").is_some();
    let budget = oxi_board::nn::budget(def, mcu);
    let capable = budget.capable();
    // The per-port boot check reads the budget (`nn::platform`).
    println!(
        "cargo:rustc-env=OXI_NN_MACS_PER_MS={}",
        budget.step_macs_per_ms
    );
    assert!(
        built == capable,
        "the board's [nn] budget makes this image {}NN-capable, but the build {} the feature nn (tools/fw-build.sh passes it from the board and MCU files)",
        if capable { "" } else { "not " },
        if built { "has" } else { "lacks" }
    );
}

/// The vehicle classes (DL71, ADR-0052 section 2): the build carries at
/// least one `class-*` feature and every class the board file lists.
fn check_classes(def: Option<&oxi_board::board::BoardDef>) {
    let built =
        |n: &str| env::var_os(format!("CARGO_FEATURE_CLASS_{}", n.to_uppercase())).is_some();
    let names = oxi_board::classes::NAMES;
    assert!(
        names.iter().any(|(n, _)| built(n)),
        "no vehicle class feature: build with class-multirotor (tools/fw-build.sh passes the board's classes)"
    );
    if let Some(d) = def {
        let mask = d.board.class_mask();
        for (n, b) in names {
            assert!(
                mask & b == 0 || built(n),
                "OXI_BOARD lists the class {n}, but this build has no feature class-{n}"
            );
        }
    }
}

fn main() {
    let dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR"));
    let out = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let mcu = firmware_mcu(&dir);
    println!("cargo:rerun-if-changed=link/memory.x");
    println!("cargo:rerun-if-env-changed=OXI_BOARD");
    println!("cargo:rerun-if-env-changed=OXI_CORE");
    println!("cargo:rerun-if-changed=tasks.toml");

    let link = dir.join("link");
    let table = mcu_table(&dir, &mcu);
    let memory = fs::read_to_string(link.join("memory.x")).expect("link/memory.x");
    let (line, origin, len) = match &table.link {
        Some(l) => {
            let f = region(&table, &l.flash, &mcu);
            ("", f.origin, f.length)
        }
        None => flash_region(&memory).expect("memory.x: no FLASH ORIGIN/LENGTH line"),
    };
    let (offset, board, def) = match env::var("OXI_BOARD") {
        Ok(path) if !path.is_empty() => {
            println!("cargo:rerun-if-changed={path}");
            let def = board_def(&dir, Path::new(&path), &mcu);
            (def.board.app_offset.unwrap_or(0), path, Some(def))
        }
        _ => (0, String::new(), None),
    };
    write_placement(&dir, &out, def.as_ref(), &board, &mcu);
    write_metadata(&dir, &out, &board);
    write_version(&dir, &out);
    // The ADS-B receiver's code (`src/adsb.rs`) only for a board whose
    // file gives a port the traffic role (DL321): a board without a
    // receiver carries none of it.
    println!("cargo::rustc-check-cfg=cfg(oxi_traffic)");
    let traffic = def.as_ref().is_some_and(|d| {
        d.uart
            .values()
            .any(|u| u.default.as_deref() == Some(oxi_board::ports::UartFunction::Traffic.name()))
    });
    if traffic {
        println!("cargo::rustc-cfg=oxi_traffic");
    }
    check_classes(def.as_ref());
    check_nn(def.as_ref(), &table);

    // ADR-0042 OB3: on a chip with a `[boot_layout]` the firmware links in
    // slot A (after the image header under OxiBoot, at the slot's start
    // under a board's interim bootloader). Without a layout, or for a
    // board that keeps a foreign bootloader through `board.app_offset`,
    // it links as before: the flash region moved up by the offset.
    let fw = oxi_board::layout::firmware_link(&table, def.as_ref())
        .unwrap_or_else(|e| panic!("mcu/{mcu}.toml: {e}"));
    let (start, length, image) = match &fw {
        Some(f) => (f.origin, f.length, f.board_image),
        None => {
            assert!(
                offset < len,
                "{board}: board.app_offset {offset:#x} is past the firmware region ({len:#x} bytes)"
            );
            (origin + offset, len - offset, PRE_LAYOUT_BOARD_IMAGE)
        }
    };
    let why = match &fw {
        Some(f) => format!(
            "slot A of layout {} ({:?}, header {:#x})",
            f.layout, f.starter, f.hdr_size
        ),
        None if offset != 0 => format!("board.app_offset {offset:#x} ({board})"),
        None => "the flash region".into(),
    };
    let text = match &table.link {
        Some(l) => generated_memory_x(&table, l, &mcu, start, length, &why),
        None => memory.replace(
            line,
            &format!(
                "  FLASH : ORIGIN = {start:#010x}, LENGTH = {length:#x}  /* {why}, by build.rs */"
            ),
        ),
    };
    let text = with_cpu_statics(&table, &mcu, &text);
    let text = with_shared(&table, &mcu, &text);
    // The board image's address for the platform layer
    // (`platform_embassy::board`), from the same layout.
    let text = format!("{text}\n__oxi_board_image = {image:#010x};\n");
    fs::write(out.join("memory.x"), text).expect("write memory.x");
    println!("cargo:rustc-link-search={}", out.display());

    let mut store = param_slots(&dir, start, length, &mcu);
    // The plans' capacities (ADR-0057 NP1): the MCU table's `[plans]`,
    // none without one.
    let plans = table.plans.unwrap_or(oxi_board::mcu::PlansDef {
        mission: 0,
        fence: 0,
        rally: 0,
    });
    let _ = write!(
        store,
        "/// Mission items the vehicle takes (MCU table `[plans] mission`).\n\
         pub const PLAN_MISSION: usize = {};\n\
         /// Fence items the vehicle takes (`[plans] fence`).\n\
         pub const PLAN_FENCE: usize = {};\n\
         /// Rally points the vehicle takes (`[plans] rally`).\n\
         pub const PLAN_RALLY: usize = {};\n",
        plans.mission, plans.fence, plans.rally
    );
    let (slot, starter, layout_name) = match &fw {
        Some(f) => (
            f.slot_origin,
            match f.starter {
                oxi_board::layout::Starter::OxiBoot => "OxiBoot",
                oxi_board::layout::Starter::Interim => "Interim",
            },
            f.layout.clone(),
        ),
        None => (start, "Direct", String::new()),
    };
    let stay = def
        .as_ref()
        .and_then(|d| d.boot.as_ref())
        .and_then(|b| b.interim.as_ref())
        .map_or(oxi_board::boot_request::STAY, |i| {
            assert_eq!(
                i.stay_register, "rtc_bkp0",
                "{board}: boot.interim.stay_register: the firmware writes only rtc_bkp0"
            );
            i.stay_value
        });
    // The chip's ROM loader (`[rom_loader] address`, ADR-0042): where
    // `platform_embassy::dfu::check` jumps; `None` without the section.
    let rom_loader = table.rom_loader.as_ref().map_or_else(
        || "None".to_string(),
        |r| format!("Some({:#010x})", r.address),
    );
    let _ = write!(
        store,
        "/// The chip's ROM loader in system memory (MCU table `[rom_loader]
         /// address`); `None`: the table has none.
         pub const ROM_LOADER: Option<u32> = {rom_loader};
"
    );
    fs::write(
        out.join("layout.rs"),
        format!(
            "/// Flash base of the MCU (memory.x).\n\
             pub const FLASH_ORIGIN: usize = {origin:#x};\n\
             /// The board file's `board.app_offset` (0 without one); the board\n\
             /// image must carry the same.\n\
             pub const APP_OFFSET: usize = {offset:#x};\n\
             /// The firmware's vector table, where the linker put it ({why}).\n\
             pub const APP_START: usize = {start:#x};\n\
             /// Length of the firmware region from that start.\n\
             pub const APP_LEN: usize = {length:#x};\n\
             /// Slot A's start (the packed image's load address).\n\
             pub const SLOT_A: usize = {slot:#x};\n\
             /// The layout's name (`[boot_layout] name`; empty: none).\n\
             pub const LAYOUT: &str = \"{layout_name}\";\n\
             /// What starts this firmware.\n\
             pub const STARTER: crate::Starter = crate::Starter::{starter};\n\
             /// The request word that keeps the bootloader on USB.\n\
             pub const STAY_WORD: u32 = {stay:#x};\n\
             /// The board image's address (also `__oxi_board_image`).\n\
             pub const BOARD_IMAGE: usize = {image:#x};\n{store}"
        ),
    )
    .expect("write layout.rs");
}

/// The firmware's version (`OUT_DIR/version.rs`): the numbers of this
/// crate's `version` in Cargo.toml (the one source of the number) and the
/// git commit the build was made from, `git rev-parse --short=8 HEAD`,
/// with "-dirty" when tracked files differ from it. Without git (or
/// outside a checkout) the hash is "unknown" and the build goes on.
fn write_version(dir: &Path, out: &Path) {
    let num = |k: &str| -> u8 {
        env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| panic!("{k} is not a number under 256"))
    };
    let (major, minor, patch) = (
        num("CARGO_PKG_VERSION_MAJOR"),
        num("CARGO_PKG_VERSION_MINOR"),
        num("CARGO_PKG_VERSION_PATCH"),
    );
    let git = |args: &[&str]| -> Option<String> {
        let o = std::process::Command::new("git")
            .args(args)
            .current_dir(dir)
            .output()
            .ok()?;
        o.status
            .success()
            .then(|| String::from_utf8_lossy(&o.stdout).trim().to_string())
    };
    let hash = git(&["rev-parse", "--short=8", "HEAD"])
        .filter(|h| !h.is_empty() && h.bytes().all(|b| b.is_ascii_hexdigit()));
    let dirty = hash.is_some()
        && git(&["status", "--porcelain", "--untracked-files=no"]).is_some_and(|s| !s.is_empty());
    let hash = hash.unwrap_or_else(|| "unknown".to_string());
    let build = if dirty {
        format!("{hash}-dirty")
    } else {
        hash.clone()
    };
    // A new commit, a checkout or a staged change: HEAD, the branch's ref
    // and the index move. Only files that exist (a missing one would rerun
    // every build).
    let mut watch = vec![];
    if let Some(g) = git(&["rev-parse", "--absolute-git-dir"]) {
        watch.push(PathBuf::from(&g).join("HEAD"));
        watch.push(PathBuf::from(&g).join("index"));
    }
    if let Some(c) = git(&["rev-parse", "--path-format=absolute", "--git-common-dir"]) {
        watch.push(PathBuf::from(&c).join("packed-refs"));
        if let Some(r) = git(&["symbolic-ref", "-q", "HEAD"]) {
            watch.push(PathBuf::from(&c).join(r));
        }
    }
    for w in watch.iter().filter(|w| w.exists()) {
        println!("cargo:rerun-if-changed={}", w.display());
    }
    // An edit to this crate's sources makes the tree dirty.
    println!("cargo:rerun-if-changed=src");
    println!("cargo:rerun-if-changed=Cargo.toml");
    let mut custom = [0u8; 8];
    for (d, s) in custom.iter_mut().zip(hash.bytes()) {
        *d = s;
    }
    fs::write(
        out.join("version.rs"),
        format!(
            "/// Cargo.toml's version, major.\n\
             pub const MAJOR: u8 = {major};\n\
             /// Minor.\n\
             pub const MINOR: u8 = {minor};\n\
             /// Patch.\n\
             pub const PATCH: u8 = {patch};\n\
             /// The version as text.\n\
             pub const VERSION: &str = \"{major}.{minor}.{patch}\";\n\
             /// The build: the git commit's first 8 characters, \"-dirty\" when\n\
             /// tracked files had changes, or \"unknown\" without git.\n\
             pub const BUILD: &str = \"{build}\";\n\
             /// The commit hash alone, ASCII, zero-padded (`flight_custom_version`).\n\
             pub const HASH: [u8; 8] = {custom:?};\n"
        ),
    )
    .expect("write version.rs");
}

/// The board the image's metadata describes without `OXI_BOARD` (as the
/// driver set, `crates/drivers/build.rs`).
const DEFAULT_BOARD: &str = "../../boards/geprc-f405-hd.toml";

/// The ground station's metadata of the board (ADR-0048 AO1, ADR-0043
/// 6.2): `OUT_DIR/metadata/general.json` and `actuators.json`, and
/// `OUT_DIR/metadata.rs` with the general file's CRC and URI for
/// `COMPONENT_METADATA`. The same `oxi_board::metadata::for_board` that
/// boardlint's `--image-dir` writes beside the board image, so the CRC
/// names those files.
fn write_metadata(dir: &Path, out: &Path, board: &str) {
    let name = if board.is_empty() {
        DEFAULT_BOARD
    } else {
        board
    };
    let path = if Path::new(name).is_absolute() {
        PathBuf::from(name)
    } else {
        dir.join(name)
    };
    println!("cargo:rerun-if-changed={}", path.display());
    let text = fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let def = oxi_board::board::parse(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let root = dir.join("../..");
    let mcu = oxi_board::mcu::load(&root.join(format!("mcu/{}.toml", def.board.mcu)))
        .unwrap_or_else(|e| panic!("{e}"));
    let drivers = oxi_board::drivers::DriverCatalog::parse(
        &fs::read_to_string(root.join("crates/drivers/manifest.toml")).expect("driver manifest"),
    )
    .expect("driver manifest");
    let report = oxi_board::lint::lint(&def, &mcu, &drivers);
    let m = oxi_board::metadata::for_board(&def, &mcu, &report)
        .unwrap_or_else(|e| panic!("{}: metadata: {e}", path.display()));
    let files = out.join("metadata");
    fs::create_dir_all(&files).expect("metadata dir");
    fs::write(files.join(oxi_board::metadata::GENERAL_URI), &m.general).expect("general.json");
    fs::write(files.join(oxi_board::metadata::ACTUATORS_URI), &m.actuators)
        .expect("actuators.json");
    fs::write(
        out.join("metadata.rs"),
        format!(
            "// Generated by build.rs from {}. Do not edit.\n\
             /// CRC-32 of the general metadata file (`COMPONENT_METADATA`).\n\
             pub const GENERAL_CRC: u32 = {:#010x};\n\
             /// The general metadata file's URI.\n\
             pub const GENERAL_URI: &str = \"{}\";\n",
            def.board.uid,
            m.general_crc,
            oxi_board::metadata::GENERAL_URI
        ),
    )
    .expect("write metadata.rs");
}

/// Where the board image was before OB3 (flash sector 11 of the F405,
/// sector 7 of the H7's bank 1), for a firmware not on a layout: a board
/// with `board.app_offset` or a chip without `[boot_layout]`. It goes with
/// the last of them (the Crazyflie's deferred package, the H757's layout).
const PRE_LAYOUT_BOARD_IMAGE: u32 = 0x080E_0000;

/// A `[[memory]]` region of the table by name.
fn region<'a>(
    table: &'a oxi_board::mcu::McuDef,
    name: &str,
    mcu: &str,
) -> &'a oxi_board::mcu::MemoryRegion {
    table
        .memory
        .iter()
        .find(|m| m.name == name)
        .unwrap_or_else(|| panic!("mcu/{mcu}.toml: [link] names {name}, no such [[memory]]"))
}

/// `memory.x` from the table's `[link]` (ADR-0033 BC7d): FLASH is the
/// firmware's part of the flash region (`start`, `length`: slot A, or the
/// region after the board's offset), RAM the data region, and the
/// initial stack pointer the top of the stack region (its own MEMORY
/// entry when it is not RAM).
fn generated_memory_x(
    table: &oxi_board::mcu::McuDef,
    l: &oxi_board::mcu::LinkDef,
    mcu: &str,
    start: u32,
    length: u32,
    why: &str,
) -> String {
    let flash = region(table, &l.flash, mcu);
    let ram = region(table, &l.ram, mcu);
    let stack = region(table, &l.stack, mcu);
    let mut t = String::new();
    let _ = writeln!(
        t,
        "/* Generated by build.rs from mcu/{mcu}.toml [link] and [[memory]]; FLASH: {why}. Do not edit. */"
    );
    let _ = writeln!(t, "MEMORY\n{{");
    let _ = writeln!(
        t,
        "  FLASH : ORIGIN = {start:#010x}, LENGTH = {length:#x}  /* {} */",
        flash.name
    );
    let _ = writeln!(
        t,
        "  RAM   : ORIGIN = {:#010x}, LENGTH = {:#x}  /* {} */",
        ram.origin, ram.length, ram.name
    );
    if stack.name != ram.name {
        let _ = writeln!(
            t,
            "  {} : ORIGIN = {:#010x}, LENGTH = {:#x}",
            stack.name, stack.origin, stack.length
        );
    }
    let _ = writeln!(t, "}}");
    let top = if stack.name == ram.name {
        "RAM".to_string()
    } else {
        stack.name.clone()
    };
    let _ = writeln!(t, "_stack_start = ORIGIN({top}) + LENGTH({top});");
    if stack.name != ram.name {
        // The stack has its region to itself: its end (cortex-m-rt checks
        // it is below the start) is the region's bottom, not the end of
        // the data in RAM.
        let _ = writeln!(t, "_stack_end = ORIGIN({top});");
    }
    t
}

/// The region the MCU table offers for CPU-only statics (ADR-0058 RC1,
/// `oxi_board::mcu::place` with `Need::CpuOnly`; DL401) added to
/// `memory.x`: its line in the MEMORY block, and an output section there
/// that takes the CPU-only statics (input sections `.bss.oxi_cpu.*`, see
/// `src/log.rs`). It is inserted before cortex-m-rt's `.bss`, so its
/// pattern is matched first; cortex-m-rt does not zero it, the start-up
/// does (`src/handover.rs`, `__soxi_cpu_bss..__eoxi_cpu_bss`). On an MCU
/// that offers no spare CPU-only region those statics fall into `.bss`
/// like any other and the two symbols are equal: nothing to zero.
fn with_cpu_statics(table: &oxi_board::mcu::McuDef, mcu: &str, text: &str) -> String {
    use oxi_board::mcu::{Need, Placed, place};
    let Placed::Region(r) = place(table, Need::CpuOnly) else {
        return format!("{text}\n__soxi_cpu_bss = 0;\n__eoxi_cpu_bss = 0;\n");
    };
    let end = text
        .find("MEMORY")
        .and_then(|m| text[m..].find('}').map(|c| m + c))
        .unwrap_or_else(|| panic!("mcu/{mcu}.toml: memory.x has no MEMORY block"));
    let mut t = String::from(&text[..end]);
    let _ = writeln!(
        t,
        "  {} : ORIGIN = {:#010x}, LENGTH = {:#x}  /* CPU-only statics */",
        r.name, r.origin, r.length
    );
    t.push_str(&text[end..]);
    let _ = write!(
        t,
        "\nSECTIONS\n{{\n  .oxi_cpu_bss (NOLOAD) : ALIGN(4)\n  {{\n    \
         __soxi_cpu_bss = .;\n    *(.bss.oxi_cpu.*);\n    . = ALIGN(4);\n    \
         __eoxi_cpu_bss = .;\n  }} > {}\n}}\nINSERT BEFORE .bss;\n",
        r.name
    );
    t
}

/// The region both images of a two-core MCU map (`[shared]`, ADR-0031
/// P6, ADR-0033 BC8) added to `memory.x`: its MEMORY line and a NOLOAD
/// output section at its start that takes `.oxi_shared` (embassy's
/// `SharedData`, `src/dual_core.rs`). The M4 image's link script puts the
/// same section at the same address; the assert keeps it there. An MCU
/// without `[shared]` gets nothing.
fn with_shared(table: &oxi_board::mcu::McuDef, mcu: &str, text: &str) -> String {
    let Some(r) = &table.shared else {
        return text.to_string();
    };
    let end = text
        .find("MEMORY")
        .and_then(|m| text[m..].find('}').map(|c| m + c))
        .unwrap_or_else(|| panic!("mcu/{mcu}.toml: memory.x has no MEMORY block"));
    let mut t = String::from(&text[..end]);
    let _ = writeln!(
        t,
        "  {} : ORIGIN = {:#010x}, LENGTH = {:#x}  /* [shared]: both images */",
        r.region, r.origin, r.length
    );
    t.push_str(&text[end..]);
    let _ = write!(
        t,
        "\nSECTIONS\n{{\n  .oxi_shared {o:#010x} (NOLOAD) : ALIGN(8)\n  {{\n    \
         KEEP(*(.oxi_shared .oxi_shared.*));\n  }} > {r}\n}}\nINSERT BEFORE .bss;\n\
         ASSERT(ADDR(.oxi_shared) == {o:#010x}, \"the shared section moved\");\n",
        o = r.origin,
        r = r.region
    );
    t
}

/// The parameter store's slots from the MCU table (`[flash]`,
/// `[param_store]`, ADR-0034) as a `PARAM_SLOTS` constant; refuses a slot
/// that overlaps the firmware region of `memory.x`. A table without
/// `[param_store]` (the H7 tables: the Cube's store is its FRAM, a later
/// package) gets two empty slots, which the firmware reads as "no store".
fn param_slots(dir: &Path, origin: u32, len: u32, name: &str) -> String {
    let mcu = mcu_table(dir, name);
    if mcu.param_store.is_none() {
        return format!(
            "/// No parameter store: mcu/{name}.toml has no `[param_store]`.\n\
             pub const PARAM_SLOTS: [platform_embassy::param_flash::Sector; 2] =\n    \
             [platform_embassy::param_flash::Sector {{ number: 0, origin: 0, length: 0 }}; 2];\n"
        );
    }
    let slots = mcu
        .param_slots()
        .unwrap_or_else(|e| panic!("mcu/{name}.toml: {e}"));
    let end = u64::from(origin) + u64::from(len);
    let mut s = String::from(
        "/// The parameter store's slots, slot 0 first (MCU table `[param_store]`).\n\
         pub const PARAM_SLOTS: [platform_embassy::param_flash::Sector; 2] = [\n",
    );
    for slot in slots {
        let (a, b) = (
            u64::from(slot.origin),
            u64::from(slot.origin) + u64::from(slot.length),
        );
        assert!(
            b <= u64::from(origin) || a >= end,
            "mcu/{name}.toml: parameter sector {} ({a:#x}..{b:#x}) overlaps the firmware region of memory.x ({origin:#x}..{end:#x})",
            slot.sector
        );
        let _ = writeln!(
            s,
            "    platform_embassy::param_flash::Sector {{ number: {}, origin: {:#010x}, length: {:#x} }},",
            slot.sector, slot.origin, slot.length
        );
    }
    s.push_str("];\n");
    s
}

/// The FLASH line of `memory.x` and its origin and length in bytes.
fn flash_region(memory: &str) -> Option<(&str, u32, u32)> {
    let line = memory
        .lines()
        .find(|l| l.trim_start().starts_with("FLASH") && l.contains("ORIGIN"))?;
    let value = |key: &str| -> Option<u32> {
        let rest = line
            .split(key)
            .nth(1)?
            .trim_start()
            .strip_prefix('=')?
            .trim_start();
        let token: String = rest
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric())
            .collect();
        number(&token)
    };
    Some((line, value("ORIGIN")?, value("LENGTH")?))
}

/// `0x0800_0000`, `768K`, `1M`, `4096`.
fn number(t: &str) -> Option<u32> {
    if let Some(h) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        return u32::from_str_radix(h, 16).ok();
    }
    let (digits, scale) = match t.as_bytes().last()? {
        b'K' | b'k' => (&t[..t.len() - 1], 1024),
        b'M' | b'm' => (&t[..t.len() - 1], 1024 * 1024),
        _ => (t, 1),
    };
    digits.parse::<u32>().ok()?.checked_mul(scale)
}

/// The MCU table this firmware is built for (with its family file).
fn mcu_table(dir: &Path, name: &str) -> oxi_board::mcu::McuDef {
    let mcu_path = dir.join(format!("../../mcu/{name}.toml"));
    println!("cargo:rerun-if-changed={}", mcu_path.display());
    println!(
        "cargo:rerun-if-changed={}",
        dir.join("../../mcu/family").display()
    );
    oxi_board::mcu::load(&mcu_path).unwrap_or_else(|e| panic!("{e}"))
}

/// The MCU this firmware is compiled for: the one `mcu-<name>` feature
/// enabled, checked against its table (see the crate comment).
fn firmware_mcu(dir: &Path) -> String {
    println!("cargo:rerun-if-changed=Cargo.toml");
    let manifest = fs::read_to_string(dir.join("Cargo.toml")).expect("Cargo.toml");
    // `mcu-<name> = ["embassy-stm32/<chip>", "platform-embassy/<family>"]`
    let features: Vec<(&str, &str)> = manifest
        .lines()
        .filter_map(|l| {
            let (key, value) = l.split_once('=')?;
            Some((key.trim().strip_prefix("mcu-")?, value))
        })
        .collect();
    let enabled: Vec<&(&str, &str)> = features
        .iter()
        .filter(|(name, _)| {
            env::var_os(format!(
                "CARGO_FEATURE_MCU_{}",
                name.to_uppercase().replace('-', "_")
            ))
            .is_some()
        })
        .collect();
    let all: Vec<String> = features.iter().map(|(n, _)| format!("mcu-{n}")).collect();
    let [&(name, value)] = enabled[..] else {
        panic!(
            "enable exactly one MCU feature ({}); {} enabled",
            all.join(", "),
            enabled.len()
        );
    };
    let named = |dep: &str| -> String {
        value
            .split('"')
            .find_map(|t| t.strip_prefix(dep))
            .unwrap_or_else(|| panic!("Cargo.toml: feature mcu-{name} names no {dep}<..>"))
            .to_string()
    };
    let (chip, family) = (named("embassy-stm32/"), named("platform-embassy/"));
    let table = mcu_table(dir, name);
    assert!(
        table.mcu.embassy_chip.as_deref() == Some(chip.as_str()),
        "feature mcu-{name} enables embassy-stm32/{chip}, mcu/{name}.toml says embassy_chip = {:?}",
        table.mcu.embassy_chip
    );
    assert!(
        table.mcu.family.as_deref() == Some(family.as_str()),
        "feature mcu-{name} enables platform-embassy/{family}, mcu/{name}.toml says family = {:?}",
        table.mcu.family
    );
    // The family as a cfg for the few lines of main.rs that differ by
    // family (clock setup, timer clock enable); never a board or chip name.
    println!("cargo::rustc-check-cfg=cfg(oxi_family, values(\"stm32f4\", \"stm32h7\"))");
    println!("cargo::rustc-cfg=oxi_family=\"{family}\"");
    // An MCU with two cores (the table's `[[core]]` entries): its chip
    // feature is a per-core one (`-cm7`), whose HAL starts with
    // `init_primary` and whose power block has the SMPS (ADR-0033 BC8).
    println!("cargo::rustc-check-cfg=cfg(oxi_dual_core)");
    if table.core.len() > 1 {
        println!("cargo::rustc-cfg=oxi_dual_core");
    }
    name.to_string()
}

/// Lints the placement and writes `placement.rs` and `executors.rs`.
fn write_placement(dir: &Path, out: &Path, board: Option<&BoardDef>, name: &str, mcu_name: &str) {
    let mcu = mcu_table(dir, mcu_name);
    let tasks = placement::TaskManifest::parse(
        &fs::read_to_string(dir.join("tasks.toml")).expect("tasks.toml"),
    )
    .unwrap_or_else(|e| panic!("tasks.toml: {e}"));
    let mut report = oxi_board::lint::Report::default();
    let Some(plan) = placement::lint(board, &mcu, &tasks, &mut report) else {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!("task placement rejected ({name}):\n{}", all.join("\n"));
    };
    let core_id = match env::var("OXI_CORE") {
        Ok(c) if !c.is_empty() => c,
        _ => plan.control.clone(),
    };
    let Some(core) = plan.cores.iter().find(|c| c.id == core_id) else {
        panic!("OXI_CORE={core_id}: mcu/{mcu_name}.toml has no such core");
    };
    let target = env::var("TARGET").expect("TARGET");
    let triple = mcu
        .core
        .iter()
        .find(|c| c.id == core.id)
        .map(|c| c.target.as_str());
    assert!(
        triple == Some(target.as_str()),
        "core {}: mcu/{mcu_name}.toml builds it for {triple:?}, this build is for {target}",
        core.id
    );
    assert!(
        plan.cores
            .iter()
            .filter(|c| c.image == core.image && !(c.io.is_empty() && c.thread.is_empty()))
            .all(|c| c.id == core.id),
        "image {} has tasks on more than one core: multi-core executors are a later stage (ADR-0031 P3)",
        core.image
    );
    assert!(
        !core.io.is_empty(),
        "core {}: no I/O task placed; the firmware needs its I/O executor",
        core.id
    );
    let id = &core.id;
    let swi = &core.swi[0];
    let source = if board.is_some_and(|b| b.placement.is_some()) {
        format!("the [placement] of {name}")
    } else {
        format!("the [placement_default] of mcu/{mcu_name}.toml")
    };

    let mut p = String::new();
    let _ = writeln!(
        p,
        "// Generated by build.rs from tasks.toml and {source}, core {id}. Do not edit."
    );
    let _ = writeln!(p);
    let _ = writeln!(
        p,
        "/// The I/O executor's software interrupt (`swi` of core {id} in the MCU file)."
    );
    let _ = writeln!(p, "const IO_SWI: pac::Interrupt = pac::Interrupt::{swi};");
    lists(&mut p, "io", &core.io);
    lists(&mut p, "thread", &core.thread);
    // The neural-network executor (ADR-0054 section 8): only in an image
    // that places a task on it (an NN-capable one), on the next `swi`.
    let nn_swi = (!core.nn.is_empty()).then(|| {
        core.swi.get(1).unwrap_or_else(|| {
            panic!("core {id}: an NN task is placed but the MCU file lists no second swi")
        })
    });
    if let Some(nn_swi) = nn_swi {
        let _ = writeln!(p);
        let _ = writeln!(
            p,
            "/// The neural-network executor's software interrupt (the second `swi` of core {id})."
        );
        let _ = writeln!(
            p,
            "const NN_SWI: pac::Interrupt = pac::Interrupt::{nn_swi};"
        );
        spawns(&mut p, "nn", &core.nn);
    }
    fs::write(out.join("placement.rs"), p).expect("write placement.rs");

    let mut lines = vec![
        format!("// Generated by build.rs (core {id}, software interrupt {swi}). Do not edit."),
        String::new(),
        format!("/// Executor for every I/O task of core {id} (see `main`)."),
        "static IO_EXECUTOR: embassy_executor::InterruptExecutor =".into(),
        "    embassy_executor::InterruptExecutor::new();".into(),
        String::new(),
        "#[interrupt]".into(),
        format!("fn {swi}() {{"),
        "    // SAFETY: the executor's own interrupt, started once in `main`.".into(),
        "    unsafe { IO_EXECUTOR.on_interrupt() }".into(),
        "}".into(),
    ];
    if let Some(nn_swi) = nn_swi {
        lines.extend([
            String::new(),
            format!("/// Executor for the neural-network task of core {id} (see `main`)."),
            "static NN_EXECUTOR: embassy_executor::InterruptExecutor =".into(),
            "    embassy_executor::InterruptExecutor::new();".into(),
            String::new(),
            "#[interrupt]".into(),
            format!("fn {nn_swi}() {{"),
            "    // SAFETY: the executor's own interrupt, started once in `main`.".into(),
            "    unsafe { NN_EXECUTOR.on_interrupt() }".into(),
            "}".into(),
        ]);
    }
    fs::write(out.join("executors.rs"), lines.join("\n") + "\n").expect("write executors.rs");

    let image = core.image;
    shm_cfgs(&plan, image, name);
    let body = placement::topics_rs_with(&plan, image, Some(REMOTE))
        .unwrap_or_else(|e| panic!("topic types ({name}): {e}"));
    fs::write(
        out.join("topics.rs"),
        format!(
            "// Generated by build.rs from tasks.toml and {source}, image {image}. Do not edit.\n{body}"
        ),
    )
    .expect("write topics.rs");
}

/// The type that holds a topic crossing images (`src/remote.rs`): the
/// attached view once the region is checked, a detached one before.
const REMOTE: &str = "crate::remote::Remote";

/// The cfgs of the topics that cross images (ADR-0031 P8b): `oxi_shm`
/// when this image has one, and `oxi_shm_topic = "<name>"` per topic, so
/// the code that attaches them and the control step's core-time word
/// exist only in such an image; every other board's code is unchanged.
/// Such an image needs the feature `shm` (the plain message types).
fn shm_cfgs(plan: &placement::Resolved, image: u8, name: &str) {
    let names: Vec<String> = plan
        .topics
        .iter()
        .map(|t| format!("\"{}\"", t.name))
        .collect();
    println!("cargo::rustc-check-cfg=cfg(oxi_shm)");
    // Set by the second image's build (crates/firmware-m4): its clock is
    // the control core's time in the shared region (`src/hal_words.rs`).
    println!("cargo::rustc-check-cfg=cfg(oxi_core_time_shared)");
    println!(
        "cargo::rustc-check-cfg=cfg(oxi_shm_topic, values({}))",
        names.join(", ")
    );
    let crossing: Vec<&placement::TopicPlan> = plan
        .topics
        .iter()
        .filter(|t| t.lane == placement::TopicLane::Shm && t.images.contains(&image))
        .collect();
    if crossing.is_empty() {
        return;
    }
    assert!(
        env::var_os("CARGO_FEATURE_SHM").is_some(),
        "{name}: topics cross images, but this build lacks the feature shm (the MCU's mcu-* feature enables it)"
    );
    println!("cargo::rustc-cfg=oxi_shm");
    for t in crossing {
        println!("cargo::rustc-cfg=oxi_shm_topic=\"{}\"", t.name);
    }
}

/// `<kind>_spawns!(start)` alone, for an executor without a root (the NN
/// executor: an interrupt executor is started from `main`, which awaits
/// nothing there).
fn spawns(p: &mut String, kind: &str, slot: &Slot) {
    assert!(
        slot.root.is_none() && slot.started.is_empty(),
        "the {kind} executor takes spawned tasks only (no root, no started_by)"
    );
    let _ = writeln!(p);
    let _ = writeln!(p, "/// The {kind} executor's spawns, in tasks.toml order.");
    let _ = writeln!(p, "macro_rules! {kind}_spawns {{");
    let _ = writeln!(p, "    ($start:ident) => {{");
    for t in &slot.spawns {
        let _ = writeln!(p, "        $start!({t});");
    }
    let _ = writeln!(p, "    }};");
    let _ = writeln!(p, "}}");
}

/// `<kind>_spawns!(start)`: one `start!(task);` per spawned task, in
/// manifest order; `<kind>_root!(start)`: the root's start expression, or
/// a future that never ends when the executor has none.
fn lists(p: &mut String, kind: &str, slot: &Slot) {
    let started: Vec<String> = slot
        .started
        .iter()
        .map(|(t, by)| format!("{t} (by {by})"))
        .collect();
    let _ = writeln!(p);
    let _ = writeln!(
        p,
        "/// The {kind} executor's spawns, in tasks.toml order. Started by other"
    );
    let _ = writeln!(p, "/// tasks' start code: [{}].", started.join(", "));
    let _ = writeln!(p, "macro_rules! {kind}_spawns {{");
    let _ = writeln!(p, "    ($start:ident) => {{");
    for t in &slot.spawns {
        let _ = writeln!(p, "        $start!({t});");
    }
    let _ = writeln!(p, "    }};");
    let _ = writeln!(p, "}}");
    let root = slot.root.as_ref().map_or_else(
        || "loop { ::core::future::pending::<()>().await }".to_string(),
        |r| format!("$start!({r})"),
    );
    let _ = writeln!(p);
    let _ = writeln!(
        p,
        "/// The {kind} executor's root, awaited after its spawns."
    );
    let _ = writeln!(p, "macro_rules! {kind}_root {{");
    let _ = writeln!(p, "    ($start:ident) => {{");
    let _ = writeln!(p, "        {root}");
    let _ = writeln!(p, "    }};");
    let _ = writeln!(p, "}}");
}

/// Lints the board file and returns it.
fn board_def(dir: &Path, path: &Path, firmware_mcu: &str) -> BoardDef {
    let path = if path.is_absolute() {
        path.to_path_buf()
    } else {
        dir.join(path)
    };
    let text =
        fs::read_to_string(&path).unwrap_or_else(|e| panic!("OXI_BOARD {}: {e}", path.display()));
    let board = oxi_board::board::parse(&text)
        .unwrap_or_else(|e| panic!("OXI_BOARD {}: {e}", path.display()));
    assert!(
        board.board.mcu == firmware_mcu,
        "OXI_BOARD {}: board.mcu is {}, this firmware is built for {firmware_mcu} \
         (--no-default-features --features mcu-{} selects that MCU)",
        path.display(),
        board.board.mcu,
        board.board.mcu
    );
    let root = dir.join("../..");
    let mcu_path = root.join(format!("mcu/{}.toml", board.board.mcu));
    let manifest_path = root.join("crates/drivers/manifest.toml");
    println!("cargo:rerun-if-changed={}", mcu_path.display());
    let mcu = oxi_board::mcu::load(&mcu_path).unwrap_or_else(|e| panic!("{e}"));
    let drivers = oxi_board::drivers::DriverCatalog::parse(
        &fs::read_to_string(&manifest_path).expect("driver manifest"),
    )
    .expect("driver manifest");
    let report = oxi_board::lint::lint(&board, &mcu, &drivers);
    if report.has_errors() {
        let all: Vec<String> = report.diagnostics.iter().map(ToString::to_string).collect();
        panic!(
            "OXI_BOARD {}: rejected by boardlint:\n{}",
            path.display(),
            all.join("\n")
        );
    }
    board
}
