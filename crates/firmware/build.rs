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
//! `OUT_DIR/layout.rs` gives the STM32 target (`src/targets/stm32/mod.rs`) the vector table's address, the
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

#[path = "build/memory.rs"]
mod memory;
#[path = "build/placement.rs"]
mod task_placement;
#[path = "build/version.rs"]
mod version;

use oxi_board::board::BoardDef;

use memory::{
    PRE_LAYOUT_BOARD_IMAGE, flash_region, generated_memory_x, param_slots, region,
    with_cpu_statics, with_shared,
};
use task_placement::write_placement;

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
    version::write_version(&dir, &out, "src");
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
             pub const STARTER: crate::boot::Starter = crate::boot::Starter::{starter};\n\
             /// The request word that keeps the bootloader on USB.\n\
             pub const STAY_WORD: u32 = {stay:#x};\n\
             /// The board image's address (also `__oxi_board_image`).\n\
             pub const BOARD_IMAGE: usize = {image:#x};\n{store}"
        ),
    )
    .expect("write layout.rs");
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
    // The family as a cfg for the few lines that differ by
    // family (clock setup, timer clock enable); never a board or chip name.
    println!("cargo::rustc-check-cfg=cfg(oxi_family, values(\"stm32f4\", \"stm32h7\", \"k3\"))");
    println!("cargo::rustc-cfg=oxi_family=\"{family}\"");
    // An MCU with two cores (the table's `[[core]]` entries): its chip
    // feature is a per-core one (`-cm7`), whose HAL starts with
    // `init_primary` and whose power block has the SMPS (ADR-0033 BC8).
    println!("cargo::rustc-check-cfg=cfg(oxi_dual_core)");
    if table.core.len() > 1 {
        println!("cargo::rustc-cfg=oxi_dual_core");
    }
    // Bidirectional DShot capture (ADR-0025): only an MCU whose table
    // names a DMA that reaches the GPIO ports (`gpio_dma`); the platform
    // layer's build.rs reads the same key, and without it the capture
    // module and the reply path are not built (DL476).
    println!("cargo::rustc-check-cfg=cfg(oxi_dshot_capture)");
    if !table.mcu.gpio_dma.is_empty() {
        println!("cargo::rustc-cfg=oxi_dshot_capture");
    }
    // The stack's high-water mark (DL-new): cortex-m-rt, this crate's start
    // on every MCU it builds for, paints the stack at reset (its feature
    // `paint-stack`); the K3's start does not, so its build leaves it out.
    println!("cargo::rustc-check-cfg=cfg(oxi_stack_paint)");
    println!("cargo::rustc-cfg=oxi_stack_paint");
    name.to_string()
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
