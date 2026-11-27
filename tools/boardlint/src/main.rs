// SPDX-License-Identifier: BSD-3-Clause
//! Validates board definitions against the MCU capability table (ADR-0008, levels 1-2).
//!
//! ```text
//! boardlint [--mcu-dir DIR] [--drivers MANIFEST] [--tasks MANIFEST] [-v] BOARD.toml...
//! ```
//!
//! Each board's MCU table is read from `<DIR>/<board.mcu>.toml` (default
//! `mcu`); sensor types and UART functions are checked against the driver
//! manifest (default `crates/drivers/manifest.toml`), and the task
//! placement (the board's `[placement]` or the MCU's default, ADR-0031)
//! against the firmware's task manifest (default `crates/firmware/tasks.toml`).
//!
//! `--statics [PREFIX=]DIR` (repeatable) also checks the manifest's shared
//! state inventory (`[[shared]]`, ADR-0031 P5) against the `static` items
//! of the Rust sources under `DIR`: a static that is neither a topic nor
//! listed, or a listed static that is gone, fails the run. A file's module
//! is its path under `DIR` (`main.rs` is `main`), after `PREFIX::` when
//! given (`platform_embassy=crates/platform-embassy/src`).
//!
//! `--image-dir DIR` writes each passed board's image to `DIR/<uid>.oxb`
//! and its ground-station metadata (ADR-0048 AO1) to
//! `DIR/<uid>/general.json` and `DIR/<uid>/actuators.json`.
//!
//! A sensor's `rotation` is the chip's placement on its board only: with
//! it, the board flat as its maker intends it mounted reads level and
//! forward. How a user mounts the board in a vehicle is the user's
//! `BRD_ROT` and `BRD_*_OFF` (ADR-0045), never a board file's.
//!
//! Exit code: 0 all boards passed (warnings possible), 1 at least one board
//! was rejected or the inventory is incomplete, 2 usage error, unreadable
//! file or corrupt MCU table.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use oxi_board::drivers::DriverCatalog;
use oxi_board::lint::Severity;
use oxi_board::mcu::McuDef;
use oxi_board::placement::TaskManifest;
use oxi_board::{board, lint, mcu, placement};

const USAGE: &str = "usage: boardlint [--mcu-dir DIR] [--drivers MANIFEST] [--tasks MANIFEST] [--statics [PREFIX=]DIR]... [--image-dir DIR] [-v] BOARD.toml...";

/// The result for one board.
enum Outcome {
    Ok,
    Rejected,
    /// An error that is not the board's fault (MCU table missing/corrupt, file unreadable).
    Broken,
}

fn main() -> ExitCode {
    let mut mcu_dir = PathBuf::from("mcu");
    let mut manifest = PathBuf::from("crates/drivers/manifest.toml");
    let mut tasks_path = PathBuf::from("crates/firmware/tasks.toml");
    let mut image_dir: Option<PathBuf> = None;
    let mut verbose = false;
    let mut statics: Vec<(String, PathBuf)> = Vec::new();
    let mut files = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--mcu-dir" => match args.next() {
                Some(d) => mcu_dir = d.into(),
                None => return usage("--mcu-dir needs a directory"),
            },
            "--image-dir" => match args.next() {
                Some(d) => image_dir = Some(d.into()),
                None => return usage("--image-dir needs a directory"),
            },
            "--drivers" => match args.next() {
                Some(f) => manifest = f.into(),
                None => return usage("--drivers needs a manifest file"),
            },
            "--tasks" => match args.next() {
                Some(f) => tasks_path = f.into(),
                None => return usage("--tasks needs a manifest file"),
            },
            "--statics" => match args.next() {
                Some(d) => statics.push(match d.split_once('=') {
                    Some((prefix, dir)) => (prefix.to_string(), dir.into()),
                    None => (String::new(), d.into()),
                }),
                None => return usage("--statics needs a source directory"),
            },
            "-v" | "--verbose" => verbose = true,
            "-h" | "--help" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            s if s.starts_with('-') => return usage(&format!("unknown option: {s}")),
            _ => files.push(PathBuf::from(a)),
        }
    }
    if files.is_empty() {
        return usage("at least one board file is required");
    }

    let drivers = match std::fs::read_to_string(&manifest)
        .map_err(|e| e.to_string())
        .and_then(|t| DriverCatalog::parse(&t).map_err(|e| e.to_string()))
    {
        Ok(d) => d,
        Err(e) => {
            eprintln!("boardlint: driver manifest {}: {e}", manifest.display());
            return ExitCode::from(2);
        }
    };

    let tasks = match std::fs::read_to_string(&tasks_path)
        .map_err(|e| e.to_string())
        .and_then(|t| TaskManifest::parse(&t).map_err(|e| e.to_string()))
    {
        Ok(t) => t,
        Err(e) => {
            eprintln!("boardlint: task manifest {}: {e}", tasks_path.display());
            return ExitCode::from(2);
        }
    };

    let mut inventory_failed = false;
    if !statics.is_empty() {
        match inventory(&tasks, &statics) {
            Ok(ok) => inventory_failed = !ok,
            Err(e) => {
                eprintln!("boardlint: {e}");
                return ExitCode::from(2);
            }
        }
    }

    let mut mcus: BTreeMap<String, Result<McuDef, String>> = BTreeMap::new();
    let (mut rejected, mut broken) = (0, 0);
    for f in &files {
        match check(
            f,
            &mcu_dir,
            &drivers,
            &tasks,
            &mut mcus,
            verbose,
            image_dir.as_deref(),
        ) {
            Outcome::Ok => {}
            Outcome::Rejected => rejected += 1,
            Outcome::Broken => broken += 1,
        }
    }
    let ok = files.len() - rejected - broken;
    println!(
        "boardlint: {} boards, {ok} passed, {rejected} rejected, {broken} unreadable",
        files.len()
    );
    if broken > 0 {
        ExitCode::from(2)
    } else if rejected > 0 || inventory_failed {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

/// The shared-state inventory against the sources: true when complete.
fn inventory(tasks: &TaskManifest, dirs: &[(String, PathBuf)]) -> Result<bool, String> {
    let mut found = Vec::new();
    for (prefix, dir) in dirs {
        let mut files = Vec::new();
        rust_files(dir, &mut files).map_err(|e| format!("--statics {}: {e}", dir.display()))?;
        files.sort();
        for f in &files {
            let text = std::fs::read_to_string(f).map_err(|e| format!("{}: {e}", f.display()))?;
            let rel = f.strip_prefix(dir).unwrap_or(f);
            let mut parts: Vec<String> = rel
                .with_extension("")
                .components()
                .map(|c| c.as_os_str().to_string_lossy().into_owned())
                .collect();
            if parts.last().is_some_and(|p| p == "mod") {
                parts.pop();
            }
            if !prefix.is_empty() {
                parts.insert(0, prefix.clone());
            }
            found.extend(placement::scan_statics(
                &parts.join("::"),
                &f.display().to_string(),
                &text,
            ));
        }
    }
    let mut report = lint::Report::default();
    placement::check_inventory(tasks, &found, &mut report);
    for d in &report.diagnostics {
        eprintln!("{d}");
    }
    let topics = found.iter().filter(|f| f.is_topic()).count();
    let mut by_class = BTreeMap::new();
    for s in &tasks.shared {
        *by_class.entry(s.class()).or_insert(0usize) += s.statics.len();
    }
    let n = |c| by_class.get(&c).copied().unwrap_or(0);
    println!(
        "boardlint: shared-state inventory: {} statics: {topics} topics, {} single-core, {} shared within an image, {} single-core until reworked, {} constant{}",
        found.len(),
        n(placement::SharedClass::SingleCore),
        n(placement::SharedClass::OneImage),
        n(placement::SharedClass::NeedsWork),
        n(placement::SharedClass::Const),
        if report.has_errors() {
            " (INCOMPLETE)"
        } else {
            ""
        }
    );
    Ok(!report.has_errors())
}

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
    for e in std::fs::read_dir(dir)? {
        let p = e?.path();
        if p.is_dir() {
            rust_files(&p, out)?;
        } else if p.extension().is_some_and(|x| x == "rs") {
            out.push(p);
        }
    }
    Ok(())
}

fn usage(msg: &str) -> ExitCode {
    eprintln!("boardlint: {msg}\n{USAGE}");
    ExitCode::from(2)
}

fn check(
    path: &Path,
    mcu_dir: &Path,
    drivers: &DriverCatalog,
    tasks: &TaskManifest,
    mcus: &mut BTreeMap<String, Result<McuDef, String>>,
    verbose: bool,
    image_dir: Option<&Path>,
) -> Outcome {
    let p = path.display();
    let text = match std::fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("{p}: unreadable: {e}");
            return Outcome::Broken;
        }
    };
    let def = match board::parse(&text) {
        Ok(d) => d,
        Err(e) => {
            // A TOML/schema error is the board's fault: level 1.
            eprintln!("{p}: error[schema]: {}", e.to_string().trim_end());
            return Outcome::Rejected;
        }
    };
    let name = def.board.mcu.clone();
    let table = mcus
        .entry(name.clone())
        .or_insert_with(|| load_mcu(&mcu_dir.join(format!("{name}.toml"))));
    let table = match table {
        Ok(t) => t,
        Err(e) => {
            eprintln!("{p}: board.mcu = \"{name}\": {e}");
            return Outcome::Broken;
        }
    };

    let mut report = lint::lint(&def, table, drivers);
    let placed = placement::lint(Some(&def), table, tasks, &mut report);
    for d in &report.diagnostics {
        eprintln!("{p}: {d}");
    }
    if report.has_errors() {
        let n = report
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        eprintln!("{p}: REJECTED ({n} errors)");
        return Outcome::Rejected;
    }
    println!("{p}: passed ({})", def.board.uid);
    if let Some(dir) = image_dir {
        // Board image for the firmware (ADR-0008): written only for boards
        // that passed.
        let out = dir.join(format!("{}.oxb", def.board.uid));
        let written = oxi_board::image::build(&def, table, &report)
            .and_then(|img| std::fs::write(&out, img).map_err(|e| e.to_string()));
        match written {
            Ok(()) => println!("{p}: image {}", out.display()),
            Err(e) => {
                eprintln!("{p}: image not written: {e}");
                return Outcome::Broken;
            }
        }
        // The ground station's metadata of that image (ADR-0048 AO1), in
        // `<dir>/<uid>/`: the files the firmware built for this board
        // names by CRC (`COMPONENT_METADATA`).
        let meta_dir = dir.join(&def.board.uid);
        let written = oxi_board::metadata::for_board(&def, table, &report).and_then(|m| {
            std::fs::create_dir_all(&meta_dir).map_err(|e| e.to_string())?;
            for (name, body) in [
                (oxi_board::metadata::GENERAL_URI, &m.general),
                (oxi_board::metadata::ACTUATORS_URI, &m.actuators),
            ] {
                std::fs::write(meta_dir.join(name), body).map_err(|e| e.to_string())?;
            }
            Ok(m.general_crc)
        });
        match written {
            Ok(crc) => println!(
                "{p}: metadata {} (general CRC {crc:#010x})",
                meta_dir.display()
            ),
            Err(e) => {
                eprintln!("{p}: metadata not written: {e}");
                return Outcome::Broken;
            }
        }
    }
    if verbose {
        for (req, choice) in &report.assignment {
            println!("  {req} -> {choice}");
        }
        for c in placed.iter().flat_map(|p| &p.cores) {
            for (kind, slot) in [("io", &c.io), ("thread", &c.thread)] {
                if !slot.is_empty() {
                    println!(
                        "  {}.{kind}: spawn {:?}, root {:?}, started by others {:?}",
                        c.id, slot.spawns, slot.root, slot.started
                    );
                }
            }
        }
        if let Some(shm) = placed.as_ref().and_then(|p| p.shm.as_ref()) {
            println!(
                "  shared {}: {} of {} words, layout hash {:#018x}",
                shm.region.region,
                shm.words,
                shm.region_words(),
                shm.hash
            );
            for t in &shm.topics {
                println!("    {} at word {} ({} words)", t.name, t.offset, t.words());
            }
        }
    }
    Outcome::Ok
}

/// The MCU table with the family file it extends (schema S1).
fn load_mcu(path: &Path) -> Result<McuDef, String> {
    mcu::load(path)
}
