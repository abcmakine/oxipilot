// SPDX-License-Identifier: BSD-3-Clause
//! Size check of one image against limits read from the files (ADR-0049).
//!
//! ```text
//! sizecheck --elf E --memory-x M [--label L]
//! sizecheck --elf E --mcu T --region R [--memory-x M] [--label L]
//! ```
//!
//! The flash limit is the `memory.x`'s FLASH region, or, with `--mcu` and
//! `--region`, that region of the MCU table's `[boot_layout]` (`oxiboot`,
//! `slot_a`). The RAM limit is the `memory.x`'s RAM region; without a
//! `memory.x` the RAM is printed and not checked (the image's own linker
//! script places it and refuses what does not fit).
//!
//! `--stack` (needs a `memory.x`) also prints the room the stack has after
//! the static data and fails when it is under `STACK_MIN_B`.
//!
//! Exit status: 0 fits, 1 over a limit, 2 a usage or input error.

use std::path::PathBuf;
use std::process::ExitCode;

use sizecheck::{STACK_MIN_B, cpu_only_length, region_length, sections, stack_room, usage};

const USAGE: &str = "usage: sizecheck --elf E (--memory-x M | --mcu T --region R [--memory-x M]) [--label L] [--stack]";

fn fail(msg: &str) -> ExitCode {
    eprintln!("sizecheck: {msg}");
    ExitCode::from(2)
}

fn main() -> ExitCode {
    let (mut elf, mut memx, mut mcu, mut region, mut label) = (None, None, None, None, None);
    let mut stack = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--stack" {
            stack = true;
            continue;
        }
        let slot = match a.as_str() {
            "--elf" => &mut elf,
            "--memory-x" => &mut memx,
            "--mcu" => &mut mcu,
            "--region" => &mut region,
            "--label" => &mut label,
            "-h" | "--help" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            _ => return fail(&format!("unknown argument {a}\n{USAGE}")),
        };
        match args.next() {
            Some(v) => *slot = Some(v),
            None => return fail(&format!("{a} needs a value")),
        }
    }
    let Some(elf) = elf.map(PathBuf::from) else {
        return fail(USAGE);
    };
    if mcu.is_some() != region.is_some() {
        return fail("--mcu and --region go together");
    }
    if memx.is_none() && mcu.is_none() {
        return fail(USAGE);
    }
    let label = label.unwrap_or_else(|| elf.display().to_string());

    let used = match std::fs::read(&elf) {
        Ok(b) => match sections(&b) {
            Ok(s) => usage(&s),
            Err(e) => return fail(&format!("{}: {e}", elf.display())),
        },
        Err(e) => return fail(&format!("{}: {e}", elf.display())),
    };

    let memory_x = match &memx {
        Some(m) => match std::fs::read_to_string(m) {
            Ok(t) => Some(t),
            Err(e) => return fail(&format!("{m}: {e}")),
        },
        None => None,
    };
    let flash_max = match (&mcu, &region, &memory_x) {
        (Some(t), Some(r), _) => match layout_region(t, r) {
            Ok(n) => n,
            Err(e) => return fail(&e),
        },
        (_, _, Some(m)) => match region_length(m, "FLASH") {
            Some(n) => n,
            None => return fail("the memory.x has no FLASH region"),
        },
        _ => return fail(USAGE),
    };
    let ram_max = match &memory_x {
        Some(m) => match region_length(m, "RAM") {
            Some(n) => Some(n),
            None => return fail("the memory.x has no RAM region"),
        },
        None => None,
    };

    let mut over = false;
    let mut stack_text = String::new();
    if stack {
        let Some(m) = &memory_x else {
            return fail("--stack needs a --memory-x");
        };
        let Some(room) = stack_room(m, used.ram) else {
            return fail("the memory.x has no stack region, or the static RAM does not fit it");
        };
        stack_text = format!("   stack {room} / min {STACK_MIN_B} B");
        if room < STACK_MIN_B {
            over = true;
            eprintln!("sizecheck: {label}: stack room under its minimum: {room} < {STACK_MIN_B}");
        }
    }
    let ram = match ram_max {
        Some(max) => {
            over |= used.ram > max;
            format!("ram {} / {max} B", used.ram)
        }
        None => format!("ram {} B (placed by its linker script)", used.ram),
    };
    // The CPU-only region's fill (the linker refuses an overflow).
    let cpu_text = match memory_x.as_deref().and_then(cpu_only_length) {
        Some(len) if used.cpu_only > 0 => format!("   cpu-only {} / {len} B", used.cpu_only),
        _ => String::new(),
    };
    over |= used.flash > flash_max;
    println!(
        "{label}: flash {} / {flash_max} B ({} B free)   {ram}{stack_text}{cpu_text}",
        used.flash,
        i128::from(flash_max) - i128::from(used.flash)
    );
    if used.flash > flash_max {
        eprintln!(
            "sizecheck: {label}: flash over its region: {} > {flash_max}",
            used.flash
        );
    }
    if let Some(max) = ram_max.filter(|&m| used.ram > m) {
        eprintln!(
            "sizecheck: {label}: RAM over its region: {} > {max}",
            used.ram
        );
    }
    if over {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

/// The byte length of a `[boot_layout]` region of an MCU table.
fn layout_region(table: &str, region: &str) -> Result<u64, String> {
    let def = oxi_board::mcu::load(std::path::Path::new(table))?;
    let layout = oxi_board::layout::resolve(&def)
        .map_err(|e| format!("{table}: {}", e.join("; ")))?
        .ok_or_else(|| format!("{table} has no [boot_layout]"))?;
    layout
        .regions()
        .find(|r| r.name == region)
        .map(|r| u64::from(r.length))
        .ok_or_else(|| format!("{table}: no [boot_layout] region {region}"))
}
