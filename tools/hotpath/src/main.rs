// SPDX-License-Identifier: BSD-3-Clause
//! Control-step machine-code gate (ADR-0026).
//!
//! ```text
//! hotpath --elf <firmware ELF> --baseline <file> [--write] [--list]
//!         [--root TIM6_DAC] [--objdump <llvm-objdump>]
//!         [--fn-pct 2] [--fn-abs 8] [--total-pct 1]
//! ```
//!
//! Exit code 0: within the baseline; 1: the step's code grew or gained a
//! call; 2: the tool could not run (no ELF, no objdump, bad baseline).
//! `--write` rewrites the baseline from the ELF (commit it with the reason).

use std::path::PathBuf;
use std::process::{Command, ExitCode};

use hotpath::{Program, Summary, Tolerance, compare};

const HEADER: &str = "hotpath baseline (ADR-0026): machine code reachable from the control
interrupt in one board's release firmware (the file's name), by
normalised name.
Do not edit by hand. Accept a deliberate change with
    HOTPATH_WRITE=1 bash tools/ci/gates.sh hotpath
and give the reason (what grew, what it costs per step) in the PR.";

struct Args {
    elf: PathBuf,
    baseline: PathBuf,
    write: bool,
    list: bool,
    root: Option<String>,
    objdump: Option<PathBuf>,
    tol: Tolerance,
}

fn parse_args() -> Result<Args, String> {
    let mut a = Args {
        elf: PathBuf::new(),
        baseline: PathBuf::new(),
        write: false,
        list: false,
        root: None,
        objdump: None,
        tol: Tolerance::default(),
    };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut value = || it.next().ok_or_else(|| format!("{arg} needs a value"));
        let num = |v: String| v.parse::<u32>().map_err(|_| format!("bad number {v:?}"));
        match arg.as_str() {
            "--elf" => a.elf = value()?.into(),
            "--baseline" => a.baseline = value()?.into(),
            "--write" => a.write = true,
            "--list" => a.list = true,
            "--root" => a.root = Some(value()?),
            "--objdump" => a.objdump = Some(value()?.into()),
            "--fn-pct" => a.tol.fn_pct = num(value()?)?,
            "--fn-abs" => a.tol.fn_abs = num(value()?)?,
            "--total-pct" => a.tol.total_pct = num(value()?)?,
            _ => return Err(format!("unknown argument {arg:?}")),
        }
    }
    if a.elf.as_os_str().is_empty() || a.baseline.as_os_str().is_empty() {
        return Err("usage: hotpath --elf <ELF> --baseline <file> [--write] [--list]".into());
    }
    Ok(a)
}

/// The toolchain's own `llvm-objdump` (component `llvm-tools`).
fn find_objdump() -> Result<PathBuf, String> {
    let out = |args: &[&str]| -> Result<String, String> {
        let o = Command::new("rustc")
            .args(args)
            .output()
            .map_err(|e| format!("rustc: {e}"))?;
        Ok(String::from_utf8_lossy(&o.stdout).trim().to_string())
    };
    let sysroot = out(&["--print", "sysroot"])?;
    let vv = out(&["-vV"])?;
    let host = vv
        .lines()
        .find_map(|l| l.strip_prefix("host: "))
        .ok_or("rustc -vV: no host line")?;
    let bin = PathBuf::from(sysroot)
        .join("lib/rustlib")
        .join(host)
        .join("bin");
    for name in ["llvm-objdump", "llvm-objdump.exe"] {
        let p = bin.join(name);
        if p.is_file() {
            return Ok(p);
        }
    }
    Err(format!(
        "llvm-objdump not found in {} (rustup component add llvm-tools)",
        bin.display()
    ))
}

fn run() -> Result<bool, String> {
    let a = parse_args()?;
    let base = if a.baseline.is_file() {
        let text = std::fs::read_to_string(&a.baseline)
            .map_err(|e| format!("{}: {e}", a.baseline.display()))?;
        Some(Summary::parse(&text).map_err(|e| format!("{}: {e}", a.baseline.display()))?)
    } else {
        None
    };
    let root = a
        .root
        .clone()
        .or_else(|| base.as_ref().map(|b| b.root.clone()))
        .unwrap_or_else(|| "TIM6_DAC".to_string());
    let objdump = match a.objdump {
        Some(p) => p,
        None => find_objdump()?,
    };
    let out = Command::new(&objdump)
        .args(["-d", "-C"])
        .arg(&a.elf)
        .output()
        .map_err(|e| format!("{}: {e}", objdump.display()))?;
    if !out.status.success() {
        return Err(format!(
            "llvm-objdump failed on {}: {}",
            a.elf.display(),
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    let program = Program::parse(&String::from_utf8_lossy(&out.stdout));
    let cur = program
        .reachable(&root)
        .ok_or_else(|| format!("no function {root} in {}", a.elf.display()))?;
    let (ci, cb) = cur.total();
    if a.list {
        println!("{:>6} {:>6} {:>4}  function", "insns", "bytes", "ind");
        let mut rows: Vec<_> = cur.funcs.iter().collect();
        rows.sort_by_key(|(_, r)| std::cmp::Reverse(r.insns));
        for (name, r) in rows {
            println!("{:>6} {:>6} {:>4}  {name}", r.insns, r.bytes, r.indirect);
        }
        println!("cold callees (not followed): {}", cur.cold.len());
    }
    let calls: u32 = cur.calls.values().sum();
    println!(
        "hotpath: {root} reaches {} functions, {ci} instructions, {cb} bytes, {calls} call sites",
        cur.funcs.len()
    );
    if a.write {
        std::fs::write(&a.baseline, cur.render(HEADER))
            .map_err(|e| format!("{}: {e}", a.baseline.display()))?;
        println!("baseline written: {}", a.baseline.display());
        return Ok(true);
    }
    let Some(base) = base else {
        return Err(format!(
            "no baseline {} (write one with --write)",
            a.baseline.display()
        ));
    };
    let (bi, bb) = base.total();
    let bcalls: u32 = base.calls.values().sum();
    println!(
        "baseline: {} functions, {bi} instructions, {bb} bytes, {bcalls} call sites",
        base.funcs.len()
    );
    let r = compare(&base, &cur, a.tol);
    for l in &r.failures {
        println!("  {l}");
    }
    for l in &r.notes {
        println!("  note: {l}");
    }
    if r.failures.is_empty() {
        if !r.notes.is_empty() {
            println!(
                "within the baseline; it can be tightened with HOTPATH_WRITE=1 bash tools/ci/gates.sh hotpath"
            );
        }
        Ok(true)
    } else {
        println!(
            "the control step's machine code changed (tolerance: {}% or {} insns per function, {}% in total).",
            a.tol.fn_pct, a.tol.fn_abs, a.tol.total_pct
        );
        println!(
            "If deliberate: HOTPATH_WRITE=1 bash tools/ci/gates.sh hotpath, commit the baseline, say why in the PR."
        );
        Ok(false)
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("hotpath: {e}");
            ExitCode::from(2)
        }
    }
}
