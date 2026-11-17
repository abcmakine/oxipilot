// SPDX-License-Identifier: GPL-3.0-or-later
//! Flight-log decoder command line.
//!
//! ```text
//! logdec FILE [--out DIR]                 CSV per record kind (default DIR: FILE_csv)
//! logdec FILE --summary                   header, LOG_MODE, duration, counts, gaps
//! logdec FILE --gyro-spectrum [--from S] [--to S] [--min-hz F]
//! ```
//!
//! `--summary` and `--gyro-spectrum` only print, unless `--out` is given
//! as well. Exit code: 0 done, 2 bad arguments, unreadable file or no
//! frame in it.

use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str =
    "usage: logdec FILE [--out DIR] [--summary] [--gyro-spectrum [--from S] [--to S] [--min-hz F]]";

struct Args {
    path: PathBuf,
    out: Option<PathBuf>,
    summary: bool,
    spectrum: bool,
    from: Option<f64>,
    to: Option<f64>,
    min_hz: f64,
}

fn number(v: Option<String>, flag: &str) -> Result<f64, String> {
    v.and_then(|s| s.parse::<f64>().ok())
        .filter(|x| x.is_finite())
        .ok_or_else(|| format!("{flag}: expected a number"))
}

fn args() -> Result<Args, String> {
    let mut path = None;
    let mut a = Args {
        path: PathBuf::new(),
        out: None,
        summary: false,
        spectrum: false,
        from: None,
        to: None,
        min_hz: 3.0,
    };
    let mut it = std::env::args().skip(1);
    while let Some(s) = it.next() {
        match s.as_str() {
            "--out" => a.out = Some(it.next().ok_or("--out: expected a directory")?.into()),
            "--summary" => a.summary = true,
            "--gyro-spectrum" => a.spectrum = true,
            "--from" => a.from = Some(number(it.next(), "--from")?),
            "--to" => a.to = Some(number(it.next(), "--to")?),
            "--min-hz" => a.min_hz = number(it.next(), "--min-hz")?,
            "-h" | "--help" => return Err(String::new()),
            _ if path.is_none() && !s.starts_with("--") => path = Some(PathBuf::from(s)),
            _ => return Err(format!("unexpected argument: {s}")),
        }
    }
    a.path = path.ok_or("no log file given")?;
    Ok(a)
}

fn main() -> ExitCode {
    let a = match args() {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("logdec: {e}");
            }
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let bytes = match std::fs::read(&a.path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("{}: {e}", a.path.display());
            return ExitCode::from(2);
        }
    };
    let d = logdec::decode(&bytes);
    let c = d.counts;
    if c.headers + c.step_frames + c.blocks + c.outputs + c.notes + c.unknown == 0 {
        eprintln!("{}: no log frame found", a.path.display());
        return ExitCode::from(2);
    }
    if a.summary {
        print!("{}", logdec::summary(&d));
    }
    if a.spectrum {
        match logdec::spectrum::gyro_spectrum(&d.imu, d.t0(), a.from, a.to, a.min_hz) {
            Some(s) => print!("{}", logdec::spectrum::report(&s, d.log_mode())),
            None => println!("gyro spectrum : fewer than 16 IMU samples in the window"),
        }
    }
    if a.out.is_some() || !(a.summary || a.spectrum) {
        let dir = a.out.unwrap_or_else(|| {
            let mut p = a.path.clone();
            let stem = p
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default();
            p.set_file_name(format!("{stem}_csv"));
            p
        });
        match logdec::write_csv(&d, &dir) {
            Ok(files) => {
                for f in files {
                    println!("{}", f.display());
                }
            }
            Err(e) => {
                eprintln!("{}: {e}", dir.display());
                return ExitCode::from(2);
            }
        }
    }
    ExitCode::SUCCESS
}
