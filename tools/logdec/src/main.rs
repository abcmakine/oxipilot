// SPDX-License-Identifier: BSD-3-Clause
//! Flight-log decoder command line.
//!
//! ```text
//! logdec FILE [--out DIR]                 CSV per record kind (default DIR: FILE_csv)
//! logdec FILE --summary                   header, LOG_MODE, duration, counts, gaps
//! logdec FILE --gyro-spectrum [--from S] [--to S] [--min-hz F]
//! logdec FILE --steps                     step response per axis
//! logdec FILE --vibration [--min-hz F]    gyro and accel spectra, bands, GYRO_LPF_HZ advice
//! logdec FILE --oscillation               sustained narrow-band body-rate oscillation
//! logdec FILE --motors                    per-motor mean, spread, limits, axis shares
//! logdec FILE --analyse                   the four above
//! ```
//!
//! The analyses use the armed part of the log unless `--from`/`--to`
//! (seconds since the first step) are given. They only print, unless
//! `--out` is given as well: then the record CSVs and the analyses' CSVs
//! (`steps.csv`, `step_traces.csv`, `spectrum.csv`, `oscillation.csv`,
//! `motors.csv`) go into DIR. Exit code: 0 done, 2 bad arguments,
//! unreadable file, no frame in it, or part of it refused (a header of
//! another schema, or records with no header before them: those are never
//! read with this build's schema).

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use logdec::analysis;

const USAGE: &str = "usage: logdec FILE [--out DIR] [--summary] [--gyro-spectrum] [--steps] [--vibration] [--oscillation] [--motors] [--analyse] [--from S] [--to S] [--min-hz F]";

#[allow(clippy::struct_excessive_bools, reason = "one flag per report")]
struct Args {
    path: PathBuf,
    out: Option<PathBuf>,
    summary: bool,
    spectrum: bool,
    steps: bool,
    vibration: bool,
    oscillation: bool,
    motors: bool,
    from: Option<f64>,
    to: Option<f64>,
    min_hz: f64,
}

impl Args {
    const fn prints(&self) -> bool {
        self.summary
            || self.spectrum
            || self.steps
            || self.vibration
            || self.oscillation
            || self.motors
    }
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
        steps: false,
        vibration: false,
        oscillation: false,
        motors: false,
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
            "--steps" => a.steps = true,
            "--vibration" => a.vibration = true,
            "--oscillation" => a.oscillation = true,
            "--motors" => a.motors = true,
            "--analyse" | "--analyze" => {
                a.steps = true;
                a.vibration = true;
                a.oscillation = true;
                a.motors = true;
            }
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

fn save(dir: Option<&Path>, name: &str, text: &str) -> Result<(), String> {
    let Some(dir) = dir else { return Ok(()) };
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let p = dir.join(name);
    std::fs::write(&p, text).map_err(|e| format!("{}: {e}", p.display()))?;
    println!("{}", p.display());
    Ok(())
}

fn analyses(a: &Args, d: &logdec::Decoded) -> Result<(), String> {
    let w = analysis::window(d, a.from, a.to);
    let dir = a.out.as_deref();
    if a.steps {
        let r = analysis::steps::analyse(d, &w, analysis::steps::Settings::default());
        print!("{}", analysis::steps::report(&r));
        save(dir, "steps.csv", &analysis::steps::csv(&r))?;
        save(dir, "step_traces.csv", &analysis::steps::traces_csv(&r))?;
    }
    if a.vibration {
        match analysis::vibration::analyse(d, &w, a.min_hz) {
            Some(v) => {
                print!("{}", analysis::vibration::report(&v));
                save(dir, "spectrum.csv", &analysis::vibration::csv(&v))?;
            }
            None => println!("vibration     : too few IMU samples in {}", w.describe()),
        }
    }
    if a.oscillation {
        match analysis::oscillation::detect(d, &w, analysis::oscillation::Settings::default()) {
            Some(o) => {
                print!("{}", analysis::oscillation::report(&o));
                save(dir, "oscillation.csv", &analysis::oscillation::csv(&o))?;
            }
            None => println!("oscillation   : too few gyro samples in {}", w.describe()),
        }
    }
    if a.motors {
        match analysis::motors::analyse(d, &w) {
            Some(m) => {
                print!("{}", analysis::motors::report(&m));
                save(dir, "motors.csv", &analysis::motors::csv(&m))?;
            }
            None => println!("motors        : no armed output sample in {}", w.describe()),
        }
    }
    Ok(())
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
    if c.headers + c.step_frames + c.blocks + c.outputs + c.notes + c.unknown + c.refused_frames
        == 0
    {
        eprintln!("{}: no log frame found", a.path.display());
        return ExitCode::from(2);
    }
    if a.summary {
        print!("{}", logdec::summary(&d));
    }
    // A refused part is never read with this build's schema, on any path:
    // the summary names the log's schema, the rest works on what was
    // accepted (nothing, for a log of another schema) and the exit code
    // says the file was not read whole.
    let refusal = d.refusal();
    if let Some(why) = &refusal {
        eprintln!("{}: {why}", a.path.display());
        if d.headers.is_empty() {
            return ExitCode::from(2);
        }
    }
    if a.spectrum {
        match logdec::spectrum::gyro_spectrum(&d.imu, d.t0(), a.from, a.to, a.min_hz) {
            Some(s) => print!("{}", logdec::spectrum::report(&s, d.log_mode())),
            None => println!("gyro spectrum : fewer than 16 IMU samples in the window"),
        }
    }
    if let Err(e) = analyses(&a, &d) {
        eprintln!("{e}");
        return ExitCode::from(2);
    }
    if a.out.is_some() || !a.prints() {
        let dir = a.out.clone().unwrap_or_else(|| {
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
    if refusal.is_some() {
        return ExitCode::from(2);
    }
    ExitCode::SUCCESS
}
