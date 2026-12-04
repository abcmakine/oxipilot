// SPDX-License-Identifier: BSD-3-Clause
//! Replay command-line tool.
//!
//! ```text
//! replay FILE [--tol X]
//! ```
//!
//! Exit code: 0 identical, 1 mismatches, 2 the log cannot be judged:
//! unreadable, another schema, damaged, or not every step of one boot
//! (a logger note or a second header: the re-run stops there).

use std::process::ExitCode;

use replay::{DEFAULT_TOL, ReplayError, StopReason, replay};

const USAGE: &str = "usage: replay FILE [--tol X]";

fn main() -> ExitCode {
    let mut path = None;
    let mut tol = DEFAULT_TOL;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--tol" => match args.next().map(|v| v.parse::<f32>()) {
                Some(Ok(v)) if v >= 0.0 => tol = v,
                _ => {
                    eprintln!("--tol: expected a non-negative number\n{USAGE}");
                    return ExitCode::from(2);
                }
            },
            "-h" | "--help" => {
                eprintln!("{USAGE}");
                return ExitCode::from(2);
            }
            _ if path.is_none() => path = Some(a),
            _ => {
                eprintln!("extra argument: {a}\n{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    let Some(path) = path else {
        eprintln!("{USAGE}");
        return ExitCode::from(2);
    };
    let bytes = match std::fs::read(&path) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("{path}: {e}");
            return ExitCode::from(2);
        }
    };
    let r = match replay(&bytes, tol) {
        Ok(r) => r,
        Err(ReplayError::OtherSchema { log }) => {
            eprintln!(
                "{path}: the log is schema {log}, which this build (schema {}) does not read: refused, not misread (replay it with the build that wrote it)",
                oxi_log::SCHEMA_VERSION
            );
            return ExitCode::from(2);
        }
        Err(e) => {
            eprintln!("{path}: could not start replay: {e:?}");
            return ExitCode::from(2);
        }
    };

    println!(
        "header        : {} Hz, seed {}, {:?}",
        r.header.loop_rate_hz,
        r.header.rng_seed,
        r.header.vehicle.dof().domain
    );
    println!("steps         : {}", r.steps);
    println!("compared      : {} (tolerance {tol:e})", r.compared);
    println!("mismatches    : {}", r.mismatch_count);
    for m in &r.mismatches {
        println!(
            "  step {} (t = {} µs) {}: {}",
            m.step,
            m.t.as_micros(),
            m.field,
            m.detail
        );
    }
    if r.mismatch_count > r.mismatches.len() as u64 {
        println!("  ... (first {} shown)", r.mismatches.len());
    }
    let damaged = r.log_damaged();
    if damaged || r.unknown_frames > 0 || r.erased_bytes > 0 {
        println!(
            "log           : damaged {} B, erased {} B (unit ends, not damage), undecodable {}, orphan outputs {}, unknown kinds {}",
            r.damaged_bytes, r.erased_bytes, r.decode_errors, r.orphan_outputs, r.unknown_frames
        );
    }

    let unknown = r.unknown_params;
    if unknown.count > 0 {
        let names: Vec<&str> = unknown
            .first
            .iter()
            .flatten()
            .filter_map(|id| id.as_str())
            .collect();
        let more = if usize::from(unknown.count) > names.len() {
            ", ..."
        } else {
            ""
        };
        println!(
            "params        : not bit-exact: {} parameters of the log are not in this build ({}{more})",
            unknown.count,
            names.join(", ")
        );
    }

    if let Some(stop) = r.stopped {
        let why = match stop.why {
            StopReason::FramesDropped { count } => format!(
                "the logger dropped {count} frames before here; steps are missing, and mismatches just before this point may come from that"
            ),
            StopReason::InputsOff => {
                "inputs off: the flight ran out of room for inputs, only outputs follow".to_owned()
            }
            StopReason::UnknownNote { reason } => {
                format!("a logger note with unknown reason {reason}")
            }
            StopReason::SecondHeader => "a second header: another boot in the same file".to_owned(),
        };
        println!(
            "result        : incomplete: stopped after step {} ({why}); {} later records not replayed",
            stop.step, r.frames_not_replayed
        );
        return ExitCode::from(2);
    }
    if damaged {
        ExitCode::from(2)
    } else if r.compared == 0 {
        println!("result        : nothing compared (the log holds no step with its output)");
        ExitCode::from(2)
    } else if r.mismatch_count > 0 || unknown.count > 0 {
        ExitCode::from(1)
    } else {
        println!("result        : identical");
        ExitCode::SUCCESS
    }
}
