// SPDX-License-Identifier: GPL-3.0-or-later
//! Writes the replay log of a scripted SITL flight, and optionally what a
//! `LOG_MODE` 1 board would have logged of it, to try the analyses on:
//!
//! ```text
//! cargo run --release -p logdec --example sitl_flight -- steps target/steps.oxl [--normal target/steps-n.oxl]
//! cargo run --release -p logdec -- target/steps.oxl --analyse
//! ```
//!
//! Flights: `steps` (5-inch, AltHold, yaw/roll/pitch stick steps),
//! `hover` (5-inch, 8 s calm), `bench-cycle` (props-off bench with the
//! firmware of 2026-11-17: a yaw limit cycle), `bench-calm` (the same bench
//! at half of PX4's default rate gains, ADR-0030).

#[path = "../src/tests/flights.rs"]
#[allow(dead_code, reason = "the truth is for the tests")]
mod flights;

use std::process::ExitCode;

fn main() -> ExitCode {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (Some(which), Some(out)) = (a.first(), a.get(1)) else {
        eprintln!(
            "usage: sitl_flight steps|hover|bench-cycle|bench-calm OUT.oxl [--normal OUT.oxl]"
        );
        return ExitCode::from(2);
    };
    let f = match which.as_str() {
        "steps" => flights::steps(0.06),
        "hover" => flights::hover(),
        "bench-cycle" => flights::bench(true),
        "bench-calm" => flights::bench(false),
        _ => {
            eprintln!("unknown flight: {which}");
            return ExitCode::from(2);
        }
    };
    let mut files = vec![(out.clone(), f.log.clone())];
    if let (Some(flag), Some(n)) = (a.get(2), a.get(3))
        && flag == "--normal"
    {
        files.push((n.clone(), logdec::thin::thin_to_normal(&f.log)));
    }
    for (p, bytes) in files {
        if let Err(e) = std::fs::write(&p, &bytes) {
            eprintln!("{p}: {e}");
            return ExitCode::from(2);
        }
        println!("{p}: {} bytes", bytes.len());
    }
    ExitCode::SUCCESS
}
