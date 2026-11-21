// SPDX-License-Identifier: Apache-2.0
//! Stick bridge (ADR-0038): a radio plugged in as a USB game controller
//! becomes the vehicle's sticks.
//!
//! Stage SB1: the monitor and the mapping window. Neither opens a link or
//! sends anything; they show what the controller reports and write the
//! radio's mapping file.

mod app;
mod input;
mod mapping;
mod monitor;
mod wizard;

use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str = "stick-bridge [map] [--out FILE]
    Open a window that asks for each stick and switch in turn and writes
    the radio's mapping file (default: stick-map.toml in the current
    folder). Sends nothing to any vehicle.
stick-bridge monitor [--seconds N]
    List the game controllers and print every axis and button as it
    changes (raw values, no dead band). Sends nothing to any vehicle.
    Stops after N seconds (default: runs until Ctrl+C).";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut it = args.iter().map(String::as_str);
    let result = match it.next() {
        Some("monitor") => match (it.next(), it.next(), it.next()) {
            (None, ..) => monitor::run(None),
            (Some("--seconds"), Some(n), None) => match n.parse::<u64>() {
                Ok(n) => monitor::run(Some(n)),
                Err(_) => return usage(),
            },
            _ => return usage(),
        },
        Some("map") | None => {
            let out = match (it.next(), it.next(), it.next()) {
                (None, ..) => PathBuf::from("stick-map.toml"),
                (Some("--out"), Some(v), None) => PathBuf::from(v),
                _ => return usage(),
            };
            app::run(out)
        }
        _ => return usage(),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("stick-bridge: {e}");
            ExitCode::FAILURE
        }
    }
}

fn usage() -> ExitCode {
    eprintln!("{USAGE}");
    ExitCode::from(2)
}
