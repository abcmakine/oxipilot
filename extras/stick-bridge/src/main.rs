// SPDX-License-Identifier: Apache-2.0
//! Stick bridge (ADR-0038): a radio plugged in as a USB game controller
//! becomes the vehicle's sticks.
//!
//! Stage SB1: the monitor only. It opens no link and sends nothing; it
//! prints what the controller reports, so that the radio's mapping file
//! can be written from what is seen.

mod monitor;

use std::process::ExitCode;

const USAGE: &str = "\
stick-bridge monitor [--seconds N]
    List the game controllers and print every axis and button as it
    changes (raw values, no dead band). Sends nothing to any vehicle.
    Stops after N seconds (default: runs until Ctrl+C).";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut it = args.iter().map(String::as_str);
    match it.next() {
        Some("monitor") => {
            let seconds = match (it.next(), it.next()) {
                (None, _) => None,
                (Some("--seconds"), Some(n)) => match n.parse::<u64>() {
                    Ok(n) => Some(n),
                    Err(_) => return usage(),
                },
                _ => return usage(),
            };
            match monitor::run(seconds) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("stick-bridge: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        _ => usage(),
    }
}

fn usage() -> ExitCode {
    eprintln!("{USAGE}");
    ExitCode::from(2)
}
