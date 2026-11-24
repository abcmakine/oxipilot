// SPDX-License-Identifier: BSD-3-Clause
//! Stick bridge (ADR-0038): a radio plugged in as a USB game controller
//! becomes the vehicle's sticks.
//!
//! `map` and `monitor` show what the controller reports; `map` writes the
//! radio's mapping file and can start the bridge from its window. `run`
//! is the bridge itself: sticks, routing, and the arm and stop switches.

mod app;
mod ble;
mod bridge;
mod framer;
mod input;
mod launch;
mod mapping;
mod monitor;
mod stream;
mod switches;
mod tunnel;
mod wizard;

use std::path::PathBuf;
use std::process::ExitCode;

const USAGE: &str = "stick-bridge [map] [--out FILE] [--link LINK]
    Open a window that asks for each stick and switch in turn and writes
    the radio's mapping file (default: stick-map.toml in the current
    folder). Its Connect button starts the bridge with that file
    (LINK as below, default ble); until then nothing is sent.
stick-bridge run --map FILE --link LINK [--gcs ADDR] [--max-throttle PCT]
                 [--seconds N] [--ping] [--arm-on-cable]
    Send the radio's sticks to the vehicle and route all other MAVLink
    to a ground station on UDP (default 127.0.0.1:14550). LINK is
    serial:PORT[:BAUD], ble or ble:ADDRESS (a Crazyflie over Bluetooth),
    or udp:ADDR:PORT to listen for the simulator.
    Sticks go out as soon as the link is up. THE ARM SWITCH ARMS THE
    VEHICLE (off to on, throttle at the bottom); off, or the stop
    switch, is the forced disarm. Over a serial port the switch only
    disarms unless --arm-on-cable is given (propellers off).
    --max-throttle cuts the top of the throttle off (default 100: no
    limit).
    --ping times a parameter read every 2 s.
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
        Some("run") => {
            let (mut map, mut link) = (None, None);
            let mut opts = bridge::Options {
                seconds: None,
                ping: false,
                max_throttle_pct: 100,
                arm_on_cable: false,
            };
            let mut gcs: std::net::SocketAddr = ([127, 0, 0, 1], 14550).into();
            while let Some(arg) = it.next() {
                if arg == "--ping" {
                    opts.ping = true;
                    continue;
                }
                if arg == "--arm-on-cable" {
                    opts.arm_on_cable = true;
                    continue;
                }
                let Some(v) = it.next() else { return usage() };
                match arg {
                    "--map" => map = Some(PathBuf::from(v)),
                    "--link" => match bridge::LinkSpec::parse(v) {
                        Ok(l) => link = Some(l),
                        Err(e) => {
                            eprintln!("stick-bridge: {e}");
                            return ExitCode::from(2);
                        }
                    },
                    "--gcs" => match v.parse() {
                        Ok(a) => gcs = a,
                        Err(_) => return usage(),
                    },
                    "--max-throttle" => match v.parse() {
                        Ok(n) if (0..=100).contains(&n) => opts.max_throttle_pct = n,
                        _ => return usage(),
                    },
                    "--seconds" => match v.parse() {
                        Ok(n) => opts.seconds = Some(n),
                        Err(_) => return usage(),
                    },
                    _ => return usage(),
                }
            }
            let (Some(map), Some(link)) = (map, link) else {
                return usage();
            };
            bridge::run(&map, &link, gcs, &opts)
        }
        Some("map") | None => {
            let mut out = PathBuf::from("stick-map.toml");
            let mut link = "ble".to_owned();
            while let Some(arg) = it.next() {
                match (arg, it.next()) {
                    ("--out", Some(v)) => out = PathBuf::from(v),
                    ("--link", Some(v)) => v.clone_into(&mut link),
                    _ => return usage(),
                }
            }
            app::run(out, link)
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
