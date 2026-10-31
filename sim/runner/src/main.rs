// SPDX-License-Identifier: GPL-3.0-or-later
//! SITL koşucusu komut satırı aracı.
//!
//! ```text
//! sim-runner [--duration S] [--seed N] [--alt M] [--log DOSYA]
//! ```
//!
//! Senaryo dosyaları (TOML) A7 paketinde gelecek; şimdilik başlangıç
//! yüksekliği, süre ve tohum komut satırından verilir. `--log` girdi-tam logu
//! yazar; `replay DOSYA` onu çekirdekte yeniden koşturur.

use std::fs::File;
use std::io::BufWriter;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::Instant;

use sim_runner::{Sim, SimConfig};

const KULLANIM: &str = "kullanım: sim-runner [--duration S] [--seed N] [--alt M] [--log DOSYA]";

fn parse() -> Result<(SimConfig, Option<PathBuf>), String> {
    let mut cfg = SimConfig::default();
    let mut log = None;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().ok_or_else(|| format!("{a} için değer eksik"));
        match a.as_str() {
            "--duration" => {
                cfg.duration_s = val()?.parse().map_err(|e| format!("--duration: {e}"))?
            }
            "--seed" => cfg.seed = val()?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--alt" => cfg.initial_alt_m = val()?.parse().map_err(|e| format!("--alt: {e}"))?,
            "--log" => log = Some(PathBuf::from(val()?)),
            "-h" | "--help" => return Err(KULLANIM.into()),
            _ => return Err(format!("bilinmeyen argüman: {a}\n{KULLANIM}")),
        }
    }
    Ok((cfg, log))
}

fn main() -> ExitCode {
    let (cfg, log) = match parse() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    let mut sim = Sim::new(cfg);
    if let Some(p) = &log {
        let opened = File::create(p).and_then(|f| sim.set_log(Box::new(BufWriter::new(f))));
        if let Err(e) = opened {
            eprintln!("{}: {e}", p.display());
            return ExitCode::FAILURE;
        }
    }
    let wall = Instant::now();
    let s = sim.run();
    let wall_s = wall.elapsed().as_secs_f32();
    if let Err(e) = sim.finish_log() {
        eprintln!("log yazılamadı: {e}");
        return ExitCode::FAILURE;
    }

    println!(
        "simüle edilen süre : {:.3} s ({} adım)",
        s.sim_time_s, s.steps
    );
    println!("duvar saati        : {wall_s:.3} s");
    if wall_s > 0.0 {
        println!(
            "hızlanma           : {:.0}x gerçek zaman",
            s.sim_time_s / wall_s
        );
    }
    println!("en yüksek irtifa   : {:.2} m", s.max_alt_m);
    match s.touchdown {
        Some((t, v)) => println!("yere iniş          : t = {t:.3} s, çarpma hızı {v:.2} m/s"),
        None => println!("yere iniş          : yok"),
    }
    println!("örnekler (imu/baro/gnss/mag): {:?}", s.samples);
    println!(
        "olaylar (bilgi/uyarı/kritik): {:?}, düşen: {}",
        s.events, s.dropped_events
    );
    ExitCode::SUCCESS
}
