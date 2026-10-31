// SPDX-License-Identifier: GPL-3.0-or-later
//! SITL koşucusu komut satırı aracı.
//!
//! ```text
//! sim-runner [--duration S] [--seed N] [--alt M] [--log DOSYA]
//! sim-runner --scenario DOSYA|DİZİN [--log DOSYA]
//! ```
//!
//! Bayraklarla tek bir serbest koşu yapılır. `--scenario` TOML senaryo
//! dosyasını (veya bir dizindeki tüm `.toml` dosyalarını) koşar, doğrulamaları
//! raporlar: çıkış 0 hepsi geçti, 1 en az bir doğrulama kaldı, 2 okunamayan veya
//! geçersiz senaryo. `--log` girdi-tam logu yazar (senaryoda yalnızca tek
//! dosyayla); `replay DOSYA` onu çekirdekte yeniden koşturur.

use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

use sim_runner::{Sim, SimConfig, scenario};

const KULLANIM: &str = "kullanım: sim-runner [--duration S] [--seed N] [--alt M] [--log DOSYA]
       sim-runner --scenario DOSYA|DİZİN [--log DOSYA]";

struct Args {
    cfg: SimConfig,
    log: Option<PathBuf>,
    scenario: Option<PathBuf>,
}

fn parse() -> Result<Args, String> {
    let mut cfg = SimConfig::default();
    let mut log = None;
    let mut scenario = None;
    let mut free_flags = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().ok_or_else(|| format!("{a} için değer eksik"));
        free_flags |= matches!(a.as_str(), "--duration" | "--seed" | "--alt");
        match a.as_str() {
            "--duration" => {
                cfg.duration_s = val()?.parse().map_err(|e| format!("--duration: {e}"))?
            }
            "--seed" => cfg.seed = val()?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--alt" => cfg.initial_alt_m = val()?.parse().map_err(|e| format!("--alt: {e}"))?,
            "--log" => log = Some(PathBuf::from(val()?)),
            "--scenario" => scenario = Some(PathBuf::from(val()?)),
            "-h" | "--help" => return Err(KULLANIM.into()),
            _ => return Err(format!("bilinmeyen argüman: {a}\n{KULLANIM}")),
        }
    }
    if scenario.is_some() && free_flags {
        return Err(
            "--scenario ile --duration/--seed/--alt birlikte verilemez: koşu senaryoda tanımlıdır"
                .into(),
        );
    }
    Ok(Args { cfg, log, scenario })
}

fn main() -> ExitCode {
    let a = match parse() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    match a.scenario {
        Some(p) => run_scenarios(&p, a.log.as_deref()),
        None => run_free(a.cfg, a.log.as_deref()),
    }
}

fn open_log(p: &Path) -> std::io::Result<Box<dyn std::io::Write>> {
    Ok(Box::new(BufWriter::new(File::create(p)?)))
}

fn run_scenarios(path: &Path, log: Option<&Path>) -> ExitCode {
    let files = match scenario::collect(path) {
        Ok(f) if f.is_empty() => {
            eprintln!("{}: senaryo dosyası yok", path.display());
            return ExitCode::from(2);
        }
        Ok(f) => f,
        Err(e) => {
            eprintln!("{}: {e}", path.display());
            return ExitCode::from(2);
        }
    };
    if log.is_some() && files.len() > 1 {
        eprintln!("--log yalnızca tek senaryo dosyasıyla kullanılabilir");
        return ExitCode::from(2);
    }
    let (mut failed, mut invalid) = (Vec::new(), Vec::new());
    for f in &files {
        let sc = match scenario::load(f) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{}: geçersiz senaryo: {e}", f.display());
                invalid.push(f);
                continue;
            }
        };
        let w = match log.map(open_log).transpose() {
            Ok(w) => w,
            Err(e) => {
                eprintln!("log açılamadı: {e}");
                return ExitCode::from(2);
            }
        };
        match scenario::run(&sc, w) {
            Ok(r) => {
                print!("{}: {r}", f.display());
                if !r.passed() {
                    failed.push(f);
                }
            }
            Err(e) => {
                eprintln!("{}: log yazılamadı: {e}", f.display());
                invalid.push(f);
            }
        }
    }
    println!(
        "
{} senaryo: {} geçti, {} kaldı, {} geçersiz",
        files.len(),
        files.len() - failed.len() - invalid.len(),
        failed.len(),
        invalid.len()
    );
    if !invalid.is_empty() {
        ExitCode::from(2)
    } else if !failed.is_empty() {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn run_free(cfg: SimConfig, log: Option<&Path>) -> ExitCode {
    let mut sim = Sim::new(cfg);
    if let Some(p) = log {
        let opened = open_log(p).and_then(|w| sim.set_log(w));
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
