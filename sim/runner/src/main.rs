// SPDX-License-Identifier: GPL-3.0-or-later
//! SITL koşucusu komut satırı aracı.
//!
//! ```text
//! sim-runner [--duration S] [--seed N] [--alt M] [--log DOSYA]
//! sim-runner --scenario DOSYA|DİZİN [--log DOSYA]
//! sim-runner --external ADRES [--log DOSYA] [--expect-hover]
//! sim-runner --mavlink GCS_ADRESİ [--duration S] [--seed N] [--fast]
//! ```
//!
//! `--mavlink` SITL'i bir yer istasyonuna bağlar (QGroundControl:
//! `127.0.0.1:14550`); gerçek zamanlı koşar (`--fast` ile hızlandırılmış),
//! `--duration` verilmezse süresiz. Joystick `MANUAL_CONTROL` ile gelir; arm,
//! mod ve iniş komutları `COMMAND_LONG`/`SET_MODE` ile.
//!
//! `--external` dış simülatör adaptörünü (`oxi-simlink`, ör. JSBSim) `ADRES`
//! (ör. `127.0.0.1:9002`) üzerinde bekler ve yerleşik profili uçar: arm →
//! PositionHold'da 5 m → 15 s tut → in → disarm. `--expect-hover` ölçütler
//! tutmazsa çıkış kodu 1 verir (CI kapısı).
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

use sim_runner::{Sim, SimConfig, external, mavlink_link, scenario};

const KULLANIM: &str =
    "kullanım: sim-runner [--duration S] [--seed N] [--alt M] [--log DOSYA] [--log-out-every N]
       sim-runner --scenario DOSYA|DİZİN [--log DOSYA]
       sim-runner --external ADRES [--log DOSYA] [--expect-hover]
       sim-runner --mavlink GCS_ADRESİ [--duration S] [--seed N] [--fast]";

struct Args {
    cfg: SimConfig,
    log: Option<PathBuf>,
    /// Outputs in the log every N steps (ADR-0013 thinning; default 1).
    log_out_every: u64,
    scenario: Option<PathBuf>,
    external: Option<std::net::SocketAddr>,
    expect_hover: bool,
    mavlink: Option<std::net::SocketAddr>,
    fast: bool,
    duration_given: bool,
}

fn parse() -> Result<Args, String> {
    let mut cfg = SimConfig::default();
    let mut log = None;
    let mut log_out_every = 1;
    let mut scenario = None;
    let mut external = None;
    let mut expect_hover = false;
    let mut mavlink = None;
    let mut fast = false;
    let mut duration_given = false;
    let mut free_flags = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().ok_or_else(|| format!("{a} için değer eksik"));
        free_flags |= matches!(a.as_str(), "--duration" | "--seed" | "--alt");
        duration_given |= a == "--duration";
        match a.as_str() {
            "--duration" => {
                cfg.duration_s = val()?.parse().map_err(|e| format!("--duration: {e}"))?
            }
            "--seed" => cfg.seed = val()?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--alt" => cfg.initial_alt_m = val()?.parse().map_err(|e| format!("--alt: {e}"))?,
            "--log" => log = Some(PathBuf::from(val()?)),
            "--log-out-every" => {
                log_out_every = val()?
                    .parse()
                    .map_err(|_| "--log-out-every: a positive integer".to_string())?;
            }
            "--scenario" => scenario = Some(PathBuf::from(val()?)),
            "--external" => {
                external = Some(val()?.parse().map_err(|e| format!("--external: {e}"))?);
            }
            "--expect-hover" => expect_hover = true,
            "--mavlink" => {
                mavlink = Some(val()?.parse().map_err(|e| format!("--mavlink: {e}"))?);
            }
            "--fast" => fast = true,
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
    if external.is_some() && (free_flags || scenario.is_some()) {
        return Err("--external yalnızca --log ve --expect-hover ile birlikte verilebilir".into());
    }
    Ok(Args {
        log_out_every,
        cfg,
        log,
        scenario,
        external,
        expect_hover,
        mavlink,
        fast,
        duration_given,
    })
}

fn main() -> ExitCode {
    let a = match parse() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };
    if let Some(gcs) = a.mavlink {
        let duration = a.duration_given.then_some(a.cfg.duration_s);
        eprintln!(
            "MAVLink: telemetri {gcs} adresine, {} koşu",
            if a.fast {
                "hızlandırılmış"
            } else {
                "gerçek zamanlı"
            }
        );
        return match mavlink_link::run(Sim::new(a.cfg), gcs, !a.fast, duration) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("MAVLink bağlantı hatası: {e}");
                ExitCode::from(2)
            }
        };
    }
    if let Some(addr) = a.external {
        return run_external(addr, a.log.as_deref(), a.expect_hover);
    }
    match a.scenario {
        Some(p) => run_scenarios(&p, a.log.as_deref()),
        None => run_free(a.cfg, a.log.as_deref(), a.log_out_every),
    }
}

fn run_external(addr: std::net::SocketAddr, log: Option<&Path>, expect: bool) -> ExitCode {
    let w = match log.map(open_log).transpose() {
        Ok(w) => w,
        Err(e) => {
            eprintln!("log açılamadı: {e}");
            return ExitCode::from(2);
        }
    };
    let prof = external::HoverProfile::default();
    eprintln!("dış simülatör bekleniyor: {addr}");
    let s = match external::run_external(addr, prof, w, std::time::Duration::from_secs(10)) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("bağlantı hatası: {e}");
            return ExitCode::from(2);
        }
    };
    println!("çerçeve            : {}", s.frames);
    if s.rejected > 0 {
        println!(
            "reddedilen paket   : {} (ilk: {:?})",
            s.rejected, s.first_reject
        );
    }
    println!("arm / PositionHold : {} / {}", s.armed, s.poshold);
    println!("en yüksek irtifa   : {:.2} m", s.max_alt_m);
    println!(
        "tutma sapması      : {:.3} m (yatay {:.3} m)",
        s.hold_dev_m, s.hold_horiz_m
    );
    println!("tutmada en büyük eğim: {:.2}°", s.hold_tilt_deg);
    match s.touchdown_mps {
        Some(v) => println!("yere değiş         : {v:.2} m/s"),
        None => println!("yere değiş         : yok"),
    }
    println!("son mod            : {:?}", s.final_mode);
    if !expect {
        return ExitCode::SUCCESS;
    }
    let f = s.hover_failures(&prof);
    if f.is_empty() {
        println!("sonuç              : geçti");
        ExitCode::SUCCESS
    } else {
        for x in &f {
            println!("KALDI: {x}");
        }
        ExitCode::from(1)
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

fn run_free(cfg: SimConfig, log: Option<&Path>, log_out_every: u64) -> ExitCode {
    let mut sim = Sim::new(cfg);
    if let Some(p) = log {
        let opened = open_log(p).and_then(|w| sim.set_log(w));
        if let Err(e) = opened {
            eprintln!("{}: {e}", p.display());
            return ExitCode::FAILURE;
        }
        sim.set_log_outputs_every(log_out_every);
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
