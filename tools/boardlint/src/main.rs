// SPDX-License-Identifier: Apache-2.0
//! Kart tanımlarını MCU yetenek tablosuna karşı doğrular (ADR-0008, seviye 1-2).
//!
//! ```text
//! boardlint [--mcu-dir DİZİN] [--drivers MANIFEST] [-v] KART.toml...
//! ```
//!
//! Her kartın MCU tablosu `<DİZİN>/<board.mcu>.toml`'dan okunur (varsayılan
//! `mcu`); sensor types and UART functions are checked against the driver
//! manifest (default `crates/drivers/manifest.toml`). Çıkış kodu: 0 tüm kartlar geçti (uyarı olabilir), 1 en az bir kart
//! reddedildi, 2 kullanım hatası, okunamayan dosya veya bozuk MCU tablosu.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use oxi_board::drivers::DriverCatalog;
use oxi_board::lint::Severity;
use oxi_board::mcu::McuDef;
use oxi_board::{board, lint, mcu};

const USAGE: &str =
    "usage: boardlint [--mcu-dir DIR] [--drivers MANIFEST] [--image-dir DIR] [-v] BOARD.toml...";

/// Bir kartın sonucu.
enum Outcome {
    Ok,
    Rejected,
    /// Kartın suçu olmayan hata (MCU tablosu yok/bozuk, dosya okunamadı).
    Broken,
}

fn main() -> ExitCode {
    let mut mcu_dir = PathBuf::from("mcu");
    let mut manifest = PathBuf::from("crates/drivers/manifest.toml");
    let mut image_dir: Option<PathBuf> = None;
    let mut verbose = false;
    let mut files = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--mcu-dir" => match args.next() {
                Some(d) => mcu_dir = d.into(),
                None => return usage("--mcu-dir bir dizin ister"),
            },
            "--image-dir" => match args.next() {
                Some(d) => image_dir = Some(d.into()),
                None => return usage("--image-dir needs a directory"),
            },
            "--drivers" => match args.next() {
                Some(f) => manifest = f.into(),
                None => return usage("--drivers needs a manifest file"),
            },
            "-v" | "--verbose" => verbose = true,
            "-h" | "--help" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            s if s.starts_with('-') => return usage(&format!("bilinmeyen seçenek: {s}")),
            _ => files.push(PathBuf::from(a)),
        }
    }
    if files.is_empty() {
        return usage("en az bir kart dosyası gerekli");
    }

    let drivers = match std::fs::read_to_string(&manifest)
        .map_err(|e| e.to_string())
        .and_then(|t| DriverCatalog::parse(&t).map_err(|e| e.to_string()))
    {
        Ok(d) => d,
        Err(e) => {
            eprintln!("boardlint: driver manifest {}: {e}", manifest.display());
            return ExitCode::from(2);
        }
    };

    let mut mcus: BTreeMap<String, Result<McuDef, String>> = BTreeMap::new();
    let (mut rejected, mut broken) = (0, 0);
    for f in &files {
        match check(
            f,
            &mcu_dir,
            &drivers,
            &mut mcus,
            verbose,
            image_dir.as_deref(),
        ) {
            Outcome::Ok => {}
            Outcome::Rejected => rejected += 1,
            Outcome::Broken => broken += 1,
        }
    }
    let ok = files.len() - rejected - broken;
    println!(
        "boardlint: {} kart, {ok} geçti, {rejected} reddedildi, {broken} okunamadı",
        files.len()
    );
    if broken > 0 {
        ExitCode::from(2)
    } else if rejected > 0 {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

fn usage(msg: &str) -> ExitCode {
    eprintln!("boardlint: {msg}\n{USAGE}");
    ExitCode::from(2)
}

fn check(
    path: &Path,
    mcu_dir: &Path,
    drivers: &DriverCatalog,
    mcus: &mut BTreeMap<String, Result<McuDef, String>>,
    verbose: bool,
    image_dir: Option<&Path>,
) -> Outcome {
    let p = path.display();
    let text = match std::fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("{p}: okunamadı: {e}");
            return Outcome::Broken;
        }
    };
    let def = match board::parse(&text) {
        Ok(d) => d,
        Err(e) => {
            // TOML/şema hatası kartın hatasıdır: seviye 1.
            eprintln!("{p}: hata[şema]: {}", e.to_string().trim_end());
            return Outcome::Rejected;
        }
    };
    let name = def.board.mcu.clone();
    let table = mcus
        .entry(name.clone())
        .or_insert_with(|| load_mcu(&mcu_dir.join(format!("{name}.toml"))));
    let table = match table {
        Ok(t) => t,
        Err(e) => {
            eprintln!("{p}: board.mcu = \"{name}\": {e}");
            return Outcome::Broken;
        }
    };

    let report = lint::lint(&def, table, drivers);
    for d in &report.diagnostics {
        eprintln!("{p}: {d}");
    }
    if report.has_errors() {
        let n = report
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        eprintln!("{p}: REDDEDİLDİ ({n} hata)");
        return Outcome::Rejected;
    }
    println!("{p}: geçti ({})", def.board.uid);
    if let Some(dir) = image_dir {
        // Board image for the firmware (ADR-0008): written only for boards
        // that passed.
        let out = dir.join(format!("{}.oxb", def.board.uid));
        let written = oxi_board::image::build(&def, table, &report)
            .and_then(|img| std::fs::write(&out, img).map_err(|e| e.to_string()));
        match written {
            Ok(()) => println!("{p}: image {}", out.display()),
            Err(e) => {
                eprintln!("{p}: image not written: {e}");
                return Outcome::Broken;
            }
        }
    }
    if verbose {
        for (req, choice) in &report.assignment {
            println!("  {req} -> {choice}");
        }
    }
    Outcome::Ok
}

fn load_mcu(path: &Path) -> Result<McuDef, String> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| format!("MCU tablosu {} okunamadı: {e}", path.display()))?;
    mcu::parse(&text).map_err(|e| {
        format!(
            "MCU tablosu {} bozuk: {}",
            path.display(),
            e.to_string().trim_end()
        )
    })
}
