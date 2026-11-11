// SPDX-License-Identifier: GPL-3.0-or-later
//! Replay komut satırı aracı.
//!
//! ```text
//! replay DOSYA [--tol X]
//! ```
//!
//! Çıkış kodu: 0 birebir aynı, 1 fark var, 2 log okunamadı veya bozuk.

use std::process::ExitCode;

use replay::{DEFAULT_TOL, replay};

const KULLANIM: &str = "kullanım: replay DOSYA [--tol X]";

fn main() -> ExitCode {
    let mut path = None;
    let mut tol = DEFAULT_TOL;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--tol" => match args.next().map(|v| v.parse::<f32>()) {
                Some(Ok(v)) if v >= 0.0 => tol = v,
                _ => {
                    eprintln!("--tol: negatif olmayan bir sayı bekleniyor\n{KULLANIM}");
                    return ExitCode::from(2);
                }
            },
            "-h" | "--help" => {
                eprintln!("{KULLANIM}");
                return ExitCode::from(2);
            }
            _ if path.is_none() => path = Some(a),
            _ => {
                eprintln!("fazla argüman: {a}\n{KULLANIM}");
                return ExitCode::from(2);
            }
        }
    }
    let Some(path) = path else {
        eprintln!("{KULLANIM}");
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
        Err(e) => {
            eprintln!("{path}: replay başlatılamadı: {e:?}");
            return ExitCode::from(2);
        }
    };

    println!(
        "başlık        : {} Hz, tohum {}, {:?}",
        r.header.loop_rate_hz,
        r.header.rng_seed,
        r.header.vehicle.dof().domain
    );
    println!("adım          : {}", r.steps);
    println!("karşılaştırma : {} (tolerans {tol:e})", r.compared);
    println!("fark          : {}", r.mismatch_count);
    for m in &r.mismatches {
        println!(
            "  adım {} (t = {} µs) {}: {}",
            m.step,
            m.t.as_micros(),
            m.field,
            m.detail
        );
    }
    if r.mismatch_count > r.mismatches.len() as u64 {
        println!("  ... (ilk {} gösterildi)", r.mismatches.len());
    }
    let bozuk = r.skipped_bytes > 0 || r.decode_errors > 0 || r.orphan_outputs > 0;
    if bozuk || r.unknown_frames > 0 {
        println!(
            "log           : atlanan {} B, çözülemeyen {}, eşsiz çıktı {}, bilinmeyen tür {}",
            r.skipped_bytes, r.decode_errors, r.orphan_outputs, r.unknown_frames
        );
    }

    if bozuk {
        ExitCode::from(2)
    } else if r.mismatch_count > 0 {
        ExitCode::from(1)
    } else {
        println!("sonuç         : birebir aynı");
        ExitCode::SUCCESS
    }
}
