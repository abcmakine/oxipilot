// SPDX-License-Identifier: BSD-3-Clause
//! `magtable`: writes the core's world magnetic model table.
//!
//! ```text
//! cargo run -p magtable              # print the table source
//! cargo run -p magtable -- --write   # write crates/core-estimator/src/magmodel/table.rs
//! cargo run -p magtable -- --report  # interpolation error of 10, 15, 20 and 30 degree grids
//! ```

use std::process::ExitCode;

use magtable::{COEFFICIENTS, Model, STEP_DEG, TABLE_YEAR};

const TABLE_PATH: &str = "crates/core-estimator/src/magmodel/table.rs";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let model = match Model::parse(COEFFICIENTS) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("magtable: {e}");
            return ExitCode::from(2);
        }
    };
    if args.iter().any(|a| a == "--report") {
        println!(
            "{} at {TABLE_YEAR:.1}, height 0, against the model on a 1-degree grid",
            model.name
        );
        println!("step  flash_B  decl|lat<=50  decl|lat<=60  incl_deg  strength_nT");
        for step in [10, 15, 20, 30] {
            let t = magtable::tables(&model, step, TABLE_YEAR);
            let bytes = 3 * 2 * t.decl_cdeg.len() * t.decl_cdeg[0].len();
            let (d50, d60, i, f) = magtable::worst_error(&model, &t, TABLE_YEAR);
            println!("{step:>4}  {bytes:>7}  {d50:>12.2}  {d60:>12.2}  {i:>8.2}  {f:>11.0}");
        }
        return ExitCode::SUCCESS;
    }
    let t = magtable::tables(&model, STEP_DEG, TABLE_YEAR);
    let src = magtable::render(&model, &t, TABLE_YEAR);
    if args.iter().any(|a| a == "--write") {
        // Run from the workspace root.
        if let Err(e) = std::fs::write(TABLE_PATH, src) {
            eprintln!("magtable: {TABLE_PATH}: {e}");
            return ExitCode::FAILURE;
        }
        println!("wrote {TABLE_PATH}");
    } else {
        print!("{src}");
    }
    ExitCode::SUCCESS
}
