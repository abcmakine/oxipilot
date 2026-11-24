// SPDX-License-Identifier: BSD-3-Clause
use super::*;

/// Columns of the publisher's 12-point file (`WMM2025_TEST_VALUES.txt`):
/// year, height km, lat, lon, X, Y, Z, H, F, I, D, ...
const TEST_12: &str = include_str!("../data/WMM2025_TEST_VALUES.txt");
/// Columns of the 100-point file in the coefficient package:
/// year, height km, lat, lon, D, I, H, X, Y, Z, F, ...
const TEST_100: &str = include_str!("../data/WMM2025_TestValues_100.txt");

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(str::trim)
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
        .map(|l| {
            l.split_whitespace()
                .map(|v| v.parse().unwrap_or(f64::NAN))
                .collect()
        })
        .collect()
}

fn model() -> Model {
    Model::parse(COEFFICIENTS).expect("committed coefficient file parses")
}

#[test]
fn the_coefficient_file_is_wmm2025() {
    let m = model();
    assert_eq!(m.name, "WMM-2025");
    assert!((m.epoch - 2025.0).abs() < 1e-9);
}

#[test]
fn a_file_with_a_missing_row_is_refused() {
    let cut: String = COEFFICIENTS
        .lines()
        .filter(|l| !l.trim_start().starts_with("5  3"))
        .map(|l| format!("{l}\n"))
        .collect();
    assert!(Model::parse(&cut).is_err());
    assert!(Model::parse("").is_err());
}

/// The published values carry one decimal (nT) and two (degrees); the
/// model reproduces each to within its rounding.
#[test]
fn the_model_reproduces_the_publishers_12_test_values() {
    let m = model();
    let r = rows(TEST_12);
    assert_eq!(r.len(), 12);
    for v in r {
        let b = m.field(v[2], v[3], v[1], v[0]);
        for (got, want) in [
            (b.x_nt, v[4]),
            (b.y_nt, v[5]),
            (b.z_nt, v[6]),
            (b.h_nt, v[7]),
            (b.f_nt, v[8]),
        ] {
            assert!((got - want).abs() <= 0.051, "{v:?}: {got} vs {want}");
        }
        assert!(
            (b.incl_deg - v[9]).abs() <= 0.0051,
            "{v:?}: I {}",
            b.incl_deg
        );
        assert!(
            (b.decl_deg - v[10]).abs() <= 0.0051,
            "{v:?}: D {}",
            b.decl_deg
        );
    }
}

#[test]
fn the_model_reproduces_the_publishers_100_test_values() {
    let m = model();
    let r = rows(TEST_100);
    assert_eq!(r.len(), 100);
    for v in r {
        let b = m.field(v[2], v[3], v[1], v[0]);
        assert!(
            (b.decl_deg - v[4]).abs() <= 0.0051,
            "{v:?}: D {}",
            b.decl_deg
        );
        assert!(
            (b.incl_deg - v[5]).abs() <= 0.0051,
            "{v:?}: I {}",
            b.incl_deg
        );
        for (got, want) in [
            (b.h_nt, v[6]),
            (b.x_nt, v[7]),
            (b.y_nt, v[8]),
            (b.z_nt, v[9]),
            (b.f_nt, v[10]),
        ] {
            assert!((got - want).abs() <= 1e-3, "{v:?}: {got} vs {want}");
        }
    }
}

#[test]
fn the_committed_table_equals_the_tools_output() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../crates/core-estimator/src/magmodel/table.rs"
    );
    let committed = std::fs::read_to_string(path).expect("committed table readable");
    let fresh = committed_source().expect("generates");
    assert!(
        committed.replace("\r\n", "\n") == fresh,
        "table.rs is stale: run `cargo run -p magtable -- --write`"
    );
}

#[test]
fn the_date_line_has_one_value() {
    let t = tables(&model(), STEP_DEG, TABLE_YEAR);
    for g in [&t.decl_cdeg, &t.incl_cdeg, &t.strength_10nt] {
        assert_eq!(g.len(), 19);
        for row in g {
            assert_eq!(row.len(), 37);
            assert_eq!(row[0], row[36]);
        }
    }
}

/// Bounds for EKF2's 10-degree grid, measured with `--report` and kept
/// here so a change of model or algorithm that worsens them is seen.
#[test]
fn the_10_degree_grid_stays_within_its_measured_error() {
    let m = model();
    let t = tables(&m, STEP_DEG, TABLE_YEAR);
    let (d50, _d60, i, f) = worst_error(&m, &t, TABLE_YEAR);
    assert!(d50 < 2.5, "declination {d50}");
    assert!(i < 4.0, "inclination {i}");
    assert!(f < 600.0, "strength {f}");
}
