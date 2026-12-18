// SPDX-License-Identifier: BSD-3-Clause
//! Board definition lint: the first two levels of ADR-0008.
//!
//! 1. **Schema:** fields, pin names, whether the pin exists in the MCU table,
//!    the referenced bus, fields that fit the bus kind, the sensor type.
//! 2. **Resource conflict:** the same pin in two places, whether the chosen
//!    alternate function exists on that pin, whether motor outputs land on a
//!    timer channel, whether there is a conflict-free assignment of DMA
//!    streams.
//!
//! Choosing the timer channel and the DMA stream is a small constraint
//! search: each request (SPI rx/tx, DShot output) takes one of its options,
//! and the chosen resources must be disjoint. The search order is
//! deterministic (file and table order); the same board and table always give
//! the same assignment, so the firmware can reach the same result at boot with
//! the same algorithm.

use std::format;

use crate::board::BoardDef;
use crate::drivers::DriverCatalog;
use crate::mcu::McuDef;

mod assign;
mod boot;
mod drivers;
mod log;
mod osd;
mod pins;
mod ports;
mod report;
mod s1;
mod unverified;
mod values;

pub use assign::capture_request;
pub use report::{Diagnostic, Level, Report, Severity};
pub use values::MAX_LABEL;

use assign::{build_requests, check_timer_groups, solve_and_report, solve_capture};
use boot::check_boot;
use drivers::{check_drivers, warn_unverified_drivers};
use log::{check_log_dests, check_log_flash_bus};
use osd::check_osd;
use pins::{check_adc, check_conflicts, check_i2c_addresses, collect_usages};
use ports::check_port_functions;
use s1::check_s1;
use unverified::warn_unverified;
use values::check_board_values;

/// Checks a board against its MCU table and the driver manifest.
pub fn lint(board: &BoardDef, mcu: &McuDef, drivers: &DriverCatalog) -> Report {
    let mut r = Report::default();

    if board.board.mcu != mcu.mcu.name {
        r.schema(format!(
            "board.mcu = \"{}\", but the table is for \"{}\"",
            board.board.mcu, mcu.mcu.name
        ));
    }
    let uid = &board.board.uid;
    if uid.is_empty()
        || !uid
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
    {
        r.schema(format!(
            "board.uid = \"{uid}\": only lowercase letters, digits and '-' are allowed"
        ));
    }

    for m in crate::mcu::check_table(mcu) {
        r.schema(format!("mcu/{}.toml: {m}", mcu.mcu.name));
    }
    check_board_values(board, mcu, &mut r);
    crate::classes::lint(board, &mut r);
    crate::nn::lint(board, mcu, &mut r);
    check_s1(board, mcu, drivers, &mut r);
    let usages = collect_usages(board, mcu, drivers, &mut r);
    check_conflicts(&usages, mcu, &mut r);
    check_i2c_addresses(board, &mut r);
    check_adc(board, mcu, &mut r);
    check_drivers(board, drivers, &mut r);
    warn_unverified_drivers(board, drivers, &mut r);
    check_log_flash_bus(board, &mut r);
    check_log_dests(board, &mut r);
    check_osd(board, &mut r);
    check_boot(board, mcu, &mut r);
    check_port_functions(board, mcu, &mut r);
    let requests = build_requests(board, mcu, &mut r);
    if !r.has_errors() {
        solve_and_report(&requests, &mut r);
        if !r.has_errors() {
            solve_capture(board, mcu, &requests, &mut r);
            check_timer_groups(&mut r);
        }
    }
    warn_unverified(&usages, &requests, board, mcu, &mut r);
    r
}

fn bus_kind(name: &str) -> Option<&'static str> {
    if name.starts_with("spi") {
        Some("spi")
    } else if name.starts_with("i2c") {
        Some("i2c")
    } else {
        None
    }
}

#[cfg(test)]
mod tests;
