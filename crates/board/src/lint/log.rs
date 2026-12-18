// SPDX-License-Identifier: BSD-3-Clause
//! The log's flash bus and destinations (ADR-0028).

use std::format;
use std::string::ToString;
use std::vec::Vec;

use crate::board::BoardDef;
use crate::drivers::family_of;

use super::{Level, Report, Severity};

/// The log flash must not share the IMU's SPI bus: the IMU is read in the
/// control interrupt, which would preempt a flash transfer in thread mode
/// on the same bus mid-frame. The firmware also refuses it at boot.
pub(super) fn check_log_flash_bus(board: &BoardDef, r: &mut Report) {
    use crate::drivers::family_of;
    for (fname, f) in board.sensor.iter().filter(|(k, _)| family_of(k) == "flash") {
        for (iname, i) in board.sensor.iter().filter(|(k, _)| family_of(k) == "imu") {
            if f.bus == i.bus {
                r.schema(format!(
                    "sensor.{fname} and sensor.{iname} share bus `{}`: the log flash needs its own SPI bus",
                    f.bus
                ));
            }
        }
    }
}

/// ADR-0028: the log destinations the board declares. Each must be one
/// this schema knows, with the hardware it needs, in the limits the
/// firmware has; the default must be one of them.
pub(super) fn check_log_dests(board: &BoardDef, r: &mut Report) {
    use crate::logdest::{FLASH, INTERNAL, MODE_MAX, NAMES, kind_of};
    let flash_sensor = board
        .sensor
        .keys()
        .find(|k| family_of(k) == "flash")
        .cloned();
    let Some(log) = &board.log else {
        return;
    };
    if log.dest.is_empty() {
        r.schema("[log] lists no destination ([log.dest.<name>])".to_string());
    }
    for (name, d) in &log.dest {
        let Some(kind) = kind_of(name) else {
            let known: Vec<&str> = NAMES.iter().map(|(_, n)| *n).collect();
            r.schema(format!(
                "log.dest.{name}: unknown log destination (known: {})",
                known.join(", ")
            ));
            continue;
        };
        if let Some(m) = d.max_mode
            && !(1..=MODE_MAX).contains(&m)
        {
            r.schema(format!(
                "log.dest.{name}.max_mode = {m}: expected 1 (normal) or 2 (replay)"
            ));
        }
        let region = d.address.is_some() || d.size.is_some();
        match kind {
            INTERNAL => r.schema(format!(
                "log.dest.{name}: an internal flash region is not supported by the firmware yet (ADR-0028)"
            )),
            _ if region => r.schema(format!(
                "log.dest.{name}: address and size belong to a memory region only"
            )),
            FLASH if flash_sensor.is_none() => r.schema(format!(
                "log.dest.{name}: the board has no flash sensor (sensor.flash0) to log to"
            )),
            _ => {}
        }
    }
    match &log.default {
        Some(d) if !log.dest.contains_key(d) => r.schema(format!(
            "log.default = \"{d}\": not one of the listed destinations"
        )),
        None if log.dest.len() > 1 => {
            r.schema("log.default is required when more than one destination is listed".to_string())
        }
        _ => {}
    }
    if let Some(f) = flash_sensor
        && !log.dest.contains_key("flash")
    {
        r.push(
            Severity::Warning,
            Level::Schema,
            format!("sensor.{f} is not offered as a log destination ([log.dest.flash])"),
        );
    }
}
