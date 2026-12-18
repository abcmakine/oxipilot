// SPDX-License-Identifier: BSD-3-Clause
//! Flight-log decoder (`.oxl`): CSV files per record kind, a summary and a
//! gyro spectrum.
//!
//! Reads every log the project writes: SITL replay logs (`sim-runner
//! --log`), board logs in `LOG_MODE` 1 (normal) and 2 (replay) as
//! downloaded over MAVLink (`logget`), and raw dumps of the log region.
//! Bytes between frames are classified: erased flash (`0xFF`, the end of a
//! storage unit), unit heads (`OXLU`, in a raw dump) or corrupt data.
//!
//! [`analysis`] judges a flight from the decoded log: step responses,
//! vibration, oscillation, motor outputs.

pub mod analysis;
pub mod spectrum;
pub mod thin;

mod csv;
mod decoder;
mod gaps;
mod report;

pub use csv::write_csv;
pub use decoder::{Counts, Decoded, EventRow, decode, log_mode_name};
pub use gaps::{Gap, gaps};
pub use report::summary;

#[cfg(test)]
mod tests;
