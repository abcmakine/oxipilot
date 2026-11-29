// SPDX-License-Identifier: BSD-3-Clause
//! The failsafe's parameter group ([`FailsafeParams`]). The failsafe
//! logic itself lives in `core-autopilot` (`supervise.rs`, `failsafe.rs`).
#![no_std]
#![forbid(clippy::mem_forget)]

pub mod params;
pub use params::FailsafeParams;
