// SPDX-License-Identifier: BSD-3-Clause
//! Motor output protocols (frame encoding only).
//!
//! The output protocol is chosen by the board file (`[out.motor] protocol`)
//! and implemented by the platform's [`PwmOut`](oxi_hal::pwm::PwmOut) with
//! timers and DMA. What is protocol logic rather than hardware (bit layout,
//! checksum, pulse widths) lives here so every MCU port shares one tested
//! implementation. There is no manifest family: an ESC has no id register
//! and nothing to dispatch on.

pub mod bdshot;
pub mod brushed;
pub mod dshot;
pub mod plan;
pub mod pulse;
