// SPDX-License-Identifier: BSD-3-Clause
//! The ESC one-wire line of the K3 family (ADR-0059): absent. On the STM32
//! a motor pin turns into a bit-banged serial line to talk to the ESC's
//! bootloader (`escid`); a K3 pad is muxed to its EPWM module and the MCU
//! table gives it no GPIO line, so there is no line to start: nothing is
//! sent and nothing is received, and `escid` finds no ESC.

use core::sync::atomic::AtomicU32;

use crate::gpio::Pin;

/// Longest tick, CPU cycles: no tick runs.
pub static TICK_MAX_CYCLES: AtomicU32 = AtomicU32::new(0);
/// Bytes with a bad stop bit: none are received.
pub static FRAMING_ERRORS: AtomicU32 = AtomicU32::new(0);

/// No line to start.
pub fn start(_pin: Pin) {}

/// No line to stop.
pub fn stop() {}

/// Nothing is sent: no byte is taken.
#[must_use]
pub fn write(_bytes: &[u8]) -> usize {
    0
}

/// Nothing is received.
#[must_use]
pub fn read() -> Option<u8> {
    None
}

/// Never sending.
#[must_use]
pub fn sending() -> bool {
    false
}
