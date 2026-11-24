// SPDX-License-Identifier: BSD-3-Clause
//! Monotonic clock.
//!
//! The platform layer is the only place that reads time: the `Clock::now_us()`
//! value is converted to a `Timestamp` and given to the core **as an
//! argument**. The core never sees this trait (ADR-0003).

/// A monotonic time source since boot.
///
/// # Contract
///
/// - The returned value **never decreases**. An implementation that uses a
///   32-bit hardware counter must extend it to 64 bits by counting overflows;
///   returning the raw 32-bit value wraps back after ~71 minutes (at 1 MHz)
///   and the core sees this as `TimeRegression`.
/// - It must be callable from interrupt context (the control loop runs from a
///   timer interrupt, ADR-0002) and must not block.
/// - The conformance test (`hal-conformance`) measures drift, resolution and
///   overflow behaviour.
pub trait Clock {
    /// Time since boot, in microseconds.
    fn now_us(&self) -> u64;

    /// The real resolution of the clock, in nanoseconds. A 1 MHz counter
    /// returns 1000.
    ///
    /// The estimator evaluates the integration error and the meaning of
    /// jitter measurements against this value.
    fn resolution_ns(&self) -> u32;
}
