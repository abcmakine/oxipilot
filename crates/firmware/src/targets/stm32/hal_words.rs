// SPDX-License-Identifier: BSD-3-Clause
//! The HAL's words of the shared region of a two-core MCU (ADR-0031 P8),
//! compiled into both images (the M4's `targets/m4/mod.rs` includes this file).
//!
//! `mcu/stm32h757.toml [shared]` keeps the region's first `hal_bytes`
//! (0x400) out of the bus's layout: embassy's `SharedData` at the origin,
//! then these words. Each has one writer:
//!
//! | Address | Word | Writer |
//! |---|---|---|
//! | `0x38000100` | the M4's alive count | the M4 |
//! | `0x38000104` | the M4's state ([`M4State`]) | the M4 |
//! | `0x38000108` | core time, low word | the M7 (control step) |
//! | `0x3800010C` | core time, high word, stored first | the M7 |
//! | `0x38000110` | core time, high word, stored last | the M7 |
//! | `0x38000114` | [`M7_READY_MAGIC`] once the M7 set up its peripherals | the M7 |
//!
//! The core time is the control loop's clock: microseconds since its
//! `t0_us`, the time base of every sample the core gets (`Timestamp`).
//! The M4 stamps its GNSS solutions with it, so they compare with the
//! M7's IMU samples as they did when the GNSS ran on the M7. The words are
//! plain 32-bit loads and stores (no read-modify-write across the cores'
//! bus masters); the high word stored before and after the low one lets a
//! reader see a torn pair, as the bus's message count does. Neither core
//! caches the region (the M7's data cache is off, the M4 has none).
//!
//! The ready word exists because the two cores share the GPIO ports: a
//! pin is set up by read-modify-writes of its port's registers, and the
//! M4 configuring its UART's pins while the M7 configures another pin of
//! the same port could lose one of the two writes. The M4 touches no pin
//! before the M7 says it is done with its own set-up.

use core::sync::atomic::{AtomicU32, Ordering, fence};

/// The M4's alive count.
const M4_ALIVE: usize = 0x3800_0100;
/// The M4's state.
const M4_STATE: usize = 0x3800_0104;
/// The core time's low word.
const TIME_LO: usize = 0x3800_0108;
/// The core time's high word, stored before the low word.
const TIME_HI_FIRST: usize = 0x3800_010C;
/// The core time's high word, stored after the low word.
const TIME_HI_LAST: usize = 0x3800_0110;
/// The M7's peripherals are set up.
const M7_READY: usize = 0x3800_0114;
/// The ready word's value once the M7 is done ("M7OK"); anything else,
/// a retained value from before a reset included, is "not yet".
pub const M7_READY_MAGIC: u32 = 0x4D37_4F4B;
/// Attempts at a consistent pair before the last one read is returned.
#[cfg_attr(
    not(oxi_core_time_shared),
    allow(dead_code, reason = "read by the image without the control loop")
)]
const READ_ATTEMPTS: u32 = 4;

/// What the M4 image got to (the word at `0x38000104`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum M4State {
    /// Not started, or started its HAL only.
    Starting = 0,
    /// Waiting for the M7 to format the region.
    Waiting = 1,
    /// Attached to the region; its tasks run.
    Running = 2,
    /// The region was never formatted within the wait: no topic.
    NoRegion = 3,
    /// The region holds another layout (the images were built from
    /// different manifests or types): no topic.
    WrongLayout = 4,
    /// Attached, but the board image gives no port with the GPS role.
    NoPort = 5,
    /// Attached; waiting for the M7 to finish its set-up (the ready word).
    WaitingM7 = 6,
}

impl M4State {
    /// The state of a word (an unknown value reads as `Starting`).
    #[must_use]
    pub const fn from_word(w: u32) -> Self {
        match w {
            1 => Self::Waiting,
            2 => Self::Running,
            3 => Self::NoRegion,
            4 => Self::WrongLayout,
            5 => Self::NoPort,
            6 => Self::WaitingM7,
            _ => Self::Starting,
        }
    }

    /// For the status line.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Starting => "start",
            Self::Waiting => "wait",
            Self::Running => "run",
            Self::NoRegion => "no region",
            Self::WrongLayout => "layout",
            Self::NoPort => "no port",
            Self::WaitingM7 => "wait m7",
        }
    }
}

fn word(at: usize) -> &'static AtomicU32 {
    // SAFETY: `at` is one of this module's addresses: word-aligned, inside
    // the shared region (SRAM4), which both images map and neither links
    // anything into past embassy's `SharedData` (`.oxi_shared`, under
    // 0x100 bytes); the region is always readable and writable, and every
    // access is atomic, so a shared reference is sound.
    unsafe { &*(at as *const AtomicU32) }
}

/// The M4's alive count.
#[must_use]
pub fn m4_alive() -> u32 {
    word(M4_ALIVE).load(Ordering::Relaxed)
}

/// Sets the M4's alive count (the M7 zeroes it before the release; the
/// M4 counts).
pub fn set_m4_alive(n: u32) {
    word(M4_ALIVE).store(n, Ordering::Relaxed);
}

/// The M4's state.
#[must_use]
pub fn m4_state() -> M4State {
    M4State::from_word(word(M4_STATE).load(Ordering::Relaxed))
}

/// Sets the M4's state.
pub fn set_m4_state(s: M4State) {
    word(M4_STATE).store(s as u32, Ordering::Relaxed);
}

/// Clears the ready word (the M7, before it releases the M4).
pub fn clear_m7_ready() {
    word(M7_READY).store(0, Ordering::Relaxed);
}

/// Says the M7's set-up of its peripherals is over (the M7, once).
pub fn set_m7_ready() {
    word(M7_READY).store(M7_READY_MAGIC, Ordering::Release);
}

/// The M7 is done with its set-up.
#[cfg_attr(
    not(oxi_core_time_shared),
    allow(dead_code, reason = "read by the image without the control loop")
)]
#[must_use]
pub fn m7_ready() -> bool {
    word(M7_READY).load(Ordering::Acquire) == M7_READY_MAGIC
}

/// Publishes the core time (the M7's control step, once per step).
#[inline]
#[allow(clippy::cast_possible_truncation, reason = "split into its two words")]
pub fn write_core_time(us: u64) {
    let (hi, lo) = ((us >> 32) as u32, us as u32);
    word(TIME_HI_FIRST).store(hi, Ordering::Relaxed);
    fence(Ordering::Release);
    word(TIME_LO).store(lo, Ordering::Relaxed);
    word(TIME_HI_LAST).store(hi, Ordering::Release);
}

/// The core time the M7 last published (0 before its first step).
#[cfg_attr(
    not(oxi_core_time_shared),
    allow(dead_code, reason = "read by the image without the control loop")
)]
#[must_use]
pub fn core_time_us() -> u64 {
    let mut us = 0;
    for _ in 0..READ_ATTEMPTS {
        let hi = word(TIME_HI_LAST).load(Ordering::Acquire);
        let lo = word(TIME_LO).load(Ordering::Relaxed);
        fence(Ordering::Acquire);
        let first = word(TIME_HI_FIRST).load(Ordering::Relaxed);
        us = (u64::from(hi) << 32) | u64::from(lo);
        if first == hi {
            break;
        }
    }
    us
}
