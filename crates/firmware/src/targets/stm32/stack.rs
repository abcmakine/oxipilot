// SPDX-License-Identifier: BSD-3-Clause
//! The stack's high-water mark (DL-new): how deep the main stack has ever
//! been since boot, so the `size` gate's `STACK_MIN_B` (a guess until now,
//! `tools/sizecheck`) can be set from a measured worst case.
//!
//! cortex-m-rt paints the whole stack region, `_stack_end` (the end of
//! static RAM, or the stack region's origin on the H7) up to `_stack_start`
//! (the initial stack pointer), with [`PAINT`] at reset, before `.data` is
//! copied and before any Rust code runs (its feature `paint-stack`,
//! `Cargo.toml`). The stack grows down from `_stack_start`; a word it has
//! ever reached no longer holds the paint. The lowest such word is the
//! deepest use.
//!
//! The scan is the [`task`] on the I/O executor, never the control
//! interrupt (ADR-0002, ADR-0026): every [`WAKE_MS`] it reads at most
//! [`WORDS_PER_WAKE`] words, upward from `_stack_end`, and stops at the
//! first word that is not paint or at the mark the last pass found. A pass
//! ends there, publishes [`PEAK`] and starts again at the bottom; later
//! passes only read below the mark, as the stack's paint never comes back.
//! A word the program happens to write with the paint value reads as
//! untouched: the mark can be low by that word, never high.
//!
//! The link shows the figure in its rotation and once when it grows
//! (`link.rs`, [`text`]).

use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, Ordering};

use oxi_mavlink::{StatusText, Text50, severity};

use crate::telemetry::TextBuf;

// SAFETY: both symbols are defined by the link (cortex-m-rt's `link.x` and
// the generated `memory.x`) as addresses; only their addresses are taken,
// never their contents read through them, so `safe` declares nothing a
// caller could misuse.
unsafe extern "C" {
    /// The stack's lowest address (cortex-m-rt's linker script, or
    /// `memory.x` when the stack has a region of its own).
    safe static _stack_end: u32;
    /// The stack's top: the initial stack pointer (`memory.x`).
    safe static _stack_start: u32;
}

/// What cortex-m-rt paints the stack with.
const PAINT: u32 = cortex_m_rt::STACK_PAINT_VALUE;
/// The most words one wake reads: 1 KiB, a few microseconds.
const WORDS_PER_WAKE: usize = 256;
/// How often the task wakes. A pass over 32 KiB of untouched stack takes
/// 32 wakes, about three seconds.
const WAKE_MS: u64 = 100;
/// Free room under which the stack line is a warning, bytes.
const WARN_ROOM_B: u32 = 2048;

/// The deepest stack use found, bytes; 0 until the first pass ends. One
/// writer (the [`task`]), read by the links.
static PEAK: AtomicU32 = AtomicU32::new(0);

/// The stack's bounds: its lowest address and its top.
fn bounds() -> (usize, usize) {
    (
        (&raw const _stack_end) as usize,
        (&raw const _stack_start) as usize,
    )
}

/// The stack's size, bytes: what the link reports the peak against.
fn room() -> u32 {
    let (bottom, top) = bounds();
    u32::try_from(top.saturating_sub(bottom)).unwrap_or(u32::MAX)
}

/// The deepest stack use found so far, bytes (`None` before the first
/// pass has ended).
pub(crate) fn peak() -> Option<u32> {
    match PEAK.load(Ordering::Relaxed) {
        0 => None,
        p => Some(p),
    }
}

/// One stack word, read without forming a reference.
fn word(addr: usize) -> u32 {
    let p = core::ptr::with_exposed_provenance::<u32>(addr);
    // SAFETY: `addr` is a 4-aligned address in `[_stack_end, _stack_start)`
    // ([`Scan::step`] keeps it there; both symbols are 4-aligned, cortex-m-rt
    // asserts it), which is RAM the MCU always maps. The read is volatile and
    // one word wide (a single LDR, atomic on Cortex-M): a word the control
    // interrupt's stack frame writes at the same time reads as its old or
    // its new value, both of which the scan handles. Nothing is written.
    unsafe { core::ptr::read_volatile(p) }
}

/// The scan's position (see the module text).
struct Scan {
    bottom: usize,
    cursor: usize,
    /// The lowest word found touched; the top while none is.
    mark: usize,
}

impl Scan {
    /// Reads at most `budget` words; the mark when a pass ends.
    fn step(&mut self, budget: usize) -> Option<usize> {
        for _ in 0..budget {
            if self.cursor >= self.mark || word(self.cursor) != PAINT {
                self.mark = self.cursor.min(self.mark);
                self.cursor = self.bottom;
                return Some(self.mark);
            }
            self.cursor += 4;
        }
        None
    }
}

/// Measures the stack's high-water mark, forever, on the I/O executor.
#[embassy_executor::task]
pub(crate) async fn task() -> ! {
    let (bottom, top) = bounds();
    let mut scan = Scan {
        bottom,
        cursor: bottom,
        mark: top,
    };
    loop {
        if let Some(mark) = scan.step(WORDS_PER_WAKE) {
            let used = u32::try_from(top - mark).unwrap_or(u32::MAX);
            PEAK.store(used.max(1), Ordering::Relaxed);
        }
        embassy_time::Timer::after_millis(WAKE_MS).await;
    }
}

/// The stack line: "stack peak 12345 B of 40444 B, 28099 B free" (at most
/// 48 characters), a warning when less than [`WARN_ROOM_B`] is left.
pub(crate) fn text() -> StatusText {
    let mut t = TextBuf { b: [0; 50], n: 0 };
    let room = room();
    let sev = match peak() {
        Some(p) => {
            let free = room.saturating_sub(p);
            let _ = write!(t, "stack peak {p} B of {room} B, {free} B free");
            if free < WARN_ROOM_B {
                severity::WARNING
            } else {
                severity::INFO
            }
        }
        None => {
            let _ = write!(t, "stack peak: measuring, {room} B");
            severity::INFO
        }
    };
    StatusText {
        severity: sev,
        text: Text50(t.b),
    }
}

/// The stack line once the peak has grown past `told` (the last peak a
/// link sent); `told` takes the new peak.
pub(crate) fn new_peak(told: &mut u32) -> Option<StatusText> {
    let p = peak()?;
    (p > *told).then(|| {
        *told = p;
        text()
    })
}
