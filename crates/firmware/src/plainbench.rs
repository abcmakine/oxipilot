// SPDX-License-Identifier: BSD-3-Clause
//! Cycle cost of the bus lanes on the board (feature `plain-bench`, off by
//! default; ADR-0031 "the safe cell"): `Local` and `Smp` publish and
//! latest, for a Vec3 and for the core's `Outputs`.
//!
//! Run once at boot right after [`crate::bench::run`] and in the same way:
//! from `main`, before the control timer starts (never in the control
//! interrupt), with the DWT cycle counter that `bench::run` has enabled
//! and without masking interrupts (the estimator bench does not either).
//! Each case is timed [`REPS`] times; the minimum and the median are kept,
//! net of the cost of reading the counter twice. The 1 Hz STATUSTEXT
//! rotation gets [`LINES`] more slots at its end, one line each:
//!
//! `plain <vec3|outputs> <local|smp> pub <min>/<median> lat <min>/<median>`
//!
//! in CPU cycles (168 per µs). Nothing here is board-specific.

use core::hint::black_box;
use core::sync::atomic::{AtomicU32, Ordering};

use core_types::{Outputs, Vec3};
use cortex_m::peripheral::DWT;
use oxi_bus::{Smp, Topic};

/// Repetitions per case (odd, so the median is one sample).
pub const REPS: usize = 301;

/// Lines in the report.
pub const LINES: u32 = 4;

static VEC3_LOCAL: Topic<Vec3, 2> = Topic::new();
static VEC3_SMP: Topic<Vec3, 2, Smp> = Topic::new();
static OUTPUTS_LOCAL: Topic<Outputs, 2> = Topic::new();
static OUTPUTS_SMP: Topic<Outputs, 2, Smp> = Topic::new();

/// Per line: publish min, publish median, latest min, latest median.
static RESULT: [[AtomicU32; 4]; LINES as usize] =
    [const { [const { AtomicU32::new(0) }; 4] }; LINES as usize];

/// Times `f` [`REPS`] times; (minimum, median) in cycles, less `overhead`.
fn time(overhead: u32, mut f: impl FnMut()) -> (u32, u32) {
    let mut s = [0u32; REPS];
    for v in &mut s {
        let c0 = DWT::cycle_count();
        f();
        *v = DWT::cycle_count().wrapping_sub(c0).saturating_sub(overhead);
    }
    s.sort_unstable();
    let min = s.first().copied().unwrap_or(0);
    let median = s.get(REPS / 2).copied().unwrap_or(0);
    (min, median)
}

/// Publish and latest of one topic; `msg` is published once first so that
/// latest has a message to return.
fn case<T: Copy>(
    overhead: u32,
    msg: T,
    publish: impl Fn(T),
    latest: impl Fn() -> Option<T>,
) -> [u32; 4] {
    publish(msg);
    let (pub_min, pub_med) = time(overhead, || publish(*black_box(&msg)));
    let (lat_min, lat_med) = time(overhead, || {
        let _ = black_box(latest());
    });
    [pub_min, pub_med, lat_min, lat_med]
}

/// Measures and keeps the result for [`text`]. A few tens of ms.
pub fn run() {
    let (overhead, _) = time(0, || {});
    let v = Vec3::new(0.1, -0.2, 9.8);
    let o = Outputs::default();
    let lines = [
        case(
            overhead,
            v,
            |m| VEC3_LOCAL.publish(m),
            || VEC3_LOCAL.latest(),
        ),
        case(overhead, v, |m| VEC3_SMP.publish(m), || VEC3_SMP.latest()),
        case(
            overhead,
            o,
            |m| OUTPUTS_LOCAL.publish(m),
            || OUTPUTS_LOCAL.latest(),
        ),
        case(
            overhead,
            o,
            |m| OUTPUTS_SMP.publish(m),
            || OUTPUTS_SMP.latest(),
        ),
    ];
    for (slots, values) in RESULT.iter().zip(lines) {
        for (slot, v) in slots.iter().zip(values) {
            slot.store(v, Ordering::Relaxed);
        }
    }
}

/// Report line `line` (taken modulo [`LINES`]).
pub fn text(t: &mut impl core::fmt::Write, line: u32) {
    const NAMES: [(&str, &str); LINES as usize] = [
        ("vec3", "local"),
        ("vec3", "smp"),
        ("outputs", "local"),
        ("outputs", "smp"),
    ];
    let i = (line % LINES) as usize;
    let (Some((msg, lane)), Some(r)) = (NAMES.get(i), RESULT.get(i)) else {
        return;
    };
    let r = |k: usize| r.get(k).map_or(0, |a| a.load(Ordering::Relaxed));
    let _ = write!(
        t,
        "plain {msg} {lane} pub {}/{} lat {}/{}",
        r(0),
        r(1),
        r(2),
        r(3)
    );
}
