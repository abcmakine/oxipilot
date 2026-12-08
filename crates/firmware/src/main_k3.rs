// SPDX-License-Identifier: BSD-3-Clause
//! Oxipilot firmware for the TI K3 family (ADR-0059): the flight controller
//! on the AM67A's MAIN R5F, started by Linux through remoteproc.
//!
//! This is the K3 build's crate root, beside `main.rs` (the STM32 one), as
//! the family's other `_k3` files will be. It is built from
//! `crates/firmware-k3/Cargo.toml` (ADR-0059 Decision 5): that manifest
//! carries the `embassy-k3` git dependency, so the STM32 builds never
//! resolve it.
//!
//! Stage K1 (this file): the image builds for `armv7r-none-eabihf` with the
//! platform layer's K3 family and the core's step linked in, starts, writes
//! its boot line to the remoteproc trace buffer and parks, answering
//! Linux's stop request. Nothing else runs. What the stages add:
//! - todo(K2): the control loop (`PeriodicTimer` at the image's `loop_hz`,
//!   VIM priority 0, a plain `fn()` calling `Autopilot::step`), the clock
//!   (`gtc::now_us`), the watchdog with its motor trip, the EPWM outputs,
//!   the MAVLink link over RPMsg (`Transport::Rpmsg`) and the board image;
//! - todo(K3): the sensors on the image's SPI (ICM-20948, AK09916,
//!   LPS22DF) with the board rotation;
//! - todo(K4): RC (CRSF), the parameter service, the uid, the RNG seed;
//! - todo(K6): the log to a Linux file.
#![no_std]
#![no_main]

use core_autopilot::Autopilot;
use core_types::{Inputs, Outputs, Timestamp};
use embassy_k3::{gtc, println, remoteproc};

/// The firmware's version (this crate's `version`).
const VERSION: &str = env!("CARGO_PKG_VERSION");

#[aarch32_rt::entry]
fn main() -> ! {
    let _p = embassy_k3::init(embassy_k3::Config::default());
    println!("Oxipilot {VERSION} (K3, stage K1): image runs, the loop does not yet");

    // The core's step is linked into the image (its size is the K3
    // family's, ADR-0059 stage K1) but not called before stage K2.
    let step: fn(&mut Autopilot, Timestamp, &Inputs<'_>) -> Outputs = Autopilot::step;
    core::hint::black_box(step);

    // Park: no interrupt here needs the CPU, but Linux's stop request
    // comes through the mailbox, which embassy-k3 answers in `poll`.
    let mut next = gtc::now();
    loop {
        next = next.saturating_add(embassy_k3::chip::GTC_HZ);
        while gtc::now() < next {
            remoteproc::poll();
        }
    }
}
