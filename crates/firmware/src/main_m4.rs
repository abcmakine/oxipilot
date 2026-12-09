// SPDX-License-Identifier: BSD-3-Clause
//! The Cortex-M4 image of a two-core STM32H7 (ADR-0031 P8, ADR-0033 BC8),
//! built from `crates/firmware-m4/Cargo.toml` (chip feature `-cm4`).
//!
//! Stage P8a: the M7 releases this core after its `init_primary`
//! (`dual_core.rs`); here the HAL takes the clocks the M7 set up
//! (`init_secondary`, embassy's `SharedData` at the same address in both
//! images), then the core counts at the shared alive word, which the M7
//! shows in a status line. No peripheral is touched. What the stages add:
//! - todo(P8b): the `Shm` topics in the shared region, the HSEM doorbell,
//!   the M7's MPU marking the region non-cacheable.
//! - todo(P8c): the link and the log on this core (the owner's decision 2
//!   of ADR-0031), placed by the board's `[placement]`.
//! - todo(P8d): GNSS, compass and barometer here (ADR-0033 BC8).
#![no_std]
#![no_main]

use core::mem::MaybeUninit;
use core::ptr::{read_volatile, write_volatile};

use cortex_m_rt::entry;
use embassy_stm32::SharedData;

// SAFETY: one linker-defined symbol, the shared region's start; only read
// through a shared reference to `MaybeUninit` (no assumption on its bytes).
unsafe extern "C" {
    /// Embassy's record shared by the two cores' HALs, written by the M7's
    /// `init_primary`. A linker symbol at the shared region's start
    /// (`crates/firmware-m4/build.rs`), not a `static` of this image: an
    /// uninitialised static that this image never writes lets the compiler
    /// assume its contents, and the wait for the M7 was folded into an
    /// endless loop (P8a, 2026-12-09).
    static OXI_SHARED_DATA: MaybeUninit<SharedData>;
}

/// The alive word the M7 reads (`dual_core::M4_ALIVE`, the same address).
const M4_ALIVE: usize = 0x3800_0100;

/// Cycles between two counts (the M4 runs at half the M7's 400 MHz:
/// about 1 ms).
const TICK_CYCLES: u32 = 200_000;

#[entry]
fn main() -> ! {
    // SAFETY: the symbol is the shared region's first bytes, mapped in
    // both images and reserved for `SharedData` in the M7's link.
    let _p = embassy_stm32::init_secondary(unsafe { &*core::ptr::addr_of!(OXI_SHARED_DATA) });
    let alive = M4_ALIVE as *mut u32;
    loop {
        // SAFETY: the alive word lies in the shared region, outside every
        // section of both images; only this core writes it after the
        // release, the M7 only reads it.
        unsafe { write_volatile(alive, read_volatile(alive).wrapping_add(1)) };
        cortex_m::asm::delay(TICK_CYCLES);
    }
}

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    // The M4 has no watchdog of its own here: it stops counting, which the
    // M7's status line shows.
    cortex_m::interrupt::disable();
    loop {
        cortex_m::asm::nop();
    }
}
