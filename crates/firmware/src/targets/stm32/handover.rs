// SPDX-License-Identifier: BSD-3-Clause
//! Core state at reset entry (ADR-0033 "BC7g notes", DL229).
//!
//! The firmware starts after a bootloader (OxiBoot, or one the board
//! keeps), and a bootloader need not hand the core over as a reset would.
//! Measured on the Cube Orange on 2026-11-26, its shipped bootloader
//! enters the firmware with:
//!
//! - `CONTROL.SPSEL` set: thread mode runs on the *process* stack, which
//!   is the bootloader's own and lies in memory the firmware links its
//!   data into. The firmware's stack region was never used.
//! - `BASEPRI` 0x20 and `PRIMASK` 1: every interrupt masked.
//! - `CONTROL.FPCA` set, interrupts of the bootloader still enabled in
//!   the NVIC, one of them pending.
//!
//! So the very first instructions put the core where a reset puts it:
//! main stack, privileged, no floating-point context, no interrupt
//! enabled or pending in the NVIC, SysTick off. Interrupts stay masked
//! (`PRIMASK`) until [`finish`], which `main` calls once the vector
//! table is the firmware's. After a plain reset all of this is a no-op.
//!
//! Last, it fills the CPU-only statics the link put outside `.data` and
//! `.bss` (the MCU table's CPU-only region, `build.rs`) before any Rust
//! code runs: the ones with an initial value copied from their image in
//! flash, the rest zeroed. cortex-m-rt does only `.data` and `.bss`.

core::arch::global_asm!(
    ".section .text.__pre_init, \"ax\"",
    ".global __pre_init",
    ".type __pre_init, %function",
    ".thumb_func",
    "__pre_init:",
    // Mask first; nothing below may be interrupted.
    "cpsid i",
    "movs r0, #0",
    "msr BASEPRI, r0",
    // Main stack, privileged thread mode, no FP context to preserve.
    "msr CONTROL, r0",
    "isb",
    "ldr r0, =_stack_start",
    "mov sp, r0",
    // SysTick off, its pending bit cleared (ICSR.PENDSTCLR, PENDSVCLR).
    "ldr r1, =0xE000E010",
    "movs r0, #0",
    "str r0, [r1]",
    "ldr r1, =0xE000ED04",
    "ldr r0, =0x0A000000",
    "str r0, [r1]",
    // NVIC: disable and un-pend all 8 x 32 lines (writes to lines the
    // chip does not have are ignored).
    "ldr r1, =0xE000E180",
    "ldr r2, =0xE000E280",
    "mov r0, #-1",
    "movs r3, #8",
    "1:",
    "str r0, [r1], #4",
    "str r0, [r2], #4",
    "subs r3, #1",
    "bne 1b",
    // The CPU-only statics with an initial value (the MCU table's
    // CPU-only region, DL-new: the F405's CCM RAM) copied from their
    // image in flash, as cortex-m-rt does `.data` right after this
    // returns. All three bounds are word aligned (build.rs); on a chip
    // without such a region the two ends are equal: nothing copied.
    "ldr r1, =__soxi_cpu_data",
    "ldr r2, =__eoxi_cpu_data",
    "ldr r3, =__sioxi_cpu_data",
    "4:",
    "cmp r1, r2",
    "bhs 5f",
    "ldr r0, [r3], #4",
    "str r0, [r1], #4",
    "b 4b",
    "5:",
    // The all-zero CPU-only statics (DL401) to zero, as cortex-m-rt does
    // `.bss`. Both bounds are word aligned; equal without such a region.
    "ldr r1, =__soxi_cpu_bss",
    "ldr r2, =__eoxi_cpu_bss",
    "movs r0, #0",
    "2:",
    "cmp r1, r2",
    "bhs 3f",
    "str r0, [r1], #4",
    "b 2b",
    "3:",
    "bx lr",
    ".ltorg",
    ".size __pre_init, . - __pre_init",
);

/// Call in `main` once `VTOR` is the firmware's: lets interrupts through
/// again. None is enabled in the NVIC at this point (see the module note),
/// so nothing fires until a driver enables its own.
pub fn finish() {
    // SAFETY: the vector table is the firmware's and no interrupt is
    // enabled in the NVIC; no critical section is held this early.
    unsafe { cortex_m::interrupt::enable() };
}
