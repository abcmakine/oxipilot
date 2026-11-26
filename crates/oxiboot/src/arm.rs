// SPDX-License-Identifier: BSD-3-Clause
//! The hand-over's two chip-side parts, the same for every Cortex-M4 and
//! M7 family (ADR-0042, "OB4b notes"): running a plan from
//! [`oxiboot::handover`] and the last core steps before the firmware's
//! reset vector. A family file calls [`hand_over`] with its plan.

use core::ptr::{read_volatile, write_volatile};

use oxiboot::check::Entry;
use oxiboot::handover::{self, Op};

/// Masks interrupts, runs [`handover::sequence`] with the family's plan,
/// then [`start`]s the firmware at `e`.
pub fn hand_over(family: &'static [Op], e: Entry) -> ! {
    cortex_m::interrupt::disable();
    for part in handover::sequence(family) {
        run(part);
    }
    start(e)
}

fn run(plan: &[Op]) {
    for op in plan {
        match *op {
            Op::Write { addr, value } => put(addr, value),
            Op::Fill { addr, words, value } => {
                for i in 0..u32::from(words) {
                    put(addr + 4 * i, value);
                }
            }
            Op::Modify { addr, clear, set } => put(addr, (get(addr) & !clear) | set),
            Op::Wait { addr, mask, want } => while get(addr) & mask != want {},
        }
    }
    cortex_m::asm::dsb();
}

fn get(addr: u32) -> u32 {
    // SAFETY: every address in a hand-over plan is an aligned 32-bit
    // register of the core's system control space or of the family's
    // peripherals (host test `every_address_is_aligned_and_in_core_or_
    // peripheral_space`), always mapped; reading it has no side effect
    // the plan does not intend.
    unsafe { read_volatile(addr as *const u32) }
}

fn put(addr: u32, value: u32) {
    // SAFETY: as in `get`; the values are the reference manual's reset
    // values or clear/reset commands, written with interrupts masked and
    // nothing else running, in the order the host tests check.
    unsafe { write_volatile(addr as *mut u32, value) }
}

/// The last steps, as a reset leaves the core: VTOR at the firmware's
/// table, BASEPRI 0, CONTROL 0 (privileged, main stack, no FP context),
/// MSP from the table, FAULTMASK and PRIMASK clear, then the reset vector.
/// One asm block, so no compiler code (and no stack) sits between them.
fn start(e: Entry) -> ! {
    // SAFETY: `e` passed `check::firmware`: its vector table is in slot A
    // on the table's alignment, `sp` inside RAM, `reset` a Thumb address
    // inside the firmware. Every interrupt line is disabled and cleared and
    // SysTick and PendSV are not pending (the plans above), so unmasking
    // takes nothing before the firmware's first instruction. Clearing
    // CONTROL.SPSEL switches to the main stack, which is set at once; the
    // block uses no stack and never returns.
    unsafe {
        core::arch::asm!(
            "str {vt}, [{vtor}]",
            "dsb",
            "isb",
            "msr BASEPRI, {z}",
            "msr CONTROL, {z}",
            "isb",
            "msr MSP, {sp}",
            "cpsie f",
            "cpsie i",
            "bx {rv}",
            vt = in(reg) e.vtor,
            vtor = in(reg) handover::SCB_VTOR,
            z = in(reg) 0u32,
            sp = in(reg) e.sp,
            rv = in(reg) e.reset,
            options(noreturn, nostack),
        )
    }
}
