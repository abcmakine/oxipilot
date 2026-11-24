// SPDX-License-Identifier: BSD-3-Clause
//! Register access shared by the table-driven modules (ADR-0033 BC7d):
//! the addresses come from the MCU table (`crate::family`), never from
//! the source.

use core::ptr::{read_volatile, write_volatile};

use crate::family::Instance;

/// Reads a 32-bit register.
///
/// # Safety
/// `addr` is a peripheral register of this MCU (from the MCU table).
#[inline]
pub(crate) unsafe fn rd(addr: usize) -> u32 {
    // SAFETY: the caller's contract.
    unsafe { read_volatile(addr as *const u32) }
}

/// Writes a 32-bit register.
///
/// # Safety
/// As [`rd`]; the value is one the register's owner means.
#[inline]
pub(crate) unsafe fn wr(addr: usize, v: u32) {
    // SAFETY: the caller's contract.
    unsafe { write_volatile(addr as *mut u32, v) }
}

/// Sets one bit of a register (read-modify-write).
///
/// # Safety
/// As [`rd`]; nothing else writes the register at the same time (boot,
/// or a register only this layer writes).
#[inline]
pub(crate) unsafe fn set_bit(addr: usize, bit: u32) {
    // SAFETY: the caller's contract.
    unsafe { wr(addr, rd(addr) | (1 << (bit & 31))) }
}

/// Instance `n` of a table array (`None`: not in the table).
pub(crate) fn instance<const N: usize>(table: &[Option<Instance>; N], n: u8) -> Option<Instance> {
    table.get(usize::from(n)).copied().flatten()
}

/// Turns the instance's clock on.
pub(crate) fn enable(i: &Instance) {
    // SAFETY: the RCC enable register and bit of this instance (MCU
    // table), set before the instance is configured.
    unsafe { set_bit(i.enable, u32::from(i.bit)) };
}
