// SPDX-License-Identifier: BSD-3-Clause
//! The region both images of a two-core H7 map (`[shared]` of the MCU
//! table, ADR-0031 P6 and P8b), as the bus takes it: atomic 32-bit words
//! (`oxi_bus::shm::Region::format` / `attach`). The one `unsafe` step of
//! the `Shm` lane: the address becomes a borrow here, and nowhere else.

use core::sync::atomic::AtomicU32;

/// The `length` bytes from `origin` as `&'static [AtomicU32]`.
///
/// # Safety
/// `origin..origin + length` is the bus's part of the MCU table's
/// `[shared]` region (the generated `topic::shm::ORIGIN` and `LENGTH`):
/// word-aligned RAM that every image maps for the whole run and that no
/// section of any image is linked into, so the only accesses to it are
/// through atomics such as these (each image's bus views, which load and
/// store whole words). Called once per image.
#[must_use]
pub unsafe fn words(origin: usize, length: usize) -> &'static [AtomicU32] {
    // SAFETY: the caller's contract: aligned, mapped for 'static, never
    // touched except as atomics; `AtomicU32` has `u32`'s layout and any
    // bit pattern is a valid value.
    unsafe { core::slice::from_raw_parts(origin as *const AtomicU32, length / 4) }
}
