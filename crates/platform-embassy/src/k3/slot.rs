// SPDX-License-Identifier: BSD-3-Clause
//! A controller's driver held for copyable handles (ADR-0059): the K3
//! family's form of the STM32's register-level handles.
//!
//! On the STM32 a UART or SPI handle is a register address and is `Copy`;
//! embassy-k3's drivers are values taken by `&mut`. A [`Slot`] holds one
//! driver in a static and lends it to one user at a time through a
//! try-lock: a second user (an interrupt preempting a transfer) is refused
//! instead of waiting, and no interrupt is masked while a transfer runs, so
//! the control loop's timer is never delayed by a slow write.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

/// One driver, or none until it is started.
pub(crate) struct Slot<T> {
    busy: AtomicBool,
    value: UnsafeCell<Option<T>>,
}

// SAFETY: the value is reached only through `with`, which hands out one
// `&mut` at a time (the `busy` flag, taken with an acquire swap and given
// back with a release store); `T: Send` because the user may be another
// context of the same core.
unsafe impl<T: Send> Sync for Slot<T> {}

impl<T> Slot<T> {
    /// An empty slot.
    pub(crate) const fn new() -> Self {
        Self {
            busy: AtomicBool::new(false),
            value: UnsafeCell::new(None),
        }
    }

    /// Runs `f` on the driver; `None` when the slot is empty or another
    /// user holds it.
    pub(crate) fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        if self.busy.swap(true, Ordering::Acquire) {
            return None;
        }
        // SAFETY: `busy` was false and is now ours: no other reference to
        // the value exists until the store below.
        let r = unsafe { (*self.value.get()).as_mut() }.map(f);
        self.busy.store(false, Ordering::Release);
        r
    }

    /// Puts a started driver in the slot (replacing an earlier one); `false`
    /// when another user holds the slot.
    pub(crate) fn put(&self, value: T) -> bool {
        if self.busy.swap(true, Ordering::Acquire) {
            return false;
        }
        // SAFETY: as in `with`.
        unsafe { *self.value.get() = Some(value) };
        self.busy.store(false, Ordering::Release);
        true
    }
}
