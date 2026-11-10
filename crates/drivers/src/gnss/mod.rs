// SPDX-License-Identifier: GPL-3.0-or-later
//! GNSS receiver contract (UART byte-stream protocols).

use core_types::{GnssFix, Timestamp};

pub mod ubx;

/// GNSS protocol driver.
///
/// The platform owns the UART (baud rate, DMA) and feeds every received
/// byte to [`push`](Gnss::push). The driver never touches hardware, so it is
/// tested with plain byte arrays.
pub trait Gnss {
    /// Writes the receiver configuration to send once at boot into `out`
    /// and returns its length; `0` if `out` is too small or nothing needs
    /// sending.
    fn configure(&self, out: &mut [u8]) -> usize;

    /// Feeds one received byte; returns a fix when a complete, valid
    /// navigation solution has arrived. `t` is the reception time of the
    /// byte (the platform's best estimate of when the frame ended).
    fn push(&mut self, byte: u8, t: Timestamp) -> Option<GnssFix>;
}
