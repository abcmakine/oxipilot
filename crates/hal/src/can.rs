// SPDX-License-Identifier: BSD-3-Clause
//! CAN bus (optional, `can` feature).
//!
//! For DroneCAN/Cyphal peripherals (GNSS, ESC telemetry, air data). For now
//! only classic CAN (8 bytes) is defined; CAN FD will be added when the
//! DroneCAN stack is chosen (Phase 2). The `embedded-can` crate was evaluated,
//! but it is `nb` based and its priority-swapping semantics do not match
//! DroneCAN stacks; the decision will be revisited together with the stack in
//! Phase 2 (ADR-0010).

use crate::error::Error;

/// A classic CAN frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct CanFrame {
    /// Identifier: standard (11 bit) or extended (29 bit).
    pub id: u32,
    /// Whether the identifier is extended. DroneCAN always uses extended.
    pub extended: bool,
    /// Data.
    pub data: [u8; 8],
    /// Valid data length, 0..=8.
    pub len: u8,
}

impl CanFrame {
    /// The data slice (does not panic even if `len` exceeds 8).
    #[must_use]
    pub fn payload(&self) -> &[u8] {
        let n = usize::from(self.len).min(8);
        &self.data[..n]
    }
}

/// A CAN interface. Does not block.
pub trait Can {
    /// Error type (bus-off, buffer full).
    type Error: Error;

    /// Puts the frame in the transmit queue. `Busy` if the queue is full.
    fn transmit(&mut self, frame: &CanFrame) -> Result<(), Self::Error>;

    /// Returns a received frame, if there is one.
    fn receive(&mut self) -> Result<Option<CanFrame>, Self::Error>;
}
