// SPDX-License-Identifier: BSD-3-Clause
//! DShot of the K3 family (ADR-0059 Decision 12): absent until stage K5
//! (DShot300 on the EPWM modules). The STM32 surface with no output: a
//! board file of the family gives its motors PWM or OneShot, and a DShot
//! group gets no line.

use crate::gpio::Pin;

/// Most motor outputs (the STM32's bound).
pub const MAX_MOTORS: usize = 8;

/// DShot outputs: none on this family yet.
pub struct Dshot {
    _private: (),
}

impl Dshot {
    /// No line is set up (stage K5).
    #[must_use]
    pub fn new(_pins: &[Pin], _bit_rate: u32) -> Self {
        Self { _private: () }
    }

    /// Number of motors driven: none.
    #[must_use]
    pub const fn len(&self) -> usize {
        0
    }

    /// No motors.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        true
    }

    /// Never bidirectional: the family has no reply capture
    /// (`oxi_dshot_capture` unset), so there is no `enable_bidirectional`.
    #[must_use]
    pub const fn is_bidirectional(&self) -> bool {
        false
    }

    /// Nothing is sent; no cycles spent.
    pub fn send(&mut self, _frames: &[u16]) -> u32 {
        0
    }
}
