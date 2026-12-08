// SPDX-License-Identifier: BSD-3-Clause
//! The chip's unique id: the STM32's 96-bit device id.

/// The 12 bytes of the device id.
#[must_use]
pub fn uid() -> [u8; 12] {
    embassy_stm32::uid::uid()
}
