// SPDX-License-Identifier: GPL-3.0-or-later
//! STM32F4 platform layer (F15b).
//!
//! Binding rules (plan §6.1, ADR-0002, ADR-0008):
//! - Embassy's async executor is **only for I/O** (USB, telemetry, logs).
//!   The control loop runs in a timer interrupt and calls
//!   `Autopilot::step()` directly, without `async`/`await`.
//! - Board-specific pins come from the **board image** read at boot, never
//!   from code: GPIO, SPI and chip selects are programmed at register level
//!   from the pin and alternate-function numbers in the image. Only what is
//!   fixed by the MCU itself (USB on PA11/PA12) is wired in code.
#![no_std]

pub mod adc;
pub mod bdshot;
pub mod board;
pub mod dfu;
pub mod dshot;
pub mod gpio;
pub mod i2c;
pub mod onewire;
pub mod param_flash;
pub mod pwm;
pub mod spi;
pub mod uart;
pub mod watchdog;

/// Core clock after `embassy_stm32::init` with the PLL at 168 MHz.
pub const SYSCLK_HZ: u32 = 168_000_000;

/// Busy-waits at least `ns` nanoseconds (sensor timing in the boot
/// sequence; never in the control loop's steady state).
pub fn delay_ns(ns: u32) {
    let cycles = u64::from(ns) * u64::from(SYSCLK_HZ / 1_000_000) / 1000 + 1;
    cortex_m::asm::delay(u32::try_from(cycles).unwrap_or(u32::MAX));
}
