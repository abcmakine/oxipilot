// SPDX-License-Identifier: BSD-3-Clause
//! An IMU on I2C (STM32 H7): the bus is shared with the control interrupt
//! (`TIM6_DAC`), so its other users hold that interrupt off around each
//! transfer (`platform_embassy::i2c::share_with_interrupt`).

use embassy_stm32::pac;
use oxi_board::image::Bus;
use platform_embassy::i2c::I2cBus;

/// The bus the control loop reads the IMU on; `None` when it does not
/// come up.
pub(super) fn bus(bus: &Bus) -> Option<I2cBus> {
    let i2c = I2cBus::init(bus).ok()?;
    platform_embassy::i2c::share_with_interrupt(
        bus.instance,
        cortex_m::interrupt::InterruptNumber::number(pac::Interrupt::TIM6_DAC),
    );
    Some(i2c)
}
