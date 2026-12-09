// SPDX-License-Identifier: BSD-3-Clause
//! An IMU on I2C (TI K3): refused. The K3 platform's I2C bus has no hold
//! against the control interrupt (the H7's `share_with_interrupt`), so a
//! barometer or compass on the same bus could cut into the step's read.
//! The family's one board reads its IMU on SPI.

use oxi_board::image::Bus;
use platform_embassy::i2c::I2cBus;

/// Always `None` (see the module text): the boot code says the IMU's bus.
pub(super) fn bus(_: &Bus) -> Option<I2cBus> {
    None
}
