// SPDX-License-Identifier: BSD-3-Clause
//! The board image in flash and sensor mounting rotation.
//!
//! Flash layout (STM32F405, 1 MB): firmware in sectors 0-8 (640 KB),
//! parameters in sectors 9 and 10 (the MCU table's `[param_store]`,
//! ADR-0034), the board image in sector 11. Flashing a new board image
//! there changes the board without rebuilding the firmware (ADR-0008).

use core_types::Vec3;
use oxi_board::image::{BoardImage, ImageError};

/// Start of flash sector 11, where the board image lives.
pub const IMAGE_ADDR: usize = 0x080E_0000;
/// Bytes read for decoding (images are a few hundred bytes).
pub const IMAGE_MAX: usize = 2048;

/// Reads and decodes the board image from flash.
///
/// # Errors
/// No image (erased flash reads `0xFF`), damaged or foreign image.
pub fn load() -> Result<BoardImage, ImageError> {
    // SAFETY: the range is inside this MCU's on-chip flash, which is always
    // mapped and readable; nothing writes it while the firmware runs.
    let bytes = unsafe { core::slice::from_raw_parts(IMAGE_ADDR as *const u8, IMAGE_MAX) };
    BoardImage::decode(bytes)
}

/// The image's schema-S1 block (ADR-0033): supply, power switches, idle
/// chip selects, the UART receive streams. No image or no block:
/// [`BoardSetup::EMPTY`].
#[cfg(feature = "stm32h7")]
#[must_use]
pub fn setup() -> oxi_board::image::BoardSetup {
    // SAFETY: as in `load`.
    let bytes = unsafe { core::slice::from_raw_parts(IMAGE_ADDR as *const u8, IMAGE_MAX) };
    oxi_board::image::BoardSetup::decode(bytes).unwrap_or(oxi_board::image::BoardSetup::EMPTY)
}

/// Applies a board-image rotation code (see `oxi_board::image::rotation_code`)
/// to a sensor vector, giving the vehicle body frame (FRD: x forward, y
/// right, z down).
///
/// IMU chips report in their own right-handed frame with z out of the top
/// of the package; with the chip's x forward that is forward-left-up. The
/// board file's rotation is the chip's mounting in that z-up frame, each
/// code meaning exactly the Betaflight alignment of the same name
/// (`oxi_board::image::mount_rotation`, tested there against Betaflight's
/// table), so it is applied first; then forward-left-up becomes FRD by
/// turning 180 degrees about x. Without that last step a level board read
/// +1 g on z and the estimator held the vehicle upside down (measured on
/// the GEPRC F405, 2026-11-16, `cw180`).
#[must_use]
pub fn rotate(code: u8, v: Vec3) -> Vec3 {
    let [x, y, z] = oxi_board::image::mount_rotation(code, [v.x, v.y, v.z]);
    Vec3::new(x, -y, -z)
}
