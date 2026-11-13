// SPDX-License-Identifier: GPL-3.0-or-later
//! The board image in flash and sensor mounting rotation.
//!
//! Flash layout (STM32F405, 1 MB): firmware in sectors 0-9 (768 KB),
//! parameters in sector 10, the board image in sector 11. Flashing a new
//! board image there changes the board without rebuilding the firmware
//! (ADR-0008).

use core_types::Vec3;
use oxi_board::image::{BoardImage, ImageError};

/// Start of flash sector 11, where the board image lives.
pub const IMAGE_ADDR: usize = 0x080E_0000;
/// Bytes read for decoding (images are a few hundred bytes).
pub const IMAGE_MAX: usize = 2048;
/// Start of flash sector 10 (parameter storage).
pub const PARAMS_ADDR: usize = 0x080C_0000;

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

/// Applies a board-image rotation code (see `oxi_board::image::rotation_code`)
/// to a sensor vector, giving the vehicle body frame.
#[must_use]
pub fn rotate(code: u8, v: Vec3) -> Vec3 {
    let yawed = |v: Vec3, k: u8| match k {
        1 => Vec3::new(-v.y, v.x, v.z),
        2 => Vec3::new(-v.x, -v.y, v.z),
        3 => Vec3::new(v.y, -v.x, v.z),
        _ => v,
    };
    match code {
        0..=3 => yawed(v, code),
        4..=7 => yawed(Vec3::new(v.x, -v.y, -v.z), code - 4),
        _ => v,
    }
}
