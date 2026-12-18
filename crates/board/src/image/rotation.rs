// SPDX-License-Identifier: BSD-3-Clause
//! Mounting rotation codes and their application to a chip vector.

/// Mounting rotations in image order (Betaflight's `sensor_align_e` minus one).
#[must_use]
pub fn rotation_code(r: crate::Rotation) -> u8 {
    use crate::Rotation as R;
    match r {
        R::Cw0 => 0,
        R::Cw90 => 1,
        R::Cw180 => 2,
        R::Cw270 => 3,
        R::Cw0Flip => 4,
        R::Cw90Flip => 5,
        R::Cw180Flip => 6,
        R::Cw270Flip => 7,
    }
}

/// Applies a mounting rotation code to a chip vector `[x, y, z]`, in the
/// chip's own z-up frame. Each code means exactly what the Betaflight
/// alignment of the same name means:
///
/// | code | name | result |
/// |---|---|---|
/// | 0 | `cw0` | `( x,  y,  z)` |
/// | 1 | `cw90` | `( y, -x,  z)` |
/// | 2 | `cw180` | `(-x, -y,  z)` |
/// | 3 | `cw270` | `(-y,  x,  z)` |
/// | 4 | `cw0_flip` | `(-x,  y, -z)` |
/// | 5 | `cw90_flip` | `( y,  x, -z)` |
/// | 6 | `cw180_flip` | `( x, -y, -z)` |
/// | 7 | `cw270_flip` | `(-y, -x, -z)` |
///
/// The `_flip` codes are the plain ones after a 180 degree turn about y
/// (the chip upside down). An unknown code leaves the vector unchanged.
#[must_use]
pub fn mount_rotation(code: u8, v: [f32; 3]) -> [f32; 3] {
    let [x, y, z] = v;
    match code {
        1 => [y, -x, z],
        2 => [-x, -y, z],
        3 => [-y, x, z],
        4 => [-x, y, -z],
        5 => [y, x, -z],
        6 => [x, -y, -z],
        7 => [-y, -x, -z],
        _ => v,
    }
}

#[cfg(test)]
mod tests;
