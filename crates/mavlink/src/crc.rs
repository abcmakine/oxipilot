// SPDX-License-Identifier: BSD-3-Clause
//! The frame checksum: CRC-16/MCRF4XX and the `CRC_EXTRA` byte.
/// Adds a byte to the CRC-16/MCRF4XX.
#[must_use]
#[allow(
    clippy::cast_possible_truncation,
    reason = "the algorithm uses the low byte"
)]
pub const fn crc_accumulate(b: u8, crc: u16) -> u16 {
    let mut tmp = b ^ (crc as u8);
    tmp ^= tmp << 4;
    (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4)
}

/// The CRC of a byte sequence (initial value `0xFFFF`).
#[must_use]
pub fn crc(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |c, &b| crc_accumulate(b, c))
}

/// `CRC_EXTRA` from a message definition (the algorithm in the specification).
///
/// `fields`: the fields in wire order (decreasing by size; extensions
/// excluded), `(C type, name, array length; 0 = not an array)`.
#[must_use]
pub fn crc_extra(name: &str, fields: &[(&str, &str, u8)]) -> u8 {
    let mut c = 0xFFFF;
    for b in name.bytes().chain(core::iter::once(b' ')) {
        c = crc_accumulate(b, c);
    }
    for (ty, field, arr) in fields {
        for b in ty.bytes().chain(core::iter::once(b' ')) {
            c = crc_accumulate(b, c);
        }
        for b in field.bytes().chain(core::iter::once(b' ')) {
            c = crc_accumulate(b, c);
        }
        if *arr > 0 {
            c = crc_accumulate(*arr, c);
        }
    }
    let [lo, hi] = c.to_le_bytes();
    lo ^ hi
}
