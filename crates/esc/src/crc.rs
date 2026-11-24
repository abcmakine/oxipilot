// SPDX-License-Identifier: BSD-3-Clause
//! CRC-16/ARC: polynomial 0x8005 reflected (0xA001), initial value 0, no
//! final XOR. The bootloaders send it after a request or a read reply, low
//! byte first.

/// Adds `byte` to a running CRC.
#[must_use]
pub const fn update(mut crc: u16, byte: u8) -> u16 {
    crc ^= byte as u16;
    let mut i = 0;
    while i < 8 {
        crc = if crc & 1 != 0 {
            (crc >> 1) ^ 0xA001
        } else {
            crc >> 1
        };
        i += 1;
    }
    crc
}

/// CRC-16/ARC of `data`.
#[must_use]
pub const fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0;
    let mut i = 0;
    while i < data.len() {
        crc = update(crc, data[i]);
        i += 1;
    }
    crc
}
