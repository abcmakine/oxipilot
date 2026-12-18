// SPDX-License-Identifier: BSD-3-Clause
//! The image's wire primitives: the decoding error, the protocol and pin
//! codes, the CRC and the byte reader.

use super::NONE;
use super::base::{Dma, Name, PinAf};

/// Decoding error.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ImageError {
    /// Not a board image, or a newer format.
    BadHeader,
    /// Checksum mismatch.
    BadChecksum,
    /// Truncated or inconsistent data.
    BadData,
    /// More entries than this firmware can hold.
    TooMany,
}

/// Output protocols in image order.
#[must_use]
pub fn protocol_code(p: crate::MotorProtocol) -> u8 {
    use crate::MotorProtocol as P;
    match p {
        P::Pwm => 0,
        P::Oneshot125 => 1,
        P::Dshot150 => 2,
        P::Dshot300 => 3,
        P::Dshot600 => 4,
        P::Brushed => 5,
    }
}

/// Encodes a pin (`PA8` -> 0x08); `NONE` for no pin.
#[must_use]
pub fn pin_code(p: Option<crate::Pin>) -> u8 {
    p.map_or(NONE, |p| ((p.port() - b'A') << 4) | p.num())
}

/// CRC-32 (IEEE, reflected).
#[must_use]
pub fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

pub(super) struct Rd<'a> {
    pub(super) b: &'a [u8],
    pub(super) i: usize,
}

impl Rd<'_> {
    pub(super) fn u8(&mut self) -> Result<u8, ImageError> {
        let v = *self.b.get(self.i).ok_or(ImageError::BadData)?;
        self.i += 1;
        Ok(v)
    }
    pub(super) fn name(&mut self) -> Result<Name, ImageError> {
        let n = usize::from(self.u8()?);
        if n > 16 {
            return Err(ImageError::BadData);
        }
        let s = self.b.get(self.i..self.i + n).ok_or(ImageError::BadData)?;
        self.i += n;
        let mut out = [0u8; 16];
        out[..n].copy_from_slice(s);
        Ok(Name(out))
    }
    pub(super) fn pin_af(&mut self) -> Result<PinAf, ImageError> {
        Ok(PinAf {
            pin: self.u8()?,
            af: self.u8()?,
        })
    }
    pub(super) fn dma(&mut self) -> Result<Dma, ImageError> {
        Ok(Dma {
            controller: self.u8()?,
            stream: self.u8()?,
            channel: self.u8()?,
        })
    }
    pub(super) fn u16(&mut self) -> Result<u16, ImageError> {
        Ok(u16::from_le_bytes([self.u8()?, self.u8()?]))
    }
    pub(super) fn u32(&mut self) -> Result<u32, ImageError> {
        Ok(u32::from_le_bytes([
            self.u8()?,
            self.u8()?,
            self.u8()?,
            self.u8()?,
        ]))
    }
    pub(super) fn count(&mut self, max: usize) -> Result<usize, ImageError> {
        let n = usize::from(self.u8()?);
        if n > max {
            return Err(ImageError::TooMany);
        }
        Ok(n)
    }
}
