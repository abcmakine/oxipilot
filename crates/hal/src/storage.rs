// SPDX-License-Identifier: BSD-3-Clause
//! Persistent storage: the parameter area and the flight log area.
//!
//! The back end can be internal flash, external QSPI/SPI NOR or SD; the trait
//! is based on NOR flash semantics because that is the most restrictive: it
//! must be erased before writing and erasing is block aligned. A freer back
//! end such as an SD card easily provides this contract; the reverse is not
//! true.

use crate::error::{Error, ErrorKind};

/// A storage region.
///
/// The two regions are kept physically separate: the log region filling up or
/// getting corrupted must **never** affect the parameters. Losing the
/// calibration while trying to recover the log after a crash is not
/// acceptable.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Region {
    /// The parameter table and calibration. Small, rarely written.
    Params,
    /// The input-complete flight log (ADR-0006). Large, written continuously.
    Log,
}

/// Persistent storage.
///
/// # Contract
///
/// - All offsets are relative to the region (`0..capacity(region)`).
/// - `write` is only done to an erased area. Writing to an unerased area may
///   return `InvalidState`; the result is not allowed to be undefined.
/// - The offset and length of `erase` must be multiples of `erase_size`;
///   otherwise `Misaligned`. Partial block erase is not done.
/// - Flash write/erase can lock out interrupts. This time is measured by the
///   conformance test, and these operations are **never** called from the
///   control loop.
pub trait Storage {
    /// Error type.
    type Error: Error;

    /// Capacity of the region in bytes.
    fn capacity(&self, region: Region) -> u32;

    /// Erase block size of the region, in bytes.
    fn erase_size(&self, region: Region) -> u32;

    /// Reads.
    fn read(&mut self, region: Region, offset: u32, buf: &mut [u8]) -> Result<(), Self::Error>;

    /// Writes to an erased area.
    fn write(&mut self, region: Region, offset: u32, data: &[u8]) -> Result<(), Self::Error>;

    /// Erases a block-aligned area.
    fn erase(&mut self, region: Region, offset: u32, len: u32) -> Result<(), Self::Error>;
}

/// Checks that the range `[offset, offset + len)` is within the capacity.
///
/// # Errors
///
/// [`ErrorKind::OutOfBounds`] if the range exceeds the capacity or the addition overflows.
pub fn check_range(capacity: u32, offset: u32, len: usize) -> Result<(), ErrorKind> {
    let len = u32::try_from(len).map_err(|_| ErrorKind::OutOfBounds)?;
    match offset.checked_add(len) {
        Some(end) if end <= capacity => Ok(()),
        _ => Err(ErrorKind::OutOfBounds),
    }
}

/// Checks an erase request: the range must be within capacity and block aligned.
///
/// # Errors
///
/// Outside the capacity: `OutOfBounds`. Misaligned or `erase_size == 0`: `Misaligned`.
pub fn check_erase(capacity: u32, erase_size: u32, offset: u32, len: u32) -> Result<(), ErrorKind> {
    check_range(capacity, offset, len as usize)?;
    if erase_size == 0 || !offset.is_multiple_of(erase_size) || !len.is_multiple_of(erase_size) {
        return Err(ErrorKind::Misaligned);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mock::MemStorage;

    #[test]
    fn range_check_catches_overflow() {
        assert_eq!(check_range(100, 90, 10), Ok(()));
        assert_eq!(check_range(100, 90, 11), Err(ErrorKind::OutOfBounds));
        assert_eq!(check_range(100, u32::MAX, 2), Err(ErrorKind::OutOfBounds));
    }

    #[test]
    fn erase_alignment() {
        assert_eq!(check_erase(4096, 1024, 1024, 2048), Ok(()));
        assert_eq!(
            check_erase(4096, 1024, 100, 1024),
            Err(ErrorKind::Misaligned)
        );
        assert_eq!(check_erase(4096, 1024, 0, 1000), Err(ErrorKind::Misaligned));
        assert_eq!(check_erase(4096, 0, 0, 0), Err(ErrorKind::Misaligned));
        assert_eq!(
            check_erase(4096, 1024, 4096, 1024),
            Err(ErrorKind::OutOfBounds)
        );
    }

    #[test]
    fn writing_to_an_unerased_area_is_rejected() {
        let mut s = MemStorage::<256, 1024>::new(64);
        s.write(Region::Params, 0, &[1, 2, 3]).unwrap();
        assert_eq!(
            s.write(Region::Params, 1, &[9]),
            Err(ErrorKind::InvalidState)
        );
        s.erase(Region::Params, 0, 64).unwrap();
        s.write(Region::Params, 1, &[9]).unwrap();
        let mut b = [0u8; 3];
        s.read(Region::Params, 0, &mut b).unwrap();
        assert_eq!(b, [0xFF, 9, 0xFF]);
    }

    #[test]
    fn log_region_does_not_affect_the_parameters() {
        let mut s = MemStorage::<256, 1024>::new(64);
        s.write(Region::Params, 0, &[0xAB; 16]).unwrap();
        // Fill the log region and erase it completely.
        s.write(Region::Log, 0, &[0x11; 1024]).unwrap();
        s.erase(Region::Log, 0, 1024).unwrap();
        let mut b = [0u8; 16];
        s.read(Region::Params, 0, &mut b).unwrap();
        assert_eq!(b, [0xAB; 16]);
    }

    #[test]
    fn read_outside_the_region_does_not_panic() {
        let mut s = MemStorage::<256, 1024>::new(64);
        let mut b = [0u8; 8];
        assert_eq!(
            s.read(Region::Params, 252, &mut b),
            Err(ErrorKind::OutOfBounds)
        );
    }
}
