// SPDX-License-Identifier: BSD-3-Clause
//! Firmware integrity stamp: length and CRC-32 of the flashed image.
//!
//! The firmware carries a [`Stamp`] with a placeholder. After the build,
//! `fwstamp` finds it in the `.bin`, writes the image length and the CRC
//! of the image with the CRC field read as zero. At boot the firmware runs
//! [`verify`] over its own flash: a flipped bit or a partial flash shows up
//! before anything flies. (ArduPilot and PX4 bootloaders do the same check
//! before they start the application.)

/// Marks the stamp in the image.
pub const MAGIC: [u8; 8] = *b"OXFWSTMP";
/// Byte offset of `crc` inside [`Stamp`].
pub const CRC_OFFSET: usize = 12;
/// Size of [`Stamp`] in the image.
pub const LEN: usize = 16;

/// The stamp as it lies in flash (little-endian fields).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(C)]
pub struct Stamp {
    /// [`MAGIC`].
    pub magic: [u8; 8],
    /// Image length, bytes; 0 = not stamped yet.
    pub len: u32,
    /// CRC-32 of the image with this field as zero.
    pub crc: u32,
}

impl Stamp {
    /// What the build puts in the firmware.
    pub const PLACEHOLDER: Self = Self {
        magic: MAGIC,
        len: 0,
        crc: 0,
    };
}

/// Outcome of the boot check.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    /// Image matches its stamp.
    Ok,
    /// Built but never stamped (a development flash without `fwstamp`).
    Unstamped,
    /// Length or CRC does not match: the flash content is not what was
    /// built.
    Mismatch,
}

/// Why an image could not be stamped.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StampError {
    /// No stamp in the image (wrong file, or the firmware lacks one).
    NotFound,
    /// More than one stamp: ambiguous.
    Ambiguous,
    /// Image longer than `u32`.
    TooLarge,
}

fn crc_update(mut c: u32, data: &[u8]) -> u32 {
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
    c
}

/// CRC-32 (as [`crate::image::crc32`]) of `image` with the four bytes at
/// `crc_at` read as zero.
#[must_use]
pub fn image_crc(image: &[u8], crc_at: usize) -> u32 {
    let at = crc_at.min(image.len());
    let end = (at + 4).min(image.len());
    let c = crc_update(0xFFFF_FFFF, &image[..at]);
    let c = crc_update(c, &[0u8; 4][..end - at]);
    !crc_update(c, &image[end..])
}

/// Fills the stamp in a built image.
///
/// # Errors
/// No stamp, several stamps, or an image over 4 GiB.
pub fn stamp(image: &mut [u8]) -> Result<Stamp, StampError> {
    let len = u32::try_from(image.len()).map_err(|_| StampError::TooLarge)?;
    // The magic bytes can also appear as a constant elsewhere in the
    // image; the stamp is the 4-aligned one whose length field is the
    // placeholder 0 or this image's length (stamping again).
    let mut found = None;
    for (i, w) in image.windows(LEN).enumerate() {
        let field = u32::from_le_bytes([w[8], w[9], w[10], w[11]]);
        if i % 4 == 0 && w[..8] == MAGIC && (field == 0 || field == len) {
            if found.is_some() {
                return Err(StampError::Ambiguous);
            }
            found = Some(i);
        }
    }
    let at = found.ok_or(StampError::NotFound)?;
    image[at + 8..at + 12].copy_from_slice(&len.to_le_bytes());
    let crc = image_crc(image, at + CRC_OFFSET);
    image[at + CRC_OFFSET..at + LEN].copy_from_slice(&crc.to_le_bytes());
    Ok(Stamp {
        magic: MAGIC,
        len,
        crc,
    })
}

/// Boot check: `flash` starts at the image start and is at least as long
/// as the stamp says; `stamp_at` is the stamp's offset in it.
#[must_use]
pub fn verify(flash: &[u8], stamp_at: usize, s: &Stamp) -> Verdict {
    if s.magic != MAGIC || s.len == 0 {
        return Verdict::Unstamped;
    }
    let Ok(len) = usize::try_from(s.len) else {
        return Verdict::Mismatch;
    };
    if len > flash.len() || stamp_at + LEN > len {
        return Verdict::Mismatch;
    }
    if image_crc(&flash[..len], stamp_at + CRC_OFFSET) == s.crc {
        Verdict::Ok
    } else {
        Verdict::Mismatch
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    fn built() -> (Vec<u8>, usize) {
        let mut img: Vec<u8> = (0..300u32).map(|i| (i * 7).to_le_bytes()[0]).collect();
        let at = 100;
        img[at..at + 8].copy_from_slice(&MAGIC);
        img[at + 8..at + 16].fill(0);
        (img, at)
    }

    fn read(img: &[u8], at: usize) -> Stamp {
        let w = |o: usize| u32::from_le_bytes(img[at + o..at + o + 4].try_into().unwrap());
        Stamp {
            magic: img[at..at + 8].try_into().unwrap(),
            len: w(8),
            crc: w(12),
        }
    }

    #[test]
    fn a_stamped_image_verifies() {
        let (mut img, at) = built();
        let s = stamp(&mut img).unwrap();
        assert_eq!(read(&img, at), s);
        assert_eq!(verify(&img, at, &s), Verdict::Ok);
    }

    #[test]
    fn one_flipped_bit_is_a_mismatch() {
        let (mut img, at) = built();
        let s = stamp(&mut img).unwrap();
        img[250] ^= 0x10;
        assert_eq!(verify(&img, at, &s), Verdict::Mismatch);
    }

    #[test]
    fn a_shorter_flash_than_the_image_is_a_mismatch() {
        let (mut img, at) = built();
        let s = stamp(&mut img).unwrap();
        assert_eq!(verify(&img[..200], at, &s), Verdict::Mismatch);
    }

    #[test]
    fn an_unstamped_build_is_reported_as_such() {
        let (img, at) = built();
        assert_eq!(verify(&img, at, &read(&img, at)), Verdict::Unstamped);
    }

    #[test]
    fn two_stamps_are_refused() {
        let (mut img, _) = built();
        img[200..208].copy_from_slice(&MAGIC);
        img[208..216].fill(0);
        assert_eq!(stamp(&mut img), Err(StampError::Ambiguous));
    }

    #[test]
    fn the_magic_as_a_plain_constant_is_not_taken_for_the_stamp() {
        let (mut img, at) = built();
        img[201..209].copy_from_slice(&MAGIC);
        let s = stamp(&mut img).unwrap();
        assert_eq!(verify(&img, at, &s), Verdict::Ok);
    }

    #[test]
    fn stamping_twice_gives_the_same_image() {
        let (mut img, _) = built();
        let _ = stamp(&mut img).unwrap();
        let once = img.clone();
        let _ = stamp(&mut img).unwrap();
        assert_eq!(img, once);
    }

    #[test]
    fn the_crc_equals_the_plain_crc_with_the_field_zeroed() {
        let (mut img, at) = built();
        img[at + 12..at + 16].copy_from_slice(&[1, 2, 3, 4]);
        let mut z = img.clone();
        z[at + 12..at + 16].fill(0);
        assert_eq!(image_crc(&img, at + 12), crate::image::crc32(&z));
    }
}
