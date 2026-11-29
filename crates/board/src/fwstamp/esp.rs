// SPDX-License-Identifier: BSD-3-Clause
//! The ESP app image, the payload of an ESP32 firmware's MCUboot container
//! (ADR-0042 "ESP32 family"). Written from Espressif's published image
//! format (esptool's "Firmware Image Format" page; read log in
//! `docs/clean-room-policy.md`), not from its code.
//!
//! ```text
//! 0    magic 0xE9, segment count, flash mode, flash size << 4 | frequency
//! 4    entry point (u32)
//! 8    extended header (16 bytes): WP pin, drive settings, chip id (u16),
//!      chip revisions, reserved, hash-appended flag (byte 23)
//! 24   segments: load address (u32), length (u32), data
//! ...  zero padding to a 16-byte boundary less one, the checksum byte
//!      (0xEF XOR every segment data byte), [SHA-256 if hash-appended]
//! ```
//!
//! The flash cache maps 64 KB pages, so a segment that runs from flash
//! (IROM, DROM) must sit at a flash address congruent to its load
//! address modulo [`PAGE`]. `espflash save-image` lays an image out for a
//! start on a page; under the MCUboot header it starts `hdr_size` later,
//! so [`relayout`] (the packer, `std`) moves those segments and fills the
//! gaps with padding segments (load address 0). [`segments`] is `no_std`
//! and allocates nothing: OxiBoot runs it.

/// The image's first byte.
pub const MAGIC: u8 = 0xE9;
/// The common and the extended header.
pub const HEADER_LEN: usize = 24;
/// A segment's header (load address, length).
pub const SEGMENT_HEADER: usize = 8;
/// The most segments an image may have (the ROM's own limit).
pub const MAX_SEGMENTS: usize = 16;
/// The flash cache's page.
pub const PAGE: u32 = 0x1_0000;
/// The instruction bus's flash window (IROM).
pub const IROM: (u32, u32) = (0x400D_0000, 0x4040_0000);
/// The data bus's flash window (DROM).
pub const DROM: (u32, u32) = (0x3F40_0000, 0x3F80_0000);
/// The checksum's seed.
pub const CHECKSUM_SEED: u8 = 0xEF;
/// Byte of the extended header that says a SHA-256 follows the image.
pub const HASH_APPENDED_AT: usize = 23;

/// Why an image could not be read.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    /// Shorter than its headers say.
    Short,
    /// Not `0xE9`.
    Magic,
    /// No segment, or more than [`MAX_SEGMENTS`].
    Count,
}

/// The common header's fields.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Header {
    /// Number of segments.
    pub segments: u8,
    /// SPI flash mode (0 QIO, 1 QOUT, 2 DIO, 3 DOUT).
    pub flash_mode: u8,
    /// Flash size (high nibble) and frequency (low nibble).
    pub flash_size_freq: u8,
    /// Where the CPU starts.
    pub entry: u32,
}

/// One segment, as offsets into the image.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Segment {
    /// Load address (0: padding).
    pub load_addr: u32,
    /// The data's offset from the image's start.
    pub offset: u32,
    /// The data's length.
    pub len: u32,
}

/// Where a segment's address lies.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Window {
    /// Load address 0: nothing to load.
    Padding,
    /// Mapped from flash on the instruction bus.
    Irom,
    /// Mapped from flash on the data bus.
    Drom,
    /// Anything else: copied into RAM (whether that RAM is allowed is the
    /// loader's question).
    Ram,
}

impl Window {
    /// The window of a load address.
    #[must_use]
    pub fn of(addr: u32) -> Self {
        let inside = |w: (u32, u32)| addr >= w.0 && addr < w.1;
        if addr == 0 {
            Self::Padding
        } else if inside(IROM) {
            Self::Irom
        } else if inside(DROM) {
            Self::Drom
        } else {
            Self::Ram
        }
    }

    /// Mapped through the cache rather than copied.
    #[must_use]
    pub fn mapped(self) -> bool {
        matches!(self, Self::Irom | Self::Drom)
    }
}

fn word(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

/// The common header of `b`.
///
/// # Errors
/// [`Error::Short`], [`Error::Magic`], [`Error::Count`].
pub fn header(b: &[u8]) -> Result<Header, Error> {
    if b.len() < HEADER_LEN {
        return Err(Error::Short);
    }
    if b[0] != MAGIC {
        return Err(Error::Magic);
    }
    if b[1] == 0 || usize::from(b[1]) > MAX_SEGMENTS {
        return Err(Error::Count);
    }
    Ok(Header {
        segments: b[1],
        flash_mode: b[2],
        flash_size_freq: b[3],
        entry: word(b, 4).ok_or(Error::Short)?,
    })
}

/// Every segment of `b` and the offset just past the last one, into
/// `out` (at least [`MAX_SEGMENTS`] long).
///
/// # Errors
/// As [`header`], and [`Error::Short`] when a segment runs past `b`.
pub fn segments(b: &[u8], out: &mut [Segment; MAX_SEGMENTS]) -> Result<(Header, usize), Error> {
    let h = header(b)?;
    let mut at = HEADER_LEN;
    for slot in out.iter_mut().take(usize::from(h.segments)) {
        let load_addr = word(b, at).ok_or(Error::Short)?;
        let len = word(b, at + 4).ok_or(Error::Short)?;
        let offset = at + SEGMENT_HEADER;
        let end = offset.checked_add(len as usize).ok_or(Error::Short)?;
        if end > b.len() {
            return Err(Error::Short);
        }
        *slot = Segment {
            load_addr,
            offset: u32::try_from(offset).map_err(|_| Error::Short)?,
            len,
        };
        at = end;
    }
    Ok((h, at))
}

/// Re-lays an ESP app image (as `espflash save-image` writes it) for a
/// start at flash address `base`: every mapped segment's data lands on a
/// flash address congruent to its load address modulo [`PAGE`], padding
/// segments fill the gaps, the image's own padding segments are dropped,
/// the hash-appended flag is cleared (the MCUboot hash covers the image)
/// and the checksum is written again.
///
/// # Errors
/// The image cannot be read, or the re-laid one would need more than
/// [`MAX_SEGMENTS`] segments.
#[cfg(feature = "std")]
pub fn relayout(image: &[u8], base: u32) -> Result<std::vec::Vec<u8>, std::string::String> {
    use std::format;
    let mut segs = [Segment {
        load_addr: 0,
        offset: 0,
        len: 0,
    }; MAX_SEGMENTS];
    let (h, _) = segments(image, &mut segs).map_err(|e| format!("ESP image: {e:?}"))?;
    let mut out = image[..HEADER_LEN].to_vec();
    out[HASH_APPENDED_AT] = 0;
    let mut count = 0usize;
    let mut sum = CHECKSUM_SEED;
    let mut push =
        |out: &mut std::vec::Vec<u8>, addr: u32, data: &[u8]| -> Result<(), std::string::String> {
            count += 1;
            if count > MAX_SEGMENTS {
                return Err(format!(
                    "ESP image: more than {MAX_SEGMENTS} segments once re-laid"
                ));
            }
            let len = u32::try_from(data.len()).map_err(|_| "ESP image: segment too long")?;
            out.extend_from_slice(&addr.to_le_bytes());
            out.extend_from_slice(&len.to_le_bytes());
            out.extend_from_slice(data);
            sum = data.iter().fold(sum, |a, &x| a ^ x);
            Ok(())
        };
    for s in &segs[..usize::from(h.segments)] {
        let w = Window::of(s.load_addr);
        if w == Window::Padding {
            continue;
        }
        if w.mapped() {
            // The data would start at base + len + 8; it must start at
            // load % PAGE. A padding segment of its own 8-byte header and
            // `gap` bytes moves it.
            let here = |n: usize| {
                base.wrapping_add(u32::try_from(n).unwrap_or(u32::MAX))
                    .wrapping_add(8)
            };
            if here(out.len()) % PAGE != s.load_addr % PAGE {
                let after_pad = here(out.len() + SEGMENT_HEADER);
                let gap = (s.load_addr % PAGE).wrapping_sub(after_pad % PAGE) % PAGE;
                push(&mut out, 0, &std::vec![0u8; gap as usize])?;
            }
        }
        let a = s.offset as usize;
        push(&mut out, s.load_addr, &image[a..a + s.len as usize])?;
    }
    out[1] = u8::try_from(count).map_err(|_| "ESP image: segment count")?;
    while !(out.len() + 1).is_multiple_of(16) {
        out.push(0);
    }
    out.push(sum);
    Ok(out)
}

/// Writes an ESP image from RAM segments only, as the mask ROM loads a
/// second-stage bootloader (OxiBoot's own image, ADR-0042 "ESP32
/// family"): `flash_mode` and `flash_size_freq` are the bytes the ROM sets
/// the SPI flash from; chip id 0 (the ESP32); no appended hash; each
/// segment padded to a word.
///
/// # Errors
/// No segment, more than [`MAX_SEGMENTS`], or one that is mapped from
/// flash (a bootloader runs from RAM).
#[cfg(feature = "std")]
pub fn from_segments(
    entry: u32,
    flash_mode: u8,
    flash_size_freq: u8,
    segs: &[(u32, &[u8])],
) -> Result<std::vec::Vec<u8>, std::string::String> {
    use std::format;
    if segs.is_empty() || segs.len() > MAX_SEGMENTS {
        return Err(format!("{} segments: 1 to {MAX_SEGMENTS}", segs.len()));
    }
    let count = u8::try_from(segs.len()).map_err(|_| "segment count")?;
    let mut out = std::vec![MAGIC, count, flash_mode, flash_size_freq];
    out.extend_from_slice(&entry.to_le_bytes());
    // WP pin disabled (0xEE), drive settings, chip id 0, revisions,
    // reserved, hash-appended 0.
    out.extend_from_slice(&[0xEE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    let mut sum = CHECKSUM_SEED;
    for &(addr, data) in segs {
        if Window::of(addr) != Window::Ram {
            return Err(format!("segment at {addr:#010x}: not RAM"));
        }
        let padded = data.len().next_multiple_of(4);
        let len = u32::try_from(padded).map_err(|_| "segment too long")?;
        out.extend_from_slice(&addr.to_le_bytes());
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(data);
        out.resize(out.len() + padded - data.len(), 0);
        sum = data.iter().fold(sum, |a, &x| a ^ x);
    }
    while !(out.len() + 1).is_multiple_of(16) {
        out.push(0);
    }
    out.push(sum);
    Ok(out)
}

#[cfg(all(test, feature = "std"))]
#[allow(clippy::cast_possible_truncation, reason = "small test images")]
mod tests {
    use super::*;
    use std::{vec, vec::Vec};

    /// An image with the given segments, laid out from offset 0 the way
    /// `espflash` would for a start on a page (no alignment care here).
    fn image(entry: u32, segs: &[(u32, usize)]) -> Vec<u8> {
        let mut b = vec![MAGIC, segs.len() as u8, 2, 0x20];
        b.extend_from_slice(&entry.to_le_bytes());
        b.extend_from_slice(&[0xEE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1]);
        for (i, &(addr, len)) in segs.iter().enumerate() {
            b.extend_from_slice(&addr.to_le_bytes());
            b.extend_from_slice(&(len as u32).to_le_bytes());
            b.extend((0..len).map(|j| (i * 31 + j) as u8));
        }
        b
    }

    fn read(b: &[u8]) -> (Header, Vec<Segment>) {
        let mut s = [Segment {
            load_addr: 0,
            offset: 0,
            len: 0,
        }; MAX_SEGMENTS];
        let (h, _) = segments(b, &mut s).unwrap();
        (h, s[..usize::from(h.segments)].to_vec())
    }

    #[test]
    fn a_relaid_image_puts_every_mapped_segment_on_its_page_offset() {
        let base = 0x1_0100;
        let src = image(
            0x4008_0400,
            &[
                (0x3F40_0020, 0x1234),
                (0x3FFB_0000, 0x40),
                (0x400D_0020, 0x2345),
                (0x4008_0000, 0x400),
            ],
        );
        let out = relayout(&src, base).unwrap();
        let (h, segs) = read(&out);
        assert_eq!(h.entry, 0x4008_0400);
        let real: Vec<_> = segs.iter().filter(|s| s.load_addr != 0).collect();
        assert_eq!(real.len(), 4, "every real segment kept, in order");
        for s in &real {
            if Window::of(s.load_addr).mapped() {
                assert_eq!((base + s.offset) % PAGE, s.load_addr % PAGE, "{s:?}");
            }
        }
        // The data travelled unchanged.
        let (_, orig) = read(&src);
        for (a, b) in orig.iter().zip(&real) {
            let x = &src[a.offset as usize..][..a.len as usize];
            let y = &out[b.offset as usize..][..b.len as usize];
            assert_eq!(x, y);
        }
    }

    #[test]
    fn a_relaid_image_has_a_valid_checksum_and_no_appended_hash() {
        let out = relayout(&image(0x4008_0000, &[(0x400D_0020, 100)]), 0x1_0100).unwrap();
        assert_eq!(out[HASH_APPENDED_AT], 0);
        assert_eq!(out.len() % 16, 0);
        let (_, segs) = read(&out);
        let sum = segs.iter().fold(CHECKSUM_SEED, |a, s| {
            out[s.offset as usize..][..s.len as usize]
                .iter()
                .fold(a, |a, &x| a ^ x)
        });
        assert_eq!(*out.last().unwrap(), sum);
    }

    #[test]
    fn the_images_own_padding_segments_are_dropped() {
        let out = relayout(&image(0x4008_0000, &[(0, 50), (0x4008_0000, 8)]), 0).unwrap();
        let (h, segs) = read(&out);
        assert_eq!(h.segments, 1);
        assert_eq!(segs[0].load_addr, 0x4008_0000);
    }

    #[test]
    fn a_truncated_or_foreign_image_is_refused() {
        let b = image(0, &[(0x4008_0000, 64)]);
        let mut s = [Segment {
            load_addr: 0,
            offset: 0,
            len: 0,
        }; MAX_SEGMENTS];
        assert_eq!(segments(&b[..b.len() - 1], &mut s), Err(Error::Short));
        let mut c = b.clone();
        c[0] = 0x96;
        assert_eq!(header(&c), Err(Error::Magic));
        c[0] = MAGIC;
        c[1] = 17;
        assert_eq!(header(&c), Err(Error::Count));
        assert_eq!(header(&b[..10]), Err(Error::Short));
    }

    #[test]
    fn a_bootloader_image_reads_back_with_its_ram_segments_and_entry() {
        let text = [1u8, 2, 3, 4, 5, 6];
        let data = [9u8; 8];
        let b = from_segments(
            0x4007_8588,
            2,
            0x20,
            &[(0x3FFF_0000, &data), (0x4007_8000, &text)],
        )
        .unwrap();
        let (h, segs) = read(&b);
        assert_eq!(
            (h.entry, h.flash_mode, h.flash_size_freq),
            (0x4007_8588, 2, 0x20)
        );
        assert_eq!(segs.len(), 2);
        assert_eq!(
            (segs[1].load_addr, segs[1].len),
            (0x4007_8000, 8),
            "padded to a word"
        );
        assert_eq!(&b[segs[1].offset as usize..][..6], &text);
        assert_eq!(b.len() % 16, 0);
        assert_eq!(b[HASH_APPENDED_AT], 0);
    }

    #[test]
    fn a_bootloader_image_refuses_a_flash_segment() {
        assert!(from_segments(0, 2, 0x20, &[(0x400D_0020, &[0u8; 4])]).is_err());
        assert!(from_segments(0, 2, 0x20, &[]).is_err());
    }

    #[test]
    fn addresses_fall_in_their_windows() {
        assert_eq!(Window::of(0), Window::Padding);
        assert_eq!(Window::of(0x400D_0020), Window::Irom);
        assert_eq!(Window::of(0x3F40_0000), Window::Drom);
        assert_eq!(Window::of(0x4008_0000), Window::Ram);
        assert_eq!(Window::of(0x3FFB_0000), Window::Ram);
    }
}
