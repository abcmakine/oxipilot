// SPDX-License-Identifier: BSD-3-Clause
//! The board-image reader (ADR-0042 part 8, Decision 6): OxiBoot's board
//! facts from the board image at run time, the chip's defaults otherwise.
//!
//! It reads only what OxiBoot needs, not the whole image the firmware
//! decodes: the base block's header and CRC-32, its first fields (board
//! uid, MCU name, crystal, LED) and the boot block
//! ([`oxi_board::image::boot::BootSetup`]). An image for another MCU, a
//! damaged one or none at all gives the defaults: no LED, no button, the
//! chip's VBUS pin, the crystal unknown (measured), the default wait.

use oxi_board::image::boot::BootSetup;
use oxi_board::image::{self, ImageError, NONE};

use crate::check::Refusal;
use crate::layout::Chip;

/// Where the facts came from.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Source {
    /// A board image for this MCU.
    Image,
    /// No board image (erased region).
    NoImage,
    /// A board image whose checks failed.
    Damaged(ImageError),
    /// A board image for another MCU.
    OtherMcu,
}

/// A pin and the level at which it is active.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Line {
    /// Pin code (`port << 4 | number`).
    pub pin: u8,
    /// Active when high.
    pub high: bool,
}

/// OxiBoot's board facts.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BootConfig {
    /// The board uid (empty without an image).
    pub uid: [u8; 16],
    /// Bytes of `uid` in use.
    pub uid_len: u8,
    /// The crystal, MHz; `None`: measure it.
    pub hse_mhz: Option<u8>,
    /// OxiBoot's LED.
    pub led: Option<Line>,
    /// The force-bootloader button.
    pub button: Option<Line>,
    /// The VBUS sense pin (pin code; the chip's own by default).
    pub vbus: u8,
    /// The wait with USB power, ms.
    pub wait_ms: u32,
    /// Where it came from.
    pub source: Source,
}

impl BootConfig {
    /// The chip's defaults.
    #[must_use]
    pub fn defaults(chip: &Chip, source: Source) -> Self {
        Self {
            uid: [0; 16],
            uid_len: 0,
            hse_mhz: None,
            led: None,
            button: None,
            vbus: chip.vbus,
            wait_ms: crate::decide::WAIT_DEFAULT_MS,
            source,
        }
    }

    /// The uid as text (empty without an image).
    #[must_use]
    pub fn uid(&self) -> &str {
        core::str::from_utf8(&self.uid[..usize::from(self.uid_len)]).unwrap_or("")
    }
}

/// The base block's first fields.
struct Base {
    uid: [u8; 16],
    uid_len: u8,
    mcu_ok: bool,
    hse_mhz: u8,
    led: u8,
    led_active_low: bool,
}

fn name<'a>(b: &'a [u8], at: &mut usize) -> Result<&'a [u8], ImageError> {
    let n = usize::from(*b.get(*at).ok_or(ImageError::BadData)?);
    if n > 16 {
        return Err(ImageError::BadData);
    }
    let s = b.get(*at + 1..*at + 1 + n).ok_or(ImageError::BadData)?;
    *at += 1 + n;
    Ok(s)
}

fn base(img: &[u8], chip: &Chip) -> Result<Base, ImageError> {
    if img.len() < 12
        || img[..4] != image::MAGIC
        || u16::from_le_bytes([img[4], img[5]]) != image::VERSION
    {
        return Err(ImageError::BadHeader);
    }
    let end = 8 + usize::from(u16::from_le_bytes([img[6], img[7]]));
    let crc = img.get(end..end + 4).ok_or(ImageError::BadData)?;
    if image::crc32(&img[..end]) != u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]) {
        return Err(ImageError::BadChecksum);
    }
    let b = &img[8..end];
    let mut at = 0;
    let uid = name(b, &mut at)?;
    let mcu = name(b, &mut at)?;
    let f = b.get(at..at + 3).ok_or(ImageError::BadData)?;
    let mut out = Base {
        uid: [0; 16],
        uid_len: u8::try_from(uid.len()).unwrap_or(0),
        mcu_ok: mcu == chip.mcu.as_bytes(),
        hse_mhz: f[0],
        led: f[1],
        led_active_low: f[2] != 0,
    };
    out.uid[..uid.len()].copy_from_slice(uid);
    Ok(out)
}

/// Whether `img` (the board image region) holds a board image for this
/// chip whose checks pass, boot block included when present.
///
/// # Errors
/// The image's failure, or [`Source::OtherMcu`]'s case as
/// [`ImageError::BadData`].
pub fn validate(img: &[u8], chip: &Chip) -> Result<(), ImageError> {
    let b = base(img, chip)?;
    if !b.mcu_ok {
        return Err(ImageError::BadData);
    }
    BootSetup::decode(img).map(|_| ())
}

/// The first block of a board image download: its header, its MCU name
/// (this chip's), its base block within `region`. Its CRCs are checked
/// after the download ([`validate`]).
///
/// # Errors
/// [`Refusal::BoardImage`].
pub fn admit(head: &[u8], region: &crate::layout::Region, chip: &Chip) -> Result<(), Refusal> {
    let ok = head.len() >= 12
        && head[..4] == image::MAGIC
        && u16::from_le_bytes([head[4], head[5]]) == image::VERSION
        && 8 + u32::from(u16::from_le_bytes([head[6], head[7]])) + 4 <= region.length
        && {
            let mut at = 8;
            name(head, &mut at).is_ok()
                && name(head, &mut at).is_ok_and(|m| m == chip.mcu.as_bytes())
        };
    if ok { Ok(()) } else { Err(Refusal::BoardImage) }
}

/// Reads the board facts from the board image region `img`.
#[must_use]
pub fn read(img: &[u8], chip: &Chip) -> BootConfig {
    if cfg!(feature = "measure-no-reader") {
        return BootConfig::defaults(chip, Source::NoImage);
    }
    if img.get(..4).is_none_or(|m| m == [0xFF; 4]) {
        return BootConfig::defaults(chip, Source::NoImage);
    }
    let b = match base(img, chip) {
        Ok(b) => b,
        Err(e) => return BootConfig::defaults(chip, Source::Damaged(e)),
    };
    if !b.mcu_ok {
        return BootConfig::defaults(chip, Source::OtherMcu);
    }
    let boot = match BootSetup::decode(img) {
        Ok(s) => s,
        Err(e) => return BootConfig::defaults(chip, Source::Damaged(e)),
    };
    let mut c = BootConfig::defaults(chip, Source::Image);
    c.uid = b.uid;
    c.uid_len = b.uid_len;
    c.hse_mhz = (b.hse_mhz != NONE && b.hse_mhz != 0).then_some(b.hse_mhz);
    let (led, low) = boot.map_or((b.led, b.led_active_low), |s| (s.led, s.led_active_low));
    c.led = (led != NONE).then_some(Line {
        pin: led,
        high: !low,
    });
    if let Some(s) = boot {
        c.button = (s.button != NONE && s.button_level != NONE).then_some(Line {
            pin: s.button,
            high: s.button_level == 1,
        });
        if s.vbus != NONE {
            c.vbus = s.vbus;
        }
        c.wait_ms = crate::decide::wait_ms(Some(s.wait_ms));
    }
    c
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::layout::tests::L1;

    /// A board image as `oxi_board` builds it: the base block with the
    /// given first fields and an optional boot block.
    pub(crate) fn board_image(mcu: &str, hse: u8, boot: Option<[u8; 8]>) -> Vec<u8> {
        let mut d = Vec::new();
        for n in ["test-board", mcu] {
            d.push(u8::try_from(n.len()).unwrap());
            d.extend_from_slice(n.as_bytes());
        }
        d.extend_from_slice(&[hse, 0x2E, 1]); // PC14, active low
        d.extend_from_slice(&[0; 6]); // no buses, uarts, ... (not read here)
        let mut img = Vec::new();
        img.extend_from_slice(&image::MAGIC);
        img.extend_from_slice(&image::VERSION.to_le_bytes());
        img.extend_from_slice(&u16::try_from(d.len()).unwrap().to_le_bytes());
        img.extend_from_slice(&d);
        let crc = image::crc32(&img);
        img.extend_from_slice(&crc.to_le_bytes());
        if let Some(rec) = boot {
            let mut blk = Vec::new();
            blk.extend_from_slice(&image::boot::BOOT_MAGIC);
            blk.extend_from_slice(&image::boot::BOOT_VERSION.to_le_bytes());
            blk.extend_from_slice(&10u16.to_le_bytes());
            blk.push(image::boot::BOOT_BOARD);
            blk.push(8);
            blk.extend_from_slice(&rec);
            let crc = image::crc32(&blk);
            blk.extend_from_slice(&crc.to_le_bytes());
            img.extend(blk);
        }
        img.resize(0x4000, 0xFF);
        img
    }

    #[test]
    fn erased_flash_gives_the_chip_defaults() {
        let c = read(&[0xFF; 0x4000], &L1);
        assert_eq!(c, BootConfig::defaults(&L1, Source::NoImage));
        assert_eq!(c.vbus, 0x09);
        assert_eq!(c.hse_mhz, None);
        assert_eq!(c.wait_ms, 5000);
        assert_eq!(c.led, None);
        assert_eq!(c.uid(), "");
    }

    #[test]
    fn the_base_image_gives_crystal_and_led() {
        let c = read(&board_image("stm32f405", 8, None), &L1);
        assert_eq!(c.source, Source::Image);
        assert_eq!(c.hse_mhz, Some(8));
        assert_eq!(
            c.led,
            Some(Line {
                pin: 0x2E,
                high: false
            })
        );
        assert_eq!(c.button, None);
        assert_eq!(c.vbus, 0x09);
        assert_eq!(c.uid(), "test-board");
        assert!(validate(&board_image("stm32f405", 8, None), &L1).is_ok());
    }

    #[test]
    fn the_boot_block_gives_button_vbus_and_wait() {
        // rom entry pads, LED PB2 active high, button PC13 high, VBUS PA10, 3000 ms
        let rec = [1, 0x12, 0, 0x2D, 1, 0x0A, 0xB8, 0x0B];
        let c = read(&board_image("stm32f405", 8, Some(rec)), &L1);
        assert_eq!(
            c.led,
            Some(Line {
                pin: 0x12,
                high: true
            })
        );
        assert_eq!(
            c.button,
            Some(Line {
                pin: 0x2D,
                high: true
            })
        );
        assert_eq!(c.vbus, 0x0A);
        assert_eq!(c.wait_ms, 3000);
        // "Not given" keeps the defaults.
        let rec = [0, 0xFF, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
        let c = read(&board_image("stm32f405", 8, Some(rec)), &L1);
        assert_eq!(
            (c.led, c.button, c.vbus, c.wait_ms),
            (None, None, 0x09, 5000)
        );
    }

    #[test]
    fn a_foreign_or_damaged_image_falls_back_to_the_defaults() {
        let c = read(&board_image("stm32h743", 8, None), &L1);
        assert_eq!(c, BootConfig::defaults(&L1, Source::OtherMcu));
        assert!(validate(&board_image("stm32h743", 8, None), &L1).is_err());
        let mut bad = board_image("stm32f405", 8, None);
        bad[12] ^= 1;
        assert_eq!(
            read(&bad, &L1).source,
            Source::Damaged(ImageError::BadChecksum)
        );
        // A cut boot block: its checksum fails.
        let mut cut = board_image("stm32f405", 8, Some([0, 0xFF, 0, 0xFF, 0xFF, 0xFF, 0, 0]));
        let blk = cut
            .windows(4)
            .position(|w| w == image::boot::BOOT_MAGIC)
            .unwrap();
        cut[blk + 12..].fill(0xFF);
        assert!(matches!(read(&cut, &L1).source, Source::Damaged(_)));
        // Every prefix of a valid image, the rest erased: no panic, never
        // a half-read board.
        let good = board_image("stm32f405", 8, Some([0, 0x12, 0, 0xFF, 0xFF, 0xFF, 0, 0]));
        let used = good.iter().rposition(|&b| b != 0xFF).unwrap() + 1;
        let base_end = good
            .windows(4)
            .position(|w| w == image::boot::BOOT_MAGIC)
            .unwrap();
        for n in 0..used {
            let mut p = good.clone();
            p[n..].fill(0xFF);
            let c = read(&p, &L1);
            // Only the whole base block without (the magic of) its boot
            // block reads as an image: a board without `[boot]`.
            let base_only = (base_end..base_end + 4).contains(&n);
            assert!(c.source != Source::Image || base_only, "prefix {n}");
        }
    }

    #[test]
    fn the_crystal_none_value_means_measure() {
        assert_eq!(
            read(&board_image("stm32f405", NONE, None), &L1).hse_mhz,
            None
        );
        assert_eq!(read(&board_image("stm32f405", 0, None), &L1).hse_mhz, None);
    }
}
