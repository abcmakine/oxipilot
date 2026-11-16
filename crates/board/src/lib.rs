// SPDX-License-Identifier: Apache-2.0
//! Kart tanım formatı (unified target, ADR-0008) ayrıştırıcı ve doğrulayıcı.
//!
//! İki katman:
//!
//! - **`no_std` değer tipleri** (her zaman): [`Pin`], [`Rotation`],
//!   [`MotorProtocol`], [`DmaSlot`]. Tahsis yok, `Copy`; firmware açılışta
//!   doğrulamada (seviye 3) aynı tipleri kullanacak.
//! - **`std` özelliği**: TOML şeması ([`board::BoardDef`], [`mcu::McuDef`]) ve
//!   lint ([`lint::lint`]). Şema `String`/`BTreeMap` taşır, çünkü kart dosyası
//!   insan yazımıdır ve hata mesajı adları geri göstermelidir. Bu katman
//!   firmware'e girmez: MCU'da TOML ayrıştırmak tahsis gerektirir (kural 4).
//!   Firmware'e giden biçim (derlenmiş, sabit boyutlu tablo) Faz 1 işidir.
#![no_std]
#![forbid(clippy::mem_forget)]

#[cfg(feature = "std")]
extern crate std;

#[cfg(feature = "std")]
pub mod board;
#[cfg(feature = "std")]
pub mod drivers;
pub mod fwstamp;
pub mod image;
#[cfg(feature = "std")]
pub mod lint;
#[cfg(feature = "std")]
pub mod mcu;
pub mod ports;

use core::fmt;

/// MCU pini: port harfi (`A`..=`K`) ve numara (0..=15).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Pin {
    port: u8,
    num: u8,
}

impl Pin {
    /// `"PA5"` biçimini çözer. Geçersiz ad `None` döner (panik yok).
    pub fn parse(s: &str) -> Option<Pin> {
        let b = s.as_bytes();
        if b.len() < 3 || b.len() > 4 || b[0] != b'P' || !(b'A'..=b'K').contains(&b[1]) {
            return None;
        }
        let mut num: u8 = 0;
        for &d in &b[2..] {
            if !d.is_ascii_digit() {
                return None;
            }
            num = num * 10 + (d - b'0');
        }
        // "PA05" gibi baştaki sıfırlar reddedilir: tek yazım tek pin.
        if b.len() == 4 && b[2] == b'0' || num > 15 {
            return None;
        }
        Some(Pin { port: b[1], num })
    }

    /// Port harfi (`b'A'`..).
    pub fn port(self) -> u8 {
        self.port
    }

    /// Port içindeki pin numarası.
    pub fn num(self) -> u8 {
        self.num
    }
}

impl fmt::Display for Pin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "P{}{}", self.port as char, self.num)
    }
}

/// Sensor mounting rotation, named and defined exactly as Betaflight's
/// `sensor_align_e` (`CW0_DEG` .. `CW270_DEG_FLIP`); in a board file
/// `"cw0"`, `"cw90"`, `"cw180"`, `"cw270"`, `"cw0_flip"`, `"cw90_flip"`,
/// `"cw180_flip"`, `"cw270_flip"`. What each one does to a chip vector is
/// [`image::mount_rotation`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[cfg_attr(
    feature = "std",
    derive(serde::Deserialize),
    serde(rename_all = "snake_case")
)]
#[allow(missing_docs)]
pub enum Rotation {
    #[default]
    Cw0,
    Cw90,
    Cw180,
    Cw270,
    Cw0Flip,
    Cw90Flip,
    Cw180Flip,
    Cw270Flip,
}

/// Motor/servo çıkış protokolü.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(
    feature = "std",
    derive(serde::Deserialize),
    serde(rename_all = "snake_case")
)]
#[allow(missing_docs)]
pub enum MotorProtocol {
    Pwm,
    Oneshot125,
    Dshot150,
    Dshot300,
    Dshot600,
}

impl MotorProtocol {
    /// Protokol timer kanalı başına bir DMA akışı ister mi (DShot dalga
    /// biçimi DMA ile timer'ın karşılaştırma yazmacına yazılır).
    pub fn needs_dma(self) -> bool {
        matches!(self, Self::Dshot150 | Self::Dshot300 | Self::Dshot600)
    }
}

/// Bir DMA isteğinin bağlanabileceği yer: denetleyici, akış, kanal.
///
/// Çakışma birimi akıştır: aynı `(dma, stream)` iki isteğe verilemez.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(
    feature = "std",
    derive(serde::Deserialize),
    serde(deny_unknown_fields)
)]
pub struct DmaSlot {
    /// DMA denetleyicisi (F4: 1 veya 2).
    pub dma: u8,
    /// Akış (0..=7).
    pub stream: u8,
    /// İstek kanalı (0..=7).
    pub channel: u8,
}

impl fmt::Display for DmaSlot {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "dma{}.s{}.c{}", self.dma, self.stream, self.channel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gecerli_pin_adlari_cozulur() {
        let p = Pin::parse("PA5").unwrap();
        assert_eq!((p.port(), p.num()), (b'A', 5));
        assert_eq!(Pin::parse("PC15").unwrap().num(), 15);
    }

    #[test]
    fn gecersiz_pin_adi_panik_etmez_none_doner() {
        for s in [
            "", "P", "PA", "PA16", "PZ1", "pa5", "PA05", "PA1x", "XA1", "PA123",
        ] {
            assert_eq!(Pin::parse(s), None, "{s}");
        }
    }

    #[test]
    fn pin_yazimi_geri_ayni_adi_uretir() {
        extern crate std;
        assert_eq!(std::format!("{}", Pin::parse("PB10").unwrap()), "PB10");
    }

    #[test]
    fn yalnizca_dshot_dma_ister() {
        assert!(MotorProtocol::Dshot600.needs_dma());
        assert!(!MotorProtocol::Pwm.needs_dma());
        assert!(!MotorProtocol::Oneshot125.needs_dma());
    }
}
