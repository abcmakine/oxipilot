// SPDX-License-Identifier: BSD-3-Clause
//! The ESP32's SPI flash set-up (ADR-0042 "ESP32 family", OB-E1 round 3):
//! the rules the binary (`src/esp32_flash.rs`) applies, as data and pure
//! functions tested on the host. The facts are ESP-IDF's second-stage
//! bootloader's (v5.3, Apache-2.0, read for behaviour; read log in
//! `docs/clean-room-policy.md`), not its code.
//!
//! - The mask ROM sets the SPI clock and the read mode from OxiBoot's own
//!   image header (byte 2 mode, byte 3 low nibble frequency) before it
//!   loads OxiBoot. What is left to the second stage: the dummy cycles for
//!   that frequency ([`dummy`]), the clock pad's drive strength
//!   ([`drive`]), the chip-select timing, the flash size for the ROM's
//!   write routines, and for QIO the flash chip's quad-enable bit
//!   ([`qe_rule`]) before the read mode is switched.

/// SPI flash read mode, the image header's byte 2.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    /// Quad I/O (needs the flash chip's QE bit).
    Qio,
    /// Quad output (needs the QE bit too).
    Qout,
    /// Dual I/O.
    Dio,
    /// Dual output.
    Dout,
}

/// SPI flash clock, the image header's byte 3, low nibble.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Freq {
    /// 80 MHz (code 0xF).
    M80,
    /// 40 MHz (code 0).
    M40,
    /// 26.7 MHz (code 1).
    M26,
    /// 20 MHz (code 2).
    M20,
}

/// What OxiBoot's header asks for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Setup {
    /// Read mode.
    pub mode: Mode,
    /// Clock.
    pub freq: Freq,
    /// Flash size, bytes.
    pub size: u32,
}

impl Setup {
    /// From the header's bytes 2 and 3. An unknown mode is DIO, an unknown
    /// frequency 20 MHz and an unknown size 2 MB, as ESP-IDF reads them.
    #[must_use]
    pub fn from_header(mode: u8, size_freq: u8) -> Self {
        let mode = match mode {
            0 => Mode::Qio,
            1 => Mode::Qout,
            3 => Mode::Dout,
            _ => Mode::Dio,
        };
        let freq = match size_freq & 0xF {
            0xF => Freq::M80,
            0 => Freq::M40,
            1 => Freq::M26,
            _ => Freq::M20,
        };
        let mb = match size_freq >> 4 {
            0 => 1,
            2 => 4,
            3 => 8,
            4 => 16,
            _ => 2,
        };
        Self {
            mode,
            freq,
            size: mb * 0x10_0000,
        }
    }

    /// The mode needs the QE bit.
    #[must_use]
    pub fn quad(&self) -> bool {
        matches!(self.mode, Mode::Qio | Mode::Qout)
    }
}

/// Extra dummy cycles the faster clocks need (the ROM's
/// `g_rom_spiflash_dummy_len_plus`).
#[must_use]
pub fn dummy_plus(f: Freq) -> u8 {
    match f {
        Freq::M80 => 2,
        Freq::M40 => 1,
        Freq::M26 | Freq::M20 => 0,
    }
}

/// SPI0 `CTRL` bits the ROM sets for a read mode.
pub const FASTRD_MODE: u32 = 1 << 13;
/// Dual output read.
pub const FREAD_DUAL: u32 = 1 << 14;
/// Quad output read.
pub const FREAD_QUAD: u32 = 1 << 20;
/// Dual I/O read.
pub const FREAD_DIO: u32 = 1 << 23;
/// Quad I/O read.
pub const FREAD_QIO: u32 = 1 << 24;

/// SPI0's read dummy cycles (`USER1.USR_DUMMY_CYCLELEN`, the value
/// written: cycles less one, as the ROM's tables give it) and, in DIO, the
/// address length field (`USER1.USR_ADDR_BITLEN`), for the read mode the
/// ROM left in `ctrl` and the clock `f`. `None`: no fast-read mode, left
/// as the ROM set it.
#[must_use]
pub fn dummy(ctrl: u32, f: Freq) -> Option<(u8, Option<u8>)> {
    if ctrl & FASTRD_MODE == 0 {
        return None;
    }
    let (base, addr) = if ctrl & FREAD_QIO != 0 {
        (3, None)
    } else if ctrl & FREAD_DIO != 0 {
        (1, Some(27))
    } else if ctrl & (FREAD_QUAD | FREAD_DUAL) != 0 {
        (7, None)
    } else {
        return None;
    };
    Some((base + dummy_plus(f), addr))
}

/// The flash clock pad's drive strength (`FUN_DRV`): stronger at 80 MHz.
#[must_use]
pub fn drive(f: Freq) -> u32 {
    if f == Freq::M80 { 3 } else { 2 }
}

/// How a flash chip's QE bit is read and written.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Status {
    /// Status register 1 only: RDSR (0x05), WRSR (0x01) one byte.
    Sr1,
    /// Registers 1 and 2 as 16 bits: RDSR and RDSR2 (0x35), WRSR two bytes.
    Sr16,
    /// Register 2 only: RDSR2, WRSR2 (0x31) one byte.
    Sr2,
}

/// A chip's QE rule: the status access and the bit within the value it
/// reads.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Qe {
    /// How the status is read and written.
    pub status: Status,
    /// The QE bit's position in that value.
    pub bit: u8,
}

/// The QE rule for a flash chip by its JEDEC id (`manufacturer << 16 |
/// type << 8 | capacity`), ESP-IDF's table: MXIC and ISSI bit 6 of status
/// 1; Winbond, GigaDevice and TH bit 9 of the 16-bit status; anything else
/// bit 1 of status 2. `None`: a chip whose QE bit lives in OTP mode
/// (XM25QU64A), which OxiBoot does not drive; it stays in the ROM's mode.
#[must_use]
pub fn qe_rule(jedec: u32) -> Option<Qe> {
    let mfg = (jedec >> 16) & 0xFF;
    let id = jedec & 0xFFFF;
    let sr1 = Qe {
        status: Status::Sr1,
        bit: 6,
    };
    let sr16 = Qe {
        status: Status::Sr16,
        bit: 9,
    };
    match mfg {
        0xC2 if id & 0xFF00 == 0x2000 => Some(sr1),
        0x9D if id & 0xCF00 == 0x4000 => Some(sr1),
        0xEF if id & 0xFF00 == 0x4000 => Some(sr16),
        0xC8 if id & 0xFF00 == 0x6000 => Some(sr16),
        0xCD if id & 0xFF00 == 0x6000 => Some(sr16),
        0x20 if id == 0x3817 => None,
        _ => Some(Qe {
            status: Status::Sr2,
            bit: 1,
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_header_bytes_give_mode_clock_and_size() {
        let s = Setup::from_header(0, 0x2F);
        assert_eq!((s.mode, s.freq, s.size), (Mode::Qio, Freq::M80, 0x40_0000));
        assert!(s.quad());
        let s = Setup::from_header(2, 0x20);
        assert_eq!((s.mode, s.freq), (Mode::Dio, Freq::M40));
        assert!(!s.quad());
        // Unknown values read as ESP-IDF reads them.
        let s = Setup::from_header(9, 0x97);
        assert_eq!((s.mode, s.freq, s.size), (Mode::Dio, Freq::M20, 0x20_0000));
    }

    #[test]
    fn the_dummy_cycles_follow_the_read_mode_and_the_clock() {
        let dio = FASTRD_MODE | FREAD_DIO;
        assert_eq!(dummy(dio, Freq::M40), Some((2, Some(27))));
        assert_eq!(dummy(dio, Freq::M80), Some((3, Some(27))));
        assert_eq!(dummy(FASTRD_MODE | FREAD_QIO, Freq::M80), Some((5, None)));
        assert_eq!(dummy(FASTRD_MODE | FREAD_DUAL, Freq::M20), Some((7, None)));
        // A slow read has no dummy cycles to set.
        assert_eq!(dummy(FREAD_DIO, Freq::M80), None);
        assert_eq!(dummy(FASTRD_MODE, Freq::M80), None);
    }

    #[test]
    fn the_clock_pad_is_driven_harder_at_80_mhz() {
        assert_eq!(drive(Freq::M80), 3);
        assert_eq!(drive(Freq::M40), 2);
    }

    #[test]
    fn each_vendor_gets_its_qe_rule() {
        let sr16 = Some(Qe {
            status: Status::Sr16,
            bit: 9,
        });
        assert_eq!(qe_rule(0xEF_4016), sr16, "Winbond W25Q32");
        assert_eq!(qe_rule(0xC8_6016), sr16, "GigaDevice");
        assert_eq!(qe_rule(0xC2_2016).unwrap().bit, 6, "MXIC");
        assert_eq!(
            qe_rule(0x9D_7016).unwrap().status,
            Status::Sr1,
            "ISSI 0x70xx"
        );
        assert_eq!(qe_rule(0x20_3817), None, "XM25QU64A: OTP mode");
        let other = qe_rule(0x5E_4016).unwrap();
        assert_eq!((other.status, other.bit), (Status::Sr2, 1), "default");
        // A Winbond id outside its family takes the default.
        assert_eq!(qe_rule(0xEF_7016).unwrap().status, Status::Sr2);
    }
}
