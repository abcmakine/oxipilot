// SPDX-License-Identifier: BSD-3-Clause
//! The ESP32's SPI flash set-up (ADR-0042 "ESP32 family", OB-E1 rounds 3
//! and 4): the rules the binary (`src/esp32_flash.rs`) applies, as data
//! and pure functions tested on the host. The QE-bit table is ESP-IDF's
//! second-stage bootloader's (v5.3, Apache-2.0, read for behaviour; read
//! log in `docs/clean-room-policy.md`), not its code.
//!
//! The mask ROM sets the SPI clock, the read mode and the dummy cycles
//! from OxiBoot's own image header before it loads OxiBoot, for the clock
//! the chip runs at then (the XTAL; its "clock div:2" is 20 MHz there).
//! ESP-IDF's bootloader moves the CPU to the PLL first and then tunes the
//! dummy cycles for 40 or 80 MHz; OxiBoot stays on the XTAL, so those
//! values are one cycle too many for it (OB-E1 round 3 bench: the JEDEC id
//! read one bit late, every cache read too). OxiBoot keeps the ROM's
//! clock, dummy cycles and drive, and does only what the ROM cannot: the
//! flash chip's quad-enable bit ([`qe_rule`]) before the ROM switches the
//! read mode to QIO, checked by a read-back that undoes it on a mismatch.
//!
//! 80 MHz (ES7, a firmware header asking for it): the ROM's SPI clock is a
//! divider of the APB clock, set from OxiBoot's header (2 for 40 MHz). On
//! the XTAL the APB is 40 MHz; ESP-IDF's bootloader gets its flash speed by
//! moving the CPU to the PLL (APB 80 MHz) and tuning the dummy cycles for
//! the speed that gives; it never changes the divider on its normal path.
//! OxiBoot does the same just before the jump: the BBPLL at 320 MHz
//! ([`BBPLL_320M_XTAL40`]), the CPU on it at 80 MHz, then the SPI clock
//! equal to the APB ([`CLK_EQU_SYSCLK`]) with ESP-IDF's drive and
//! chip-select timing, each step read back. The extra dummy cycles are
//! found by the read-back ([`plus_tries`]): ESP-IDF's values were too many
//! on the bench board.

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

/// A JEDEC id read back plausibly: a manufacturer byte that is neither
/// 0x00 nor 0xFF and a capacity code of 128 KB to 256 MB (0x11..=0x1C).
/// Anything else is a read that went wrong (OB-E1 round 3: one bit late
/// gave 0xBC802C for 0x5E4016), and nothing is written to the chip.
#[must_use]
pub fn plausible_id(jedec: u32) -> bool {
    let mfg = (jedec >> 16) & 0xFF;
    let cap = jedec & 0xFF;
    mfg != 0 && mfg != 0xFF && (0x11..=0x1C).contains(&cap)
}

/// The capacity a JEDEC id names, bytes (`1 << code`).
#[must_use]
pub fn id_size(jedec: u32) -> u32 {
    1u32.checked_shl(jedec & 0xFF).unwrap_or(0)
}

/// The status value to write to set the QE bit `bit` in `now`: only that
/// bit changes (the block-protect bits around it are kept).
#[must_use]
pub fn with_qe(now: u32, bit: u8) -> u32 {
    now | (1 << bit)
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

/// `SPI_CTRL` read-mode bits (ESP32 TRM, ESP-IDF's `spi_reg.h`).
pub const FASTRD_MODE: u32 = 1 << 13;
/// Dual output.
pub const FREAD_DUAL: u32 = 1 << 14;
/// Quad output.
pub const FREAD_QUAD: u32 = 1 << 20;
/// Dual I/O.
pub const FREAD_DIO: u32 = 1 << 23;
/// Quad I/O.
pub const FREAD_QIO: u32 = 1 << 24;
/// `SPI_CLOCK.CLK_EQU_SYSCLK`: the SPI clock is the APB clock, undivided.
pub const CLK_EQU_SYSCLK: u32 = 1 << 31;

/// Extra dummy cycles a clock needs on the PLL's APB (ESP-IDF's
/// `ESP_ROM_SPIFLASH_DUMMY_LEN_PLUS_*`, the ROM's
/// `g_rom_spiflash_dummy_len_plus`).
#[must_use]
pub fn dummy_plus(f: Freq) -> u8 {
    match f {
        Freq::M80 => 2,
        Freq::M40 => 1,
        Freq::M26 | Freq::M20 => 0,
    }
}

/// SPI0's read dummy cycles (`USER1.USR_DUMMY_CYCLELEN`) and, for DIO, the
/// address length (`USR_ADDR_BITLEN`), for the read mode in `ctrl`
/// (`SPI_CTRL`) at the clock `f` on the PLL's APB: ESP-IDF's base (QIO 3,
/// DIO 1, dual or quad output 7) plus [`dummy_plus`]. `None`: no fast-read
/// mode, nothing to set.
#[must_use]
pub fn dummy(ctrl: u32, f: Freq) -> Option<(u8, Option<u8>)> {
    dummy_with(ctrl, dummy_plus(f))
}

/// [`dummy`] with `plus` extra cycles in place of ESP-IDF's.
#[must_use]
pub fn dummy_with(ctrl: u32, plus: u8) -> Option<(u8, Option<u8>)> {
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
    Some((base + plus, addr))
}

/// The extra dummy cycles OxiBoot tries at the clock `f`, in order: none
/// first, up to ESP-IDF's [`dummy_plus`]; the first that reads back is
/// kept. The ES7 bench (ESP-WROOM-32, flash 0x5E4016) read right with
/// none at 40 and 80 MHz on the PLL and wrong with one or more: ESP-IDF's
/// extra cycles were one or two too many there, as on the XTAL (round 3).
pub fn plus_tries(f: Freq) -> core::ops::RangeInclusive<u8> {
    0..=dummy_plus(f)
}

/// `user1` with the dummy cycles and address length of [`dummy`] in place.
#[must_use]
pub fn with_dummy(user1: u32, cycles: u8, addr: Option<u8>) -> u32 {
    let mut u = (user1 & !0xFF) | u32::from(cycles);
    if let Some(a) = addr {
        u = (u & !(0x3F << 26)) | (u32::from(a) << 26);
    }
    u
}

/// The flash clock pad's drive strength (`FUN_DRV`): 3 at 80 MHz, else 2.
#[must_use]
pub fn drive(f: Freq) -> u32 {
    if f == Freq::M80 { 3 } else { 2 }
}

/// The ROM's detected crystal is 40 MHz (`ets_get_detected_xtal_freq`, in
/// Hz; a plain 40 is taken as MHz). The BBPLL values below are for that
/// crystal only.
#[must_use]
pub fn xtal_40(v: u32) -> bool {
    v == 40 || (39_000_000..=41_000_000).contains(&v)
}

/// The BBPLL's internal I2C block and host id.
pub const BBPLL_BLOCK: u8 = 0x66;
/// Host id of [`BBPLL_BLOCK`].
pub const BBPLL_HOST: u8 = 4;
/// `RTC_CNTL_REG.DIG_DBIAS_WAK` for a 320 MHz PLL (1.10 V).
pub const DBIAS_320M: u32 = 4;
/// The BBPLL's registers for 320 MHz from a 40 MHz crystal, written in
/// this order after [`DBIAS_320M`] (esp-hal 1.2.3's ESP32 clock set-up,
/// read for the values; the firmware writes the same ones in its own
/// init): calibration reset (0, 1, 4, 10, 12), the 320 MHz voltage pair
/// (11, 9), then the divider (2: reference undivided, 3: 32, 5: bandwidth
/// 3 and current 6). The PLL locks within 160 us.
pub const BBPLL_320M_XTAL40: [(u8, u8); 10] = [
    (0, 0x18),
    (1, 0x20),
    (4, 0x9A),
    (10, 0x00),
    (12, 0x00),
    (11, 0x43),
    (9, 0x84),
    (2, 0x00),
    (3, 32),
    (5, (3 << 6) | 6),
];

/// The APB clock as ESP-IDF and esp-hal keep it in `RTC_CNTL_STORE5`:
/// `hz >> 12` in both halves.
#[must_use]
pub fn apb_store(hz: u32) -> u32 {
    let v = (hz >> 12) & 0xFFFF;
    v | (v << 16)
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn the_extra_dummy_cycles_are_tried_from_none_to_esp_idfs() {
        assert_eq!(plus_tries(Freq::M80).collect::<Vec<_>>(), [0, 1, 2]);
        assert_eq!(plus_tries(Freq::M40).collect::<Vec<_>>(), [0, 1]);
        assert_eq!(plus_tries(Freq::M20).collect::<Vec<_>>(), [0]);
        // None extra is the ROM's own DIO timing: 28 address bits and two
        // dummy cycles, as its 24 bits and four.
        assert_eq!(dummy_with(FASTRD_MODE | FREAD_DIO, 0), Some((1, Some(27))));
    }

    #[test]
    fn the_dummy_write_keeps_the_other_user1_fields() {
        let u = (0x17 << 26) | (0x3F << 8) | 0x01;
        assert_eq!(with_dummy(u, 3, Some(27)), (27 << 26) | (0x3F << 8) | 3);
        assert_eq!(with_dummy(u, 5, None), (0x17 << 26) | (0x3F << 8) | 5);
    }

    #[test]
    fn only_a_40_mhz_crystal_gets_the_pll() {
        assert!(xtal_40(40_000_000));
        assert!(xtal_40(40));
        assert!(!xtal_40(26_000_000));
        assert!(!xtal_40(0));
    }

    #[test]
    fn the_apb_store_holds_80_mhz_twice() {
        assert_eq!(apb_store(80_000_000), 0x4C4B_4C4B);
        assert_eq!(drive(Freq::M80), 3);
        assert_eq!(drive(Freq::M40), 2);
    }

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
    fn a_shifted_or_empty_id_is_not_taken_for_a_chip() {
        assert!(plausible_id(0x5E_4016), "the bench board's flash, 4 MB");
        assert!(plausible_id(0xEF_4016));
        assert!(!plausible_id(0xBC_802C), "read one bit late");
        assert!(!plausible_id(0x00_0000));
        assert!(!plausible_id(0xFF_FFFF));
        assert_eq!(id_size(0x5E_4016), 0x40_0000);
    }

    #[test]
    fn setting_the_qe_bit_keeps_every_other_status_bit() {
        assert_eq!(with_qe(0x001C, 9), 0x021C);
        assert_eq!(with_qe(0x0202, 9), 0x0202);
        assert_eq!(with_qe(0x00, 6), 0x40);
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
