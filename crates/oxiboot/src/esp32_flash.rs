// SPDX-License-Identifier: BSD-3-Clause
//! The ESP32's SPI flash set-up before the firmware runs from it (ADR-0042
//! "ESP32 family", OB-E1 round 3), with the rules of
//! [`oxiboot::esp_flash`]. Run with the PRO CPU's cache off, before any
//! mapping:
//!
//! 1. Read OxiBoot's own image header (flash `0x1000`): the mode and clock
//!    the ROM already applied, and the flash size.
//! 2. Chip-select hold and setup on SPI0 and SPI1; the clock pad's drive.
//! 3. The ROM's dummy-length table and SPI0's read dummy cycles for that
//!    clock.
//! 4. The JEDEC id; the size and id to the ROM's flash routines.
//! 5. QIO or QOUT asked: the chip's QE bit set if clear, then the ROM
//!    switches the read mode and the dummy cycles follow. If the bit does
//!    not stick, the ROM's mode stays.
//!
//! Commands go out on SPI1 as user commands, the registers it used saved
//! and restored around each.

use oxiboot::esp_flash::{self, Mode, Qe, Setup, Status};

use crate::esp32::{hex, reg_read, reg_write, say};

/// SPI1 (commands) and SPI0 (the cache's reads), ESP32 TRM as ESP-IDF's
/// `spi_reg.h` gives them.
const SPI1: u32 = 0x3FF4_2000;
const SPI0: u32 = 0x3FF4_3000;
const CMD: u32 = 0x00;
const CTRL: u32 = 0x08;
const CTRL2: u32 = 0x14;
const USER: u32 = 0x1C;
const USER1: u32 = 0x20;
const USER2: u32 = 0x24;
const MOSI_DLEN: u32 = 0x28;
const MISO_DLEN: u32 = 0x2C;
const W0: u32 = 0x80;
/// `CMD.USR`: start a user command.
const CMD_USR: u32 = 1 << 18;
/// `CTRL.WP`: the WP line's level.
const CTRL_WP: u32 = 1 << 21;
/// `USER` bits.
const USR_COMMAND: u32 = 1 << 31;
const USR_DUMMY: u32 = 1 << 29;
const USR_MISO: u32 = 1 << 28;
const USR_MOSI: u32 = 1 << 27;
const CS_SETUP: u32 = 1 << 5;
const CS_HOLD: u32 = 1 << 4;
/// The flash clock pad (`IO_MUX_SD_CLK`), its `FUN_DRV` field at 11:10.
const IO_MUX_SD_CLK: u32 = 0x3FF4_9060;
const FUN_DRV_SHIFT: u32 = 10;

/// Flash commands.
const RDID: u8 = 0x9F;
const RDSR: u8 = 0x05;
const RDSR2: u8 = 0x35;
const WRSR: u8 = 0x01;
const WRSR2: u8 = 0x31;
const WREN: u8 = 0x06;
const WRDI: u8 = 0x04;

/// The ROM's read mode for QIO and QOUT (`esp_rom_spiflash_read_mode_t`,
/// declared in that order: QIO, QOUT, DIO, DOUT, fast, slow).
const ROM_QIO: u32 = 0;
const ROM_QOUT: u32 = 1;
/// The default SPI pins (ESP-WROOM-32); its WP is GPIO 10.
const DEFAULT_SPI_PINS: u32 = 0;
const WP_GPIO: u8 = 10;
/// OxiBoot's own image, where the ROM loaded it from.
const OWN_HEADER: u32 = 0x1000;

// SAFETY: mask-ROM functions and data at the addresses build.rs provides
// (esp-rom-sys 0.1.5's ROM linker script); signatures as ESP-IDF's ROM
// header declares them. Each call site says why it is sound.
unsafe extern "C" {
    fn esp_rom_spiflash_read(src: u32, dst: *mut u32, len: u32) -> i32;
    fn esp_rom_spiflash_config_param(
        id: u32,
        size: u32,
        block: u32,
        sector: u32,
        page: u32,
        status_mask: u32,
    ) -> i32;
    fn esp_rom_spiflash_config_readmode(mode: u32) -> i32;
    fn esp_rom_spiflash_select_qio_pins(wp_gpio: u8, spiconfig: u32);
    static mut g_rom_spiflash_dummy_len_plus: [u8; 2];
}

/// One user command on SPI1: `cmd`, then `mosi_bits` of `mosi` (0..=32),
/// then `miso_bits` read back (0..=32). The registers it uses are restored.
fn command(cmd: u8, mosi: u32, mosi_bits: u32, miso_bits: u32) -> u32 {
    let saved = [CTRL, USER, USER1, USER2].map(|r| reg_read(SPI1 + r));
    // SAFETY: a read of the ROM's byte table, written only by OxiBoot here
    // (single core, no interrupt).
    let plus = u32::from(unsafe { g_rom_spiflash_dummy_len_plus[1] });
    reg_write(SPI1 + CTRL, CTRL_WP);
    let mut user = USR_COMMAND;
    let mut user1 = 0;
    if mosi_bits > 0 {
        user |= USR_MOSI;
    }
    if miso_bits > 0 {
        user |= USR_MISO;
        if plus > 0 {
            user |= USR_DUMMY;
            user1 = plus - 1;
        }
    }
    reg_write(SPI1 + USER, user);
    reg_write(SPI1 + USER1, user1);
    reg_write(SPI1 + USER2, (7 << 28) | u32::from(cmd));
    reg_write(SPI1 + MOSI_DLEN, mosi_bits.saturating_sub(1));
    reg_write(SPI1 + MISO_DLEN, miso_bits.saturating_sub(1));
    reg_write(SPI1 + W0, mosi);
    reg_write(SPI1 + CMD, CMD_USR);
    while reg_read(SPI1 + CMD) & CMD_USR != 0 {}
    let r = reg_read(SPI1 + W0);
    for (reg, v) in [CTRL, USER, USER1, USER2].into_iter().zip(saved) {
        reg_write(SPI1 + reg, v);
    }
    if miso_bits >= 32 {
        r
    } else {
        r & ((1 << miso_bits) - 1)
    }
}

/// Waits for the flash's write-in-progress bit to clear (bounded).
fn wait_idle() {
    for _ in 0..1_000_000 {
        if command(RDSR, 0, 0, 8) & 1 == 0 {
            return;
        }
    }
}

fn status(s: Status) -> u32 {
    match s {
        Status::Sr1 => command(RDSR, 0, 0, 8),
        Status::Sr2 => command(RDSR2, 0, 0, 8),
        Status::Sr16 => command(RDSR, 0, 0, 8) | (command(RDSR2, 0, 0, 8) << 8),
    }
}

fn write_status(s: Status, v: u32) {
    wait_idle();
    command(WREN, 0, 0, 0);
    match s {
        Status::Sr1 => command(WRSR, v & 0xFF, 8, 0),
        Status::Sr2 => command(WRSR2, v & 0xFF, 8, 0),
        Status::Sr16 => command(WRSR, v & 0xFFFF, 16, 0),
    };
    wait_idle();
    command(WRDI, 0, 0, 0);
}

/// The QE bit set (written only when clear). `false`: it did not stick.
fn quad_enable(q: Qe) -> bool {
    let bit = 1 << q.bit;
    let now = status(q.status);
    if now & bit != 0 {
        return true;
    }
    write_status(q.status, now | bit);
    status(q.status) & bit != 0
}

/// SPI0's read dummy cycles (and DIO address length) for the mode the ROM
/// has set and the clock.
fn dummy(s: &Setup) {
    let Some((cycles, addr)) = esp_flash::dummy(reg_read(SPI0 + CTRL), s.freq) else {
        return;
    };
    let mut u1 = reg_read(SPI0 + USER1);
    u1 = (u1 & !0xFF) | u32::from(cycles);
    if let Some(a) = addr {
        u1 = (u1 & !(0x3F << 26)) | (u32::from(a) << 26);
    }
    reg_write(SPI0 + USER1, u1);
}

/// The whole set-up; says on UART0 what it chose.
pub fn setup() {
    let mut head = [0u32; 1];
    // SAFETY: the ROM's flash read into a local word (4 bytes, aligned);
    // the cache is off, so SPI1 is free.
    let ok = unsafe { esp_rom_spiflash_read(OWN_HEADER, head.as_mut_ptr(), 4) } == 0;
    let [_, _, mode, size_freq] = head[0].to_le_bytes();
    let s = if ok {
        Setup::from_header(mode, size_freq)
    } else {
        Setup::from_header(2, 0x20)
    };
    for spi in [SPI0, SPI1] {
        reg_write(spi + USER, reg_read(spi + USER) | CS_HOLD | CS_SETUP);
        // HOLD_TIME (7:4) 1, SETUP_TIME (3:0) 0.
        reg_write(spi + CTRL2, (reg_read(spi + CTRL2) & !0xFF) | (1 << 4));
    }
    let pad = reg_read(IO_MUX_SD_CLK) & !(0x3 << FUN_DRV_SHIFT);
    reg_write(
        IO_MUX_SD_CLK,
        pad | (esp_flash::drive(s.freq) << FUN_DRV_SHIFT),
    );
    let plus = esp_flash::dummy_plus(s.freq);
    // SAFETY: the ROM's dummy table, read by its flash routines and by
    // `command`; nothing runs beside OxiBoot (single core, no interrupt).
    unsafe {
        g_rom_spiflash_dummy_len_plus[0] = plus;
        g_rom_spiflash_dummy_len_plus[1] = plus;
    }
    dummy(&s);
    let raw = command(RDID, 0, 0, 24);
    // Bytes arrive manufacturer first: reorder to mfg << 16 | type << 8 | cap.
    let jedec = ((raw & 0xFF) << 16) | (raw & 0xFF00) | ((raw >> 16) & 0xFF);
    // SAFETY: the ROM's own bookkeeping of the flash (size, geometry, id)
    // for its write and erase routines; no flash access.
    unsafe {
        esp_rom_spiflash_config_param(jedec, s.size, 0x1_0000, 0x1000, 0x100, 0xFFFF);
    }
    say("oxiboot: flash ");
    hex(jedec);
    let mut quad = false;
    if s.quad() {
        match esp_flash::qe_rule(jedec) {
            Some(q) if quad_enable(q) => {
                let rom = if s.mode == Mode::Qout {
                    ROM_QOUT
                } else {
                    ROM_QIO
                };
                // SAFETY: the ROM switches SPI0/SPI1's read mode with the
                // QE bit set (just checked) on the default pins; the cache
                // is off.
                unsafe {
                    esp_rom_spiflash_config_readmode(rom);
                    esp_rom_spiflash_select_qio_pins(WP_GPIO, DEFAULT_SPI_PINS);
                }
                dummy(&s);
                quad = true;
            }
            _ => say(" QE not set, staying"),
        }
    }
    say(match (quad, s.mode) {
        (true, Mode::Qout) => " QOUT",
        (true, _) => " QIO",
        (false, Mode::Dout) => " DOUT",
        (false, _) => " DIO",
    });
    say(match s.freq {
        esp_flash::Freq::M80 => " 80 MHz\r\n",
        esp_flash::Freq::M40 => " 40 MHz\r\n",
        esp_flash::Freq::M26 => " 26 MHz\r\n",
        esp_flash::Freq::M20 => " 20 MHz\r\n",
    });
}
