// SPDX-License-Identifier: BSD-3-Clause
//! The ESP32's SPI flash set-up before the firmware runs from it (ADR-0042
//! "ESP32 family", OB-E1 round 4), with the rules of
//! [`oxiboot::esp_flash`]. Run with the PRO CPU's cache off, before the
//! check maps slot A:
//!
//! At boot ([`setup`]):
//!
//! 1. Read OxiBoot's own image header (flash `0x1000`), always DIO: the
//!    ROM loads OxiBoot in that mode, with its own clock and dummy cycles,
//!    and OxiBoot keeps them (they match the XTAL clock it runs at).
//! 2. The JEDEC id, read without a dummy cycle; a plausible one goes to
//!    the ROM with the size, for its write routines.
//!
//! Before the jump ([`firmware_mode`]), if the firmware's own ESP header
//! asks for QIO or QOUT: the chip's QE bit set if clear (only that bit
//! written), then the ROM switches the read mode. Read-backs through the
//! cache and by the ROM must equal the ROM's reads of the same bytes from
//! before the change; if not, every register the change touched is put
//! back and DIO stays.
//!
//! Commands go out on SPI1 as user commands, the registers they use saved
//! and restored around each.

use oxiboot::esp::Map;
use oxiboot::esp_flash::{self, Mode, Qe, Setup, Status};

use crate::esp32::{DROM_BASE, cache_map, cache_off, hex, reg_read, reg_write, say};

/// SPI1 (commands) and SPI0 (the cache's reads), ESP32 TRM as ESP-IDF's
/// `spi_reg.h` gives them.
const SPI1: u32 = 0x3FF4_2000;
const SPI0: u32 = 0x3FF4_3000;
const CMD: u32 = 0x00;
const CTRL: u32 = 0x08;
const CTRL1: u32 = 0x0C;
const CLOCK: u32 = 0x18;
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
const USR_MISO: u32 = 1 << 28;
const USR_MOSI: u32 = 1 << 27;
/// The pads the quad pins take (`IO_MUX_SD_DATA2`, `IO_MUX_SD_DATA3`).
const IO_MUX_SD_DATA2: u32 = 0x3FF4_9054;
const IO_MUX_SD_DATA3: u32 = 0x3FF4_9058;
/// Bytes compared by the read-back.
const PROBE: usize = 64;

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
}

/// One user command on SPI1: `cmd`, then `mosi_bits` of `mosi` (0..=32),
/// then `miso_bits` read back (0..=32), no dummy cycle (the XTAL clock
/// needs none). The registers it uses are restored.
fn command(cmd: u8, mosi: u32, mosi_bits: u32, miso_bits: u32) -> u32 {
    let saved = [CTRL, USER, USER1, USER2].map(|r| reg_read(SPI1 + r));
    reg_write(SPI1 + CTRL, CTRL_WP);
    let mut user = USR_COMMAND;
    if mosi_bits > 0 {
        user |= USR_MOSI;
    }
    if miso_bits > 0 {
        user |= USR_MISO;
    }
    reg_write(SPI1 + USER, user);
    reg_write(SPI1 + USER1, 0);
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
    let want = esp_flash::with_qe(now, q.bit);
    write_status(q.status, want);
    status(q.status) == want
}

/// The registers a read-mode switch touches, to put back.
const SAVED: [u32; 12] = [
    SPI0 + CTRL,
    SPI0 + CTRL1,
    SPI0 + CLOCK,
    SPI0 + USER,
    SPI0 + USER1,
    SPI1 + CTRL,
    SPI1 + CTRL1,
    SPI1 + CLOCK,
    SPI1 + USER,
    SPI1 + USER1,
    IO_MUX_SD_DATA2,
    IO_MUX_SD_DATA3,
];

/// The first [`PROBE`] bytes of slot A by the ROM's own SPI1 read.
fn rom_read(origin: u32) -> Option<[u32; PROBE / 4]> {
    let mut b = [0u32; PROBE / 4];
    // SAFETY: the ROM's flash read into a local, aligned buffer of
    // `PROBE` bytes; the cache is off, so SPI1 is free.
    let ok = unsafe { esp_rom_spiflash_read(origin, b.as_mut_ptr(), PROBE as u32) } == 0;
    ok.then_some(b)
}

/// The same bytes through the cache (one page mapped, then the cache off
/// again).
fn cache_read(origin: u32) -> [u32; PROBE / 4] {
    let mut b = [0u32; PROBE / 4];
    let page = Map {
        vaddr: DROM_BASE,
        paddr: origin & !(oxi_board::fwstamp::esp::PAGE - 1),
        pages: 1,
    };
    if cache_map(&[Some(page)]) {
        let at = DROM_BASE + (origin - page.paddr);
        for (i, w) in b.iter_mut().enumerate() {
            *w = reg_read(at + 4 * i as u32);
        }
    }
    cache_off();
    b
}

/// Where the read-back looks: slot A's start and a point one page in
/// (both read in the ROM's mode before the switch, so erased flash is a
/// valid reference too).
fn probes() -> [u32; 2] {
    let o = oxiboot::chip::CHIP.slot_a.origin;
    [o, o + oxi_board::fwstamp::esp::PAGE + 0x20]
}

/// The QIO switch, kept only if the cache and the ROM read the same bytes
/// as before it at every probe.
fn quad(mode: Mode, reference: &[[u32; PROBE / 4]; 2]) -> bool {
    let saved = SAVED.map(reg_read);
    let rom = if mode == Mode::Qout {
        ROM_QOUT
    } else {
        ROM_QIO
    };
    // SAFETY: the ROM switches SPI0/SPI1's read mode with the QE bit set
    // (just checked) on the default pins; the cache is off.
    unsafe {
        esp_rom_spiflash_config_readmode(rom);
        esp_rom_spiflash_select_qio_pins(WP_GPIO, DEFAULT_SPI_PINS);
    }
    let same = probes()
        .iter()
        .zip(reference)
        .all(|(&at, r)| cache_read(at) == *r && rom_read(at).as_ref() == Some(r));
    if same {
        return true;
    }
    for (r, v) in SAVED.into_iter().zip(saved) {
        reg_write(r, v);
    }
    false
}

/// The flash's id and size to the ROM, at boot; says on UART0 what it
/// read. OxiBoot's own header stays DIO: the ROM reads OxiBoot in that
/// mode before any QE bit is set (round 4 bench: a QIO header does not
/// boot). Returns the JEDEC id when it is plausible.
pub fn setup() -> Option<u32> {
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
    let raw = command(RDID, 0, 0, 24);
    // Bytes arrive manufacturer first: reorder to mfg << 16 | type << 8 | cap.
    let jedec = ((raw & 0xFF) << 16) | (raw & 0xFF00) | ((raw >> 16) & 0xFF);
    say("oxiboot: flash ");
    hex(jedec);
    let id_ok = esp_flash::plausible_id(jedec);
    if id_ok {
        let size = s.size.min(esp_flash::id_size(jedec));
        // SAFETY: the ROM's own bookkeeping of the flash (size, geometry,
        // id) for its write and erase routines; no flash access.
        unsafe {
            esp_rom_spiflash_config_param(jedec, size, 0x1_0000, 0x1000, 0x100, 0xFFFF);
        }
        say("\r\n");
    } else {
        say(" (id unreadable: nothing written to the chip)\r\n");
    }
    id_ok.then_some(jedec)
}

/// The read mode the firmware's own ESP header asks for (`flash`: its
/// bytes 2 and 3), switched just before the jump, after the check and the
/// copies, with the PRO CPU's cache off. QIO or QOUT: the chip's QE bit
/// (only that bit, only when clear), then the ROM's switch, kept only if
/// the read-back matches. The clock stays the ROM's: 80 MHz needs the PLL
/// in OxiBoot, which it does not set up.
pub fn firmware_mode(flash: (u8, u8), jedec: Option<u32>) {
    let want = Setup::from_header(flash.0, flash.1);
    if !want.quad() {
        return;
    }
    say("oxiboot: firmware asks QIO: ");
    let at = probes();
    let reference = (rom_read(at[0]), rom_read(at[1]));
    let rule = jedec.and_then(esp_flash::qe_rule);
    let done = match (rule, reference) {
        (Some(q), (Some(a), Some(b))) if quad_enable(q) => {
            if quad(want.mode, &[a, b]) {
                "on"
            } else {
                "read-back differs, DIO kept"
            }
        }
        (None, _) if jedec.is_some() => "no QE rule for this chip, DIO kept",
        (None, _) => "flash id unknown, DIO kept",
        _ => "QE bit not set, DIO kept",
    };
    say(done);
    if want.freq == esp_flash::Freq::M80 {
        say(" (80 MHz asked: the ROM's clock kept)");
    }
    say("\r\n");
}
