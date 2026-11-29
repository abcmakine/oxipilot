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
//! Before the jump ([`firmware_mode`]), what the firmware's own ESP header
//! asks for. QIO or QOUT: the chip's QE bit set if clear (only that bit
//! written, on the XTAL). 80 MHz (ES7): the CPU moved to the PLL at
//! 80 MHz, so the APB and the ROM's SPI clock divider give twice the
//! speed, with ESP-IDF's timing for it, then the SPI clock equal to the
//! APB (80 MHz), then QIO. Each step's read-backs through the cache and by
//! the ROM must equal the ROM's reads of the same bytes from before any
//! change; if not, every register the path touched is put back (the CPU
//! on the XTAL) and the round-5 path runs: QIO or DIO at the ROM's
//! 40 MHz, read back the same way.
//!
//! Commands go out on SPI1 as user commands, the registers they use saved
//! and restored around each.

use oxiboot::esp::Map;
use oxiboot::esp_flash::{self, Freq, Mode, Qe, Setup, Status};

#[cfg(feature = "esp32-diag")]
mod diag;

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

/// The QIO switch on the XTAL (round 5), kept only if the cache and the ROM read the same bytes
/// as before it at every probe.
fn quad40(mode: Mode, reference: &[[u32; PROBE / 4]; 2]) -> bool {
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
    if same(reference) {
        return true;
    }
    for (r, v) in SAVED.into_iter().zip(saved) {
        reg_write(r, v);
    }
    false
}

/// What [`setup`] learnt: OxiBoot's own header (the ROM's mode and SPI
/// clock divider) and the flash chip's JEDEC id when plausible.
#[derive(Clone, Copy)]
pub struct Flash {
    /// OxiBoot's own header.
    pub own: Setup,
    /// The JEDEC id, if read plausibly.
    pub jedec: Option<u32>,
}

/// The flash's id and size to the ROM, at boot; says on UART0 what it
/// read. OxiBoot's own header stays DIO: the ROM reads OxiBoot in that
/// mode before any QE bit is set (round 4 bench: a QIO header does not
/// boot).
pub fn setup() -> Flash {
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
    Flash {
        own: s,
        jedec: id_ok.then_some(jedec),
    }
}

// --- 80 MHz: the CPU on the PLL (ES7) ----------------------------------------

/// The clock registers the PLL switch touches (ESP32 TRM; esp32 PAC 0.41.0
/// offsets): `RTC_CNTL_OPTIONS0` (the BBPLL's and the analog I2C's
/// power-down bits 6, 8, 10 and 18), `RTC_CNTL_CLK_CONF` (`SOC_CLK_SEL`,
/// bits 28:27, 0 XTAL, 1 PLL), `RTC_CNTL_REG` (`DIG_DBIAS_WAK`, bits
/// 13:11), `RTC_CNTL_STORE5` (the APB clock, for the firmware), DPORT
/// `CPU_PER_CONF` (`CPUPERIOD_SEL`, bits 1:0, 0 = PLL / 4 = 80 MHz) and
/// APB_CTRL `SYSCLK_CONF` (`PRE_DIV_CNT`, bits 9:0, the XTAL divider).
const RTC_OPTIONS0: u32 = 0x3FF4_8000;
const PLL_POWER_DOWN: u32 = (1 << 6) | (1 << 8) | (1 << 10) | (1 << 18);
const RTC_CLK_CONF: u32 = 0x3FF4_8070;
const SOC_CLK_SEL: u32 = 0x3 << 27;
const SOC_CLK_PLL: u32 = 1 << 27;
const RTC_REG: u32 = 0x3FF4_807C;
const DIG_DBIAS_WAK: u32 = 0x7 << 11;
const RTC_STORE5: u32 = 0x3FF4_80B4;
const CPU_PER_CONF: u32 = 0x3FF0_003C;
const SYSCLK_CONF: u32 = 0x3FF6_6000;
/// UART0's `CLKDIV` (its baud divider of the APB clock).
const UART0_CLKDIV: u32 = 0x3FF4_0014;
/// SPI `CTRL2` (CS hold and setup times) and the flash clock pad
/// (`IO_MUX_SD_CLK`, `FUN_DRV` at bits 11:10).
const CTRL2: u32 = 0x14;
const CS_SETUP: u32 = 1 << 5;
const CS_HOLD: u32 = 1 << 4;
const IO_MUX_SD_CLK: u32 = 0x3FF4_9060;
const FUN_DRV: u32 = 0x3 << 10;
/// The CPU clock on the PLL (320 MHz / 4) and the APB it gives.
const PLL_CPU_MHZ: u32 = 80;
const PLL_APB_HZ: u32 = 80_000_000;
const BAUD: u32 = 115_200;

// SAFETY: mask-ROM functions and data at the addresses build.rs provides
// (esp-rom-sys 0.1.5's ROM linker script); signatures as ESP-IDF's ROM
// header declares them. Each use says why it is sound.
unsafe extern "C" {
    fn rom_i2c_writeReg(block: u8, host: u8, reg: u8, data: u8);
    fn ets_update_cpu_frequency_rom(ticks_per_us: u32);
    fn ets_get_detected_xtal_freq() -> u32;
    fn uart_tx_wait_idle(uart: u8);
    fn uart_div_modify(uart: u8, div: u32);
    fn ets_delay_us(us: u32);
    static g_ticks_per_us_pro: u32;
    static mut g_rom_spiflash_dummy_len_plus: [u8; 2];
}

/// Every register the 80 MHz path changes, put back on a mismatch. The CPU
/// clock select is first, so the restore moves the CPU back to the XTAL
/// before anything else (the PLL is powered down after it).
const SAVED_FAST: [u32; 24] = [
    RTC_CLK_CONF,
    CPU_PER_CONF,
    SYSCLK_CONF,
    RTC_REG,
    RTC_OPTIONS0,
    RTC_STORE5,
    UART0_CLKDIV,
    SPI0 + CTRL,
    SPI0 + CTRL1,
    SPI0 + CTRL2,
    SPI0 + CLOCK,
    SPI0 + USER,
    SPI0 + USER1,
    SPI0 + USER2,
    SPI1 + CTRL,
    SPI1 + CTRL1,
    SPI1 + CTRL2,
    SPI1 + CLOCK,
    SPI1 + USER,
    SPI1 + USER1,
    SPI1 + USER2,
    IO_MUX_SD_DATA2,
    IO_MUX_SD_DATA3,
    IO_MUX_SD_CLK,
];

/// What the 80 MHz path saved: the registers, the ROM's dummy table and
/// its delay loop's ticks per us.
struct Snapshot {
    regs: [u32; 24],
    plus: [u8; 2],
    ticks: u32,
}

fn snapshot() -> Snapshot {
    // SAFETY: the ROM's data, plain reads; nothing else runs.
    let (plus, ticks) = unsafe {
        (
            core::ptr::read_volatile(&raw const g_rom_spiflash_dummy_len_plus),
            core::ptr::read_volatile(&raw const g_ticks_per_us_pro),
        )
    };
    Snapshot {
        regs: SAVED_FAST.map(reg_read),
        plus,
        ticks,
    }
}

/// Everything back as [`snapshot`] found it: the CPU on the XTAL first,
/// then the UART divider for that clock and the ROM's SPI timing.
fn restore(s: &Snapshot) {
    // SAFETY: the ROM's UART drain; the divider changes below.
    unsafe { uart_tx_wait_idle(0) };
    for (r, v) in SAVED_FAST.into_iter().zip(s.regs) {
        reg_write(r, v);
    }
    set_plus(s.plus);
    // SAFETY: the ROM's delay-loop calibration, back to the XTAL's value.
    unsafe { ets_update_cpu_frequency_rom(s.ticks) };
}

fn set_plus(p: [u8; 2]) {
    // SAFETY: the ROM's dummy table, read by its flash routines; nothing
    // runs beside OxiBoot (one core, no interrupt).
    unsafe { core::ptr::write_volatile(&raw mut g_rom_spiflash_dummy_len_plus, p) };
}

/// The BBPLL at 320 MHz and the CPU on it at 80 MHz (APB 80 MHz), with
/// the UART divider and the ROM's delay loop following. Runs from IRAM
/// with the cache off: nothing reads the flash while its clock doubles.
fn cpu_to_pll() {
    reg_write(RTC_OPTIONS0, reg_read(RTC_OPTIONS0) & !PLL_POWER_DOWN);
    reg_write(
        RTC_REG,
        (reg_read(RTC_REG) & !DIG_DBIAS_WAK) | (esp_flash::DBIAS_320M << 11),
    );
    for (reg, v) in esp_flash::BBPLL_320M_XTAL40 {
        // SAFETY: the ROM's internal-I2C write to the BBPLL block, with
        // the analog I2C powered up just above.
        unsafe { rom_i2c_writeReg(esp_flash::BBPLL_BLOCK, esp_flash::BBPLL_HOST, reg, v) };
    }
    // SAFETY: the ROM's busy wait (its loop still counts the XTAL) for the
    // lock, then its UART drain before the APB clock changes.
    unsafe {
        ets_delay_us(160);
        uart_tx_wait_idle(0);
    }
    reg_write(SYSCLK_CONF, reg_read(SYSCLK_CONF) & !0x3FF);
    reg_write(CPU_PER_CONF, reg_read(CPU_PER_CONF) & !0x3);
    reg_write(
        RTC_CLK_CONF,
        (reg_read(RTC_CLK_CONF) & !SOC_CLK_SEL) | SOC_CLK_PLL,
    );
    reg_write(RTC_STORE5, esp_flash::apb_store(PLL_APB_HZ));
    // SAFETY: the ROM's UART divider and delay-loop calibration for the
    // clocks just set.
    unsafe {
        uart_div_modify(0, (PLL_APB_HZ << 4) / BAUD);
        ets_update_cpu_frequency_rom(PLL_CPU_MHZ);
        ets_delay_us(10);
    }
}

/// SPI0's dummy cycles for the read mode it is in, with `plus` extra
/// cycles, and the ROM's table to match (its SPI1 reads).
fn set_dummy(plus: u8) {
    set_plus([plus, plus]);
    if let Some((cycles, addr)) = esp_flash::dummy_with(reg_read(SPI0 + CTRL), plus) {
        reg_write(
            SPI0 + USER1,
            esp_flash::with_dummy(reg_read(SPI0 + USER1), cycles, addr),
        );
    }
}

/// ESP-IDF's flash timing for the speed `f` gives on the PLL's APB, but
/// the dummy cycles: CS hold and setup on SPI0 and SPI1 and the clock
/// pad's drive; at 80 MHz also the SPI clock equal to the APB on both.
/// Below 80 MHz the ROM's divider stays.
fn tune(f: Freq) {
    for spi in [SPI0, SPI1] {
        if f == Freq::M80 {
            reg_write(spi + CLOCK, esp_flash::CLK_EQU_SYSCLK);
        }
        reg_write(spi + USER, reg_read(spi + USER) | CS_HOLD | CS_SETUP);
        // HOLD_TIME (7:4) 1, SETUP_TIME (3:0) 0.
        reg_write(spi + CTRL2, (reg_read(spi + CTRL2) & !0xFF) | (1 << 4));
    }
    reg_write(
        IO_MUX_SD_CLK,
        (reg_read(IO_MUX_SD_CLK) & !FUN_DRV) | (esp_flash::drive(f) << 10),
    );
}

/// The probes read the same through the cache and by the ROM as before.
fn same(reference: &[[u32; PROBE / 4]; 2]) -> bool {
    probes()
        .iter()
        .zip(reference)
        .all(|(&at, r)| cache_read(at) == *r && rom_read(at).as_ref() == Some(r))
}

/// The first extra dummy count of [`esp_flash::plus_tries`] at `f` that
/// reads back; `None`: none did.
fn settle(f: Freq, reference: &[[u32; PROBE / 4]; 2]) -> Option<u8> {
    esp_flash::plus_tries(f).find(|&p| {
        set_dummy(p);
        same(reference)
    })
}

/// The 80 MHz path: the CPU on the PLL, the flash first at the speed
/// OxiBoot's own header gives there, then at 80 MHz, then (`quad`) in
/// QIO, each with the first extra dummy count that reads back. Any
/// mismatch puts every register back (the CPU on the XTAL, the ROM's
/// timing) and says where it stopped. `Ok`: the extra dummy count kept.
fn fast(
    own: Setup,
    quad: Option<Mode>,
    reference: &[[u32; PROBE / 4]; 2],
) -> Result<u8, &'static str> {
    if !esp_flash::xtal_40(xtal()) {
        return Err(NOT_40);
    }
    let saved = snapshot();
    cpu_to_pll();
    #[cfg(feature = "esp32-diag")]
    diag::run(&saved, reference);
    tune(own.freq);
    if settle(own.freq, reference).is_none() {
        restore(&saved);
        return Err("read-back differs on the PLL");
    }
    tune(Freq::M80);
    let Some(mut plus) = settle(Freq::M80, reference) else {
        restore(&saved);
        return Err("read-back differs at 80 MHz");
    };
    if let Some(m) = quad {
        let rom = if m == Mode::Qout { ROM_QOUT } else { ROM_QIO };
        // SAFETY: the ROM switches SPI0/SPI1's read mode with the QE bit
        // set (checked by the caller) on the default pins; the cache is off.
        unsafe {
            esp_rom_spiflash_config_readmode(rom);
            esp_rom_spiflash_select_qio_pins(WP_GPIO, DEFAULT_SPI_PINS);
        }
        let Some(p) = settle(Freq::M80, reference) else {
            restore(&saved);
            return Err("read-back differs in QIO at 80 MHz");
        };
        plus = p;
    }
    Ok(plus)
}

/// The refusal [`fast`] gives for another crystal (the line then shows
/// the ROM's value).
const NOT_40: &str = "crystal not 40 MHz: ";

/// The crystal frequency the ROM detected.
fn xtal() -> u32 {
    // SAFETY: the ROM's record of the crystal it measured; no side effect.
    unsafe { ets_get_detected_xtal_freq() }
}

fn mode_name(m: Mode) -> &'static str {
    match m {
        Mode::Qio => "QIO",
        Mode::Qout => "QOUT",
        Mode::Dio => "DIO",
        Mode::Dout => "DOUT",
    }
}

/// The read mode and clock the firmware's own ESP header asks for
/// (`flash`: its bytes 2 and 3), set just before the jump, after the check
/// and the copies, with the PRO CPU's cache off. QIO or QOUT: the chip's
/// QE bit first (only that bit, only when clear). 80 MHz: [`fast`]. If
/// that is refused, or 80 MHz was not asked, the round-5 path: the ROM's
/// clock on the XTAL (40 MHz from a DIO 40 header) and, for a quad mode,
/// the ROM's switch, kept only if the read-back matches. One line on
/// UART0 says what was asked and what runs.
pub fn firmware_mode(flash: (u8, u8), f: &Flash) {
    let want = Setup::from_header(flash.0, flash.1);
    let m80 = want.freq == Freq::M80;
    if !want.quad() && !m80 {
        return;
    }
    say("oxiboot: firmware asks ");
    say(mode_name(want.mode));
    say(if m80 { " 80 MHz: " } else { " 40 MHz: " });
    let at = probes();
    let (Some(a), Some(b)) = (rom_read(at[0]), rom_read(at[1])) else {
        say("probe read failed, the ROM's DIO 40 MHz kept\r\n");
        return;
    };
    let reference = [a, b];
    let quad = if want.quad() {
        match f.jedec.and_then(esp_flash::qe_rule) {
            Some(q) if quad_enable(q) => true,
            Some(_) => {
                say("QE bit not set; ");
                false
            }
            None if f.jedec.is_some() => {
                say("no QE rule for this chip; ");
                false
            }
            None => {
                say("flash id unknown; ");
                false
            }
        }
    } else {
        false
    };
    if m80 {
        match fast(f.own, quad.then_some(want.mode), &reference) {
            Ok(plus) => {
                say(if quad { mode_name(want.mode) } else { "DIO" });
                say(" 80 MHz, CPU on the PLL at 80 MHz (extra dummy ");
                say(["0", "1", "2", "3"][usize::from(plus & 3)]);
                say(", spi0 clock ");
                hex(reg_read(SPI0 + CLOCK));
                say(")\r\n");
                return;
            }
            Err(why) => {
                say("80 MHz refused (");
                say(why);
                if why == NOT_40 {
                    hex(xtal());
                }
                say("); ");
            }
        }
    }
    if quad && quad40(want.mode, &reference) {
        say(mode_name(want.mode));
        say(" 40 MHz\r\n");
    } else if quad {
        say("QIO read-back differs, DIO 40 MHz\r\n");
    } else {
        say("DIO 40 MHz\r\n");
    }
}
