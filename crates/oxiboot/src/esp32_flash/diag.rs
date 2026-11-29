// SPDX-License-Identifier: BSD-3-Clause
//! ES7 bench diagnostic (feature `esp32-diag`, never released): run on the
//! PLL, just after the switch, before [`super::fast`] tunes anything. It
//! prints the clock and SPI registers. It then sweeps the extra dummy
//! cycles (0..=3) at the ROM's divider and at the SPI clock equal to the
//! APB, with the ROM's CS timing and drive kept or with ESP-IDF's, and
//! says for each whether the cache (SPI0) and the ROM (SPI1) read the
//! reference word. Every SPI register is put back after each try, so the
//! normal path runs afterwards exactly as without the feature.

use super::*;

fn word(label: &str, v: u32) {
    say(label);
    hex(v);
}

/// The SPI registers back as the snapshot holds them (the clock registers
/// before them in [`SAVED_FAST`] stay: the CPU stays on the PLL).
fn restore_spi(s: &Snapshot) {
    for (r, v) in SAVED_FAST.into_iter().zip(s.regs).skip(7) {
        reg_write(r, v);
    }
    set_plus(s.plus);
}

/// One try: `plus` extra dummy cycles on SPI0 (on the base the ROM's mode
/// gives) and in the ROM's table; `m80`: SPI clock equal to the APB;
/// `idf`: ESP-IDF's CS timing and drive. Prints `c`/`-` for the cache's
/// read and `r`/`-` for the ROM's, then the cache's and the ROM's first
/// words.
fn one(s: &Snapshot, at: u32, reference: u32, plus: u8, m80: bool, idf: bool) {
    restore_spi(s);
    set_plus([plus, plus]);
    for spi in [SPI0, SPI1] {
        if m80 {
            reg_write(spi + CLOCK, esp_flash::CLK_EQU_SYSCLK);
        }
        if idf {
            reg_write(spi + USER, reg_read(spi + USER) | CS_HOLD | CS_SETUP);
            reg_write(spi + CTRL2, (reg_read(spi + CTRL2) & !0xFF) | (1 << 4));
        }
    }
    if idf {
        let f = if m80 { Freq::M80 } else { Freq::M40 };
        reg_write(
            IO_MUX_SD_CLK,
            (reg_read(IO_MUX_SD_CLK) & !FUN_DRV) | (esp_flash::drive(f) << 10),
        );
    }
    // The base for the ROM's mode: ESP-IDF's table with no extra cycle.
    if let Some((base, addr)) = esp_flash::dummy(reg_read(SPI0 + CTRL), Freq::M20) {
        reg_write(
            SPI0 + USER1,
            esp_flash::with_dummy(reg_read(SPI0 + USER1), base + plus, addr),
        );
    }
    let c = cache_read(at)[0];
    let r = rom_read(at).map_or(0xDEAD_BEEF, |b| b[0]);
    say(" p");
    say(["0", "1", "2", "3"][usize::from(plus & 3)]);
    say(if c == reference { "c" } else { "-" });
    say(if r == reference { "r" } else { "-" });
    word(" ", c);
    word("/", r);
}

/// The sweep, then every SPI register back.
pub(super) fn run(s: &Snapshot, reference: &[[u32; PROBE / 4]; 2]) {
    let at = probes()[0];
    let want = reference[0][0];
    say("\r\noxiboot: diag on the PLL (this line legible: UART on an 80 MHz APB)\r\n");
    word("oxiboot: diag clk_conf ", reg_read(RTC_CLK_CONF));
    word(" cpu_per ", reg_read(CPU_PER_CONF));
    word(" sysclk ", reg_read(SYSCLK_CONF));
    word(" options0 ", reg_read(RTC_OPTIONS0));
    word(" xtal ", xtal());
    say("\r\n");
    for (name, spi) in [("oxiboot: diag spi0", SPI0), ("oxiboot: diag spi1", SPI1)] {
        say(name);
        word(" ctrl ", reg_read(spi + CTRL));
        word(" clock ", reg_read(spi + CLOCK));
        word(" user ", reg_read(spi + USER));
        word(" user1 ", reg_read(spi + USER1));
        word(" ctrl2 ", reg_read(spi + CTRL2));
        say("\r\n");
    }
    word(
        "oxiboot: diag plus ",
        u32::from(s.plus[0]) | (u32::from(s.plus[1]) << 8),
    );
    word(" sd_clk ", reg_read(IO_MUX_SD_CLK));
    word(" want ", want);
    say("\r\n");
    for (name, m80) in [("rom-div", false), ("80", true)] {
        for idf in [false, true] {
            say("oxiboot: diag ");
            say(name);
            say(if idf { " idf" } else { " rom" });
            for p in 0..=3 {
                one(s, at, want, p, m80, idf);
            }
            say("\r\n");
        }
    }
    restore_spi(s);
}
