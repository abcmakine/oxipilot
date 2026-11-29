// SPDX-License-Identifier: BSD-3-Clause
//! OxiBoot on the ESP32 family (ADR-0042 "ESP32 family", OB-E1): the
//! second-stage bootloader the mask ROM loads from flash `0x1000`.
//!
//! 1. Clear `.bss`; turn off the flash-boot watchdogs the ROM armed (timer
//!    group 0 and RTC; the firmware arms its own); mask and clear the RTC
//!    interrupts; set the SPI flash up for the mode and clock of OxiBoot's
//!    own header (`esp32_flash`).
//! 2. Map slot A into the data bus's flash window through the PRO CPU's
//!    cache and check it there ([`oxiboot::esp::firmware`]).
//! 3. Refused: say why on UART0 and stay (the UART update path is OB-E2).
//! 4. Accepted: copy its RAM segments, map its IROM and DROM runs into
//!    both CPUs' MMU tables (the firmware turns the APP CPU's cache on
//!    itself and relies on its table), set UART0's divider for the
//!    firmware's 80 MHz APB clock, jump to its entry on the ROM's stack.
//!
//! Every hardware access goes through the ROM's own functions or a
//! register named below; nothing else on the chip is touched.

use oxiboot::check::Refusal;
use oxiboot::chip::{CHIP, OWN_RAM, VERSION};
use oxiboot::esp::{self, Map, Plan};

/// The data bus's flash window, where slot A is read during the check.
pub(crate) const DROM_BASE: u32 = 0x3F40_0000;
/// Pages the data bus window holds (4 MB).
const DROM_PAGES: u32 = 64;
/// The cache's page, KB, as the ROM's `cache_flash_mmu_set` takes it.
const PAGE_KB: i32 = 64;
/// The PRO CPU and the APP CPU.
const PRO: i32 = 0;
const APP: i32 = 1;

/// DPORT `PRO_CACHE_CTRL1` and `APP_CACHE_CTRL1` (esp32 PAC 0.41.0,
/// `dport::{pro,app}_cache_ctrl1`): bit 0 masks the cache's IRAM0 region
/// (`0x4000_0000..0x4040_0000`, which holds the firmware's code window
/// `0x400D_0000..`), bit 4 DROM0 (`0x3F40_0000..`). Bit 2, IROM0, is
/// `0x4080_0000..`, which no firmware uses: clearing it instead of IRAM0
/// left code fetches masked (OB-E1 bench, IllegalInstruction at
/// `0x400d1d5a`).
const PRO_CACHE_CTRL1: u32 = 0x3FF0_0044;
const APP_CACHE_CTRL1: u32 = 0x3FF0_005C;
const MASK_IRAM0: u32 = 1 << 0;
const MASK_DROM0: u32 = 1 << 4;
/// `APP_CACHE_CTRL1.APP_CACHE_MMU_IA_CLR` (bit 13): held set while the APP
/// CPU's MMU table is reset, ESP-IDF's work-around for a hardware fault of
/// that reset.
const APP_MMU_IA_CLR: u32 = 1 << 13;

/// `RTC_CNTL_INT_ENA` and `RTC_CNTL_INT_CLR` (esp32 PAC 0.41.0,
/// `rtc_cntl`): ESP-IDF's bootloader leaves every RTC interrupt masked and
/// cleared.
const RTC_INT_ENA: u32 = 0x3FF4_803C;
const RTC_INT_CLR: u32 = 0x3FF4_8048;

/// Timer group 0's watchdog: `WDTCONFIG0` and `WDTWPROTECT` (esp32 PAC
/// 0.41.0, `timg0`); enable bit 31, flash-boot mode bit 14.
const TIMG0_WDTCONFIG0: u32 = 0x3FF5_F048;
const TIMG0_WDTWPROTECT: u32 = 0x3FF5_F064;
/// The RTC watchdog (`rtc_cntl`): enable bit 31, flash-boot mode bit 10.
const RTC_WDTCONFIG0: u32 = 0x3FF4_808C;
const RTC_WDTWPROTECT: u32 = 0x3FF4_80A4;
/// The key that unlocks a watchdog's registers (ESP32 TRM).
const WDT_KEY: u32 = 0x50D8_3AA1;

/// The firmware's APB clock and the console's baud rate (ADR-0042 "ESP32
/// family", hand-over step 6).
const APB_HZ: u32 = 80_000_000;
const BAUD: u32 = 115_200;

// SAFETY: the mask ROM's functions with the signatures ESP-IDF declares
// for them, at the addresses build.rs provides (esp-rom-sys 0.1.5's ROM
// linker script); every call site below says why its use is sound.
unsafe extern "C" {
    fn Cache_Read_Enable_rom(cpu: i32);
    fn Cache_Read_Disable_rom(cpu: i32);
    fn Cache_Flush_rom(cpu: i32);
    fn cache_flash_mmu_set_rom(
        cpu: i32,
        pid: i32,
        vaddr: u32,
        paddr: u32,
        psize: i32,
        num: i32,
    ) -> i32;
    fn mmu_init(cpu: i32);
    fn uart_tx_one_char(c: u8) -> i32;
    fn uart_tx_wait_idle(uart: u8);
    fn uart_div_modify(uart: u8, div: u32);
    fn ets_delay_us(us: u32);
}

// SAFETY: the link script's `.bss` bounds (build.rs `esp32_x`), only
// used as addresses by `clear_bss`.
unsafe extern "C" {
    static mut _bss_start: u32;
    static mut _bss_end: u32;
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    say("oxiboot: panic\r\n");
    stay()
}

pub(crate) fn reg_write(addr: u32, v: u32) {
    // SAFETY: `addr` is one of the peripheral registers named above (a
    // fixed, aligned MMIO address on every ESP32); a volatile store is the
    // only way to reach it and touches no Rust memory.
    unsafe { core::ptr::write_volatile(addr as *mut u32, v) }
}

pub(crate) fn reg_read(addr: u32) -> u32 {
    // SAFETY: as `reg_write`, a volatile load of a fixed MMIO register.
    unsafe { core::ptr::read_volatile(addr as *const u32) }
}

// --- console ---------------------------------------------------------------

pub(crate) fn say(s: &str) {
    for b in s.bytes() {
        // SAFETY: the ROM's UART0 transmit routine, at its ROM address; it
        // only waits for FIFO room and writes the byte.
        unsafe {
            uart_tx_one_char(b);
        }
    }
}

pub(crate) fn hex(v: u32) {
    let mut b = [0u8; 10];
    b[0] = b'0';
    b[1] = b'x';
    for i in 0..8 {
        let n = ((v >> (28 - 4 * i)) & 0xF) as u8;
        b[2 + i] = if n < 10 { b'0' + n } else { b'a' + n - 10 };
    }
    say(core::str::from_utf8(&b).unwrap_or("?"));
}

fn refusal(r: Refusal) -> &'static str {
    match r {
        Refusal::Format(_) => "format or hash",
        Refusal::NoIdentity => "no identity",
        Refusal::OtherChip => "another chip",
        Refusal::OtherLayout => "another layout",
        Refusal::OxiBootTooOld => "needs a newer OxiBoot",
        Refusal::LoadAddress => "load address",
        Refusal::Header => "header",
        Refusal::TooLarge => "too large",
        Refusal::Vectors => "entry point or segments",
        Refusal::PreviewMismatch => "identity preview",
        Refusal::BoardImage => "board image",
    }
}

/// Nothing to start: wait (OB-E2 receives an update here).
fn stay() -> ! {
    loop {
        // SAFETY: the ROM's busy wait; no side effect.
        unsafe { ets_delay_us(1_000_000) };
    }
}

// --- start-up ----------------------------------------------------------------

fn clear_bss() {
    // SAFETY: `_bss_start.._bss_end` is OxiBoot's own `.bss` in its DRAM
    // (the generated link script), word aligned; nothing has read it yet
    // and nothing else owns it.
    unsafe {
        let mut p = &raw mut _bss_start;
        let end = &raw mut _bss_end;
        while p < end {
            core::ptr::write_volatile(p, 0);
            p = p.add(1);
        }
    }
}

fn watchdogs_off() {
    for (config, protect, flashboot) in [
        (TIMG0_WDTCONFIG0, TIMG0_WDTWPROTECT, 1 << 14),
        (RTC_WDTCONFIG0, RTC_WDTWPROTECT, 1 << 10),
    ] {
        reg_write(protect, WDT_KEY);
        reg_write(config, reg_read(config) & !((1 << 31) | flashboot));
        reg_write(protect, 0);
    }
}

/// Maps `runs` (vaddr, paddr, pages) into both CPUs' MMU tables, every
/// other entry invalid, unmasks IRAM0 and DROM0 for both, and turns the
/// PRO CPU's cache on. The APP CPU's cache stays off: OxiBoot runs from
/// its cache block, and the firmware turns it on when it starts that CPU.
pub(crate) fn cache_map(runs: &[Option<Map>]) -> bool {
    let mut ok = true;
    // SAFETY: the ROM's cache and MMU routines, run from IRAM (OxiBoot
    // executes from the APP CPU's cache block, not through a cache), with
    // the PRO CPU's cache off while the tables change; the APP CPU is held
    // in reset and its cache is off.
    unsafe {
        Cache_Read_Disable_rom(PRO);
        Cache_Flush_rom(PRO);
        for cpu in [PRO, APP] {
            if cpu == APP {
                reg_write(APP_CACHE_CTRL1, reg_read(APP_CACHE_CTRL1) | APP_MMU_IA_CLR);
                mmu_init(cpu);
                reg_write(APP_CACHE_CTRL1, reg_read(APP_CACHE_CTRL1) & !APP_MMU_IA_CLR);
            } else {
                mmu_init(cpu);
            }
            for m in runs.iter().flatten() {
                let n = i32::try_from(m.pages).unwrap_or(0);
                ok &= cache_flash_mmu_set_rom(cpu, 0, m.vaddr, m.paddr, PAGE_KB, n) == 0;
            }
        }
    }
    for ctrl in [PRO_CACHE_CTRL1, APP_CACHE_CTRL1] {
        reg_write(ctrl, reg_read(ctrl) & !(MASK_IRAM0 | MASK_DROM0));
    }
    // SAFETY: as above; the table is complete.
    unsafe { Cache_Read_Enable_rom(PRO) };
    ok
}

/// The PRO CPU's cache off and empty.
pub(crate) fn cache_off() {
    // SAFETY: the ROM's cache routines for CPU 0, run from IRAM (OxiBoot
    // does not execute through this cache).
    unsafe {
        Cache_Read_Disable_rom(PRO);
        Cache_Flush_rom(PRO);
    }
}

/// Slot A as bytes through the data bus window.
fn slot() -> Option<&'static [u8]> {
    let pages = CHIP
        .slot_a
        .length
        .div_ceil(oxi_board::fwstamp::esp::PAGE)
        .min(DROM_PAGES);
    let run = Map {
        vaddr: DROM_BASE,
        paddr: CHIP.slot_a.origin,
        pages,
    };
    if !cache_map(&[Some(run)]) {
        return None;
    }
    // SAFETY: `DROM_BASE..DROM_BASE + slot_a.length` is now mapped (just
    // above) onto slot A's flash and read-only; the slice is dropped
    // before the mapping changes (`start` remaps only after the copies).
    Some(unsafe {
        core::slice::from_raw_parts(DROM_BASE as *const u8, CHIP.slot_a.length as usize)
    })
}

fn copy(plan: &Plan, slot: &[u8]) {
    for c in &plan.copies[..plan.count] {
        let src = &slot[c.src as usize..(c.src + c.len) as usize];
        for (i, w) in src.chunks_exact(4).enumerate() {
            let v = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
            // SAFETY: `esp::plan` put `c.dst..c.dst + c.len` wholly inside
            // a RAM region a firmware may load into and outside OxiBoot's
            // own RAM, on words (IRAM takes word stores only); nothing of
            // OxiBoot lives there.
            unsafe { core::ptr::write_volatile((c.dst as *mut u32).add(i), v) };
        }
    }
}

fn start(plan: &Plan) -> ! {
    if !cache_map(&[plan.drom, plan.irom]) {
        say("oxiboot: cache map refused\r\n");
        stay();
    }
    say("oxiboot: start ");
    hex(plan.entry);
    say("\r\n");
    // SAFETY: the ROM's UART routines: drain the FIFO at today's divider,
    // then set it for the 80 MHz APB the firmware switches to.
    unsafe {
        uart_tx_wait_idle(0);
        uart_div_modify(0, (APB_HZ << 4) / BAUD);
    }
    // SAFETY: `plan.entry` lies inside a code segment just copied to IRAM
    // or mapped from flash (`esp::plan`); the firmware's start-up code is
    // a C-ABI function that never returns and sets its own stack, vector
    // base and clocks. Nothing of OxiBoot is used after this call.
    let entry: extern "C" fn() -> ! = unsafe { core::mem::transmute(plan.entry as usize) };
    entry()
}

/// The ROM's jump target (the image header's entry, `ENTRY` in the link).
#[unsafe(no_mangle)]
extern "C" fn oxiboot_start() -> ! {
    clear_bss();
    watchdogs_off();
    reg_write(RTC_INT_ENA, 0);
    reg_write(RTC_INT_CLR, u32::MAX);
    say("\r\noxiboot ");
    hex(VERSION);
    say(" ");
    say(CHIP.mcu);
    say(" ");
    say(CHIP.layout_name);
    say("\r\n");
    // The flash set-up changes SPI0 under the cache: the cache is off and
    // empty until `slot` maps it again.
    cache_off();
    let flash = crate::esp32_flash::setup();
    let Some(slot) = slot() else {
        say("oxiboot: slot map refused\r\n");
        stay();
    };
    match esp::firmware(slot, &CHIP, VERSION, OWN_RAM) {
        Ok(plan) => {
            copy(&plan, slot);
            // The slot's view ends here: the mode switch remaps the cache.
            cache_off();
            crate::esp32_flash::firmware_mode(plan.flash, &flash);
            start(&plan)
        }
        Err(r) => {
            say("oxiboot: no firmware started: ");
            say(refusal(r));
            say("\r\n");
            stay()
        }
    }
}
