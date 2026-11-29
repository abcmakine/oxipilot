// SPDX-License-Identifier: BSD-3-Clause
//! The flight of `esp32_sih::fly` on an ESP32 at 240 MHz, timed by the
//! chip's clock; the report goes to UART0 (the USB serial bridge) and is
//! printed again every five seconds, so a monitor opened late still sees it.
#![no_std]
#![no_main]

use core::fmt::Write;

use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::main;
use esp_hal::time::{Duration, Instant};

esp_bootloader_esp_idf::esp_app_desc!();

struct Uart;

impl Write for Uart {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        esp_println::print!("{s}");
        Ok(())
    }
}

#[main]
fn main() -> ! {
    let _p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    esp_println::println!("oxipilot sih: flying 22 s of simulated time");
    let start = Instant::now();
    let report = esp32_sih::fly(|| start.elapsed().as_micros());
    let wall = start.elapsed().as_millis();
    loop {
        let _ = esp32_sih::write_report(&mut Uart, "esp32 (xtensa lx6, 240 MHz)", &report);
        esp_println::println!("wall time    : {wall} ms for 22 s simulated\n");
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(5) {}
    }
}
