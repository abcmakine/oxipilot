// SPDX-License-Identifier: BSD-3-Clause
//! Status LED of the board (`[board] led` in the board file): what the
//! vehicle is doing, readable without a ground station.
//!
//! | Pattern | Meaning |
//! |---|---|
//! | short flash once a second | disarmed, ready |
//! | two short flashes a second | disarmed, motor test or bench profile |
//! | on | armed |
//! | fast blink (5 Hz) | failsafe (SafetyOverride) |
//! | very fast blink (10 Hz) | boot or firmware check failed: do not fly (not for a board image without a crystal, a warning) |
//!
//! A board whose control loop has stopped shows whatever the LED had last
//! (the task runs on the I/O executor); a frozen LED is a fault too.

use core::sync::atomic::Ordering;
use core_types::FlightMode;

use platform_embassy::gpio::Pin;

/// The LED pin and its polarity.
#[derive(Clone, Copy)]
pub struct Led {
    pin: Pin,
    active_low: bool,
}

impl Led {
    /// From the board image; `None` when the board names no LED.
    pub fn from_image(b: &oxi_board::image::BoardImage) -> Option<Self> {
        let pin = Pin::from_code(b.led)?;
        let led = Self {
            pin,
            active_low: b.led_active_low,
        };
        pin.output(led.level(false));
        Some(led)
    }

    const fn level(self, on: bool) -> bool {
        on != self.active_low
    }

    fn set(self, on: bool) {
        self.pin.set(self.level(on));
    }
}

/// Whether the LED is on at `ms` into a one-second cycle.
fn pattern(ms: u64) -> bool {
    // A board without a crystal is a warning, not a fault (`boot_fault`):
    // it shows the normal patterns.
    let faulty = crate::boot::boot_fault() || crate::boot::FW_CRC.load(Ordering::Relaxed) == 2;
    if faulty {
        return ms % 100 < 50;
    }
    let o = crate::shared::OUTPUTS.latest();
    match o.map(|o| o.mode) {
        Some(FlightMode::SafetyOverride) => ms % 200 < 100,
        Some(m) if m.allows_armed() => true,
        _ => {
            let busy = crate::shared::BENCH.load(Ordering::Relaxed)
                || crate::motors::TEST_OUTPUT.load(Ordering::Relaxed) != 0;
            ms < 60 || (busy && (200..260).contains(&ms))
        }
    }
}

/// Drives the LED, 50 times a second.
#[embassy_executor::task]
pub async fn task(led: Led) -> ! {
    loop {
        let ms = embassy_time::Instant::now().as_millis() % 1000;
        led.set(pattern(ms));
        embassy_time::Timer::after_millis(20).await;
    }
}
