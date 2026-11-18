// SPDX-License-Identifier: GPL-3.0-or-later
//! Battery voltage (roadmap B1): the board image's battery pin, read by
//! ADC1 ten times a second in an I/O task (never in the control
//! interrupt), scaled by `BAT_V_SCALE` and handed to the core as a
//! `BatterySample` through [`SAMPLE`]. A board image without a battery pin
//! starts no task, and the core then sees no battery at all.
//!
//! Not verified on the board: the pin, the 11:1 default divider and the
//! 3.3 V reference are as the board file and the usual wiring say; the
//! book's testing page has the multimeter check.

use core::sync::atomic::{AtomicU32, Ordering};

use core_types::{BatterySample, SensorId, Timestamp};
use oxi_board::image::BoardImage;
use oxi_bus::Topic;
use oxi_hal::adc::Adc as _;
use platform_embassy::adc::Adc1;
use platform_embassy::gpio::Pin;

/// The latest sample (time set by the control loop when it takes it).
pub static SAMPLE: Topic<BatterySample, 1> = Topic::new();
/// Latest pack voltage, mV, for telemetry; `u32::MAX`: none yet.
pub static PACK_MV: AtomicU32 = AtomicU32::new(u32::MAX);
/// Conversions that timed out.
pub static ERRORS: AtomicU32 = AtomicU32::new(0);

/// Conversions averaged into one sample (23 us each).
const AVERAGE: u32 = 8;
/// Sample period, ms.
const PERIOD_MS: u64 = 100;

/// The battery input of the board: ADC1 and its channel.
pub struct Monitor {
    adc: Adc1,
    channel: u8,
}

/// Sets the battery pin up when the board image has one.
pub fn setup(b: &BoardImage) -> Option<Monitor> {
    let a = b.battery_adc;
    if !a.is_some() {
        return None;
    }
    let pin = Pin::from_code(a.pin)?;
    Some(Monitor {
        adc: Adc1::new(&[pin]),
        channel: a.channel,
    })
}

/// Pack voltage from the millivolts at the pin and the divider scale; a
/// scale that is not finite or not positive is the 11:1 default.
fn pack_v(pin_mv: u32, scale: f32) -> f32 {
    let k = if scale.is_finite() && scale > 0.0 {
        scale
    } else {
        11.0
    };
    #[allow(clippy::cast_precision_loss, reason = "at most 3300")]
    let v = pin_mv as f32 / 1000.0;
    v * k
}

/// Reads, averages and publishes one sample every [`PERIOD_MS`].
#[embassy_executor::task]
pub async fn task(mut m: Monitor) -> ! {
    loop {
        embassy_time::Timer::after_millis(PERIOD_MS).await;
        let mut sum = 0u32;
        let mut n = 0u32;
        for _ in 0..AVERAGE {
            match m.adc.read_mv(m.channel) {
                Ok(mv) => {
                    sum += u32::from(mv);
                    n += 1;
                }
                Err(_) => {
                    let _ = ERRORS.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
        if n == 0 {
            continue;
        }
        let scale = crate::params::TABLE
            .latest()
            .map_or(11.0, |p| p.f32(core_autopilot::params::BAT_V_SCALE));
        let v = pack_v(sum / n, scale);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "a pack voltage, positive and small"
        )]
        PACK_MV.store((v * 1000.0) as u32, Ordering::Relaxed);
        SAMPLE.publish(BatterySample {
            t: Timestamp::ZERO,
            id: SensorId(0),
            voltage_v: v,
            current_a: None,
        });
    }
}

/// Pack voltage for SYS_STATUS, V; `None` without a reading, and when the
/// reading is under the core's "a pack is there" level: on USB power alone
/// the sense pin floats (0.75 V seen on the bench, 2026-11-18) and that is
/// no battery, not a healthy one.
pub fn voltage_v() -> Option<f32> {
    let mv = PACK_MV.load(Ordering::Relaxed);
    #[allow(clippy::cast_precision_loss, reason = "millivolts")]
    (mv != u32::MAX)
        .then(|| mv as f32 / 1000.0)
        .filter(|v| *v >= core_autopilot::battery::PRESENT_V)
}
