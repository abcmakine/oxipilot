// SPDX-License-Identifier: BSD-3-Clause
//! The barometer task: the chip probed by its id, then read at its rate.

use core::sync::atomic::Ordering;
use core_types::Timestamp;

use oxi_drivers::Baro as _;

use crate::shared::{BARO, BARO_CHIP, BARO_ERRORS, BARO_RUNNING, BARO_STATE};
use crate::target::{BaroDev, BaroStart};

/// Barometer I/O (ADR-0002: I/O is async, the control loop is not): find
/// the chip, then a sample every 31 ms (32 Hz chip rate) to the control
/// loop. A bus error is counted and the read retried.
#[embassy_executor::task]
pub(crate) async fn baro_task(start: BaroStart, t0_us: u64) -> ! {
    let mut dev = crate::target::start_baro(start).await;
    let chip = BaroDev::IDS
        .iter()
        .position(|&i| i == dev.id())
        .map_or(0, |i| i + 1);
    BARO_CHIP.store(u8::try_from(chip).unwrap_or(0), Ordering::Relaxed);
    BARO_STATE.store(BARO_RUNNING, Ordering::Relaxed);
    loop {
        embassy_time::Timer::after_millis(31).await;
        let now = embassy_time::Instant::now().as_micros();
        let t = Timestamp::from_micros(now.saturating_sub(t0_us));
        match dev.read(t) {
            Ok(s) => BARO.publish(s),
            Err(oxi_drivers::DriverError::DataNotReady) => {}
            Err(_) => {
                let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}
