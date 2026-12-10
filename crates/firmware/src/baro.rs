// SPDX-License-Identifier: BSD-3-Clause
//! The barometer task: the chip probed by its id, then read at its rate.

use core::sync::atomic::Ordering;
#[cfg(oxi_family = "stm32f4")]
use core_types::SensorId;
use core_types::Timestamp;

use oxi_drivers::Baro as _;
#[cfg(oxi_family = "stm32f4")]
use oxi_drivers::BusHandle;

#[cfg(oxi_family = "stm32f4")]
use crate::shared::BARO_PROBING;
use crate::shared::{BARO, BARO_CHIP, BARO_ERRORS, BARO_RUNNING, BARO_STATE};
use crate::target::{BaroDev, BaroStart};

/// Probes the candidates every 100 ms until one answers by its chip id.
#[cfg(oxi_family = "stm32f4")]
pub(crate) async fn start_baro(p: crate::target::setup::BaroProbe) -> BaroDev {
    let names: [&str; 1 + oxi_board::image::MAX_ALTERNATIVES] =
        core::array::from_fn(|i| p.candidates[i].as_str());
    let mut bus = BusHandle::I2c(p.bus, p.addr);
    loop {
        match oxi_drivers::baro::probe(bus, &names, SensorId(0)) {
            Ok(d) => return d,
            Err(b) => bus = b,
        }
        let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
        BARO_STATE.store(BARO_PROBING, Ordering::Relaxed);
        embassy_time::Timer::after_millis(100).await;
    }
}

/// Probes the candidates every 100 ms until one answers by its chip id
/// (the F4's probe; the bus may be SPI here).
#[cfg(not(oxi_family = "stm32f4"))]
pub(crate) async fn start_baro(p: crate::sensors::BaroProbe) -> BaroDev {
    let names: [&str; 1 + oxi_board::image::MAX_ALTERNATIVES] =
        core::array::from_fn(|i| p.candidates[i].as_str());
    let mut bus = p.bus;
    loop {
        match oxi_drivers::baro::probe(bus, &names, core_types::SensorId(0)) {
            Ok(d) => return d,
            Err(b) => bus = b,
        }
        let _ = BARO_ERRORS.fetch_add(1, Ordering::Relaxed);
        embassy_time::Timer::after_millis(100).await;
    }
}

/// Barometer I/O (ADR-0002: I/O is async, the control loop is not): find
/// the chip, then a sample every 31 ms (32 Hz chip rate) to the control
/// loop. A bus error is counted and the read retried.
#[embassy_executor::task]
pub(crate) async fn baro_task(start: BaroStart, t0_us: u64) -> ! {
    let mut dev = start_baro(start).await;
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
