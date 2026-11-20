// SPDX-License-Identifier: GPL-3.0-or-later
//! GNSS receiver (u-blox UBX) on the UART with the GPS role (ADR-0014).
//!
//! [`task`] owns the port: it runs the receiver search and configuration
//! of `oxi_drivers::gnss::ubx::Setup` (baud rate, UBX on, `NAV-PVT` at
//! 10 Hz with fallbacks), parses the DMA stream and publishes every
//! solution on [`FIX`], which the control interrupt hands to the core
//! (`Inputs::gnss`). For the ground station it keeps a `GPS_RAW_INT`
//! ([`raw_message`]) and a status line ([`text`]). Transmission never
//! blocks the I/O executor: at most two bytes are queued per pass (at 9600
//! baud a configuration frame takes tens of milliseconds).

use core::sync::atomic::{AtomicU32, AtomicUsize, Ordering};

use core_types::{GnssFix, GnssFixType, SensorId, Timestamp};
use oxi_drivers::gnss::ubx::{self, Message, Phase, Setup};
use oxi_mavlink::GpsRawInt;
use platform_embassy::uart::{DmaRx, Uart};
use static_cell::StaticCell;

/// DMA buffer: 89 ms of traffic at 115200 baud, the task drains it every
/// 5 ms.
static RX_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
/// Every solution, for the control loop.
pub static FIX: crate::topic::GnssFix = crate::topic::GnssFix::new();
/// The last solution as `GPS_RAW_INT`.
static RAW: crate::topic::GnssRaw = crate::topic::GnssRaw::new();
static STATUS: crate::topic::GnssStatus = crate::topic::GnssStatus::new();
static BAD: AtomicU32 = AtomicU32::new(0);
static NMEA: AtomicU32 = AtomicU32::new(0);
/// When the last solution arrived, ms since boot (0: never).
static LAST_MS: AtomicU32 = AtomicU32::new(0);
/// USART instance in use (0: no GPS port).
pub static INSTANCE: AtomicUsize = AtomicUsize::new(0);

/// The UART from the image at the first rate the search tries, receiving
/// by DMA.
pub fn setup(u: &oxi_board::image::Uart) -> Option<(Uart, DmaRx)> {
    let uart = Uart::init(u, ubx::BAUDS[0]).ok()?;
    let rx = uart.start_rx_dma(RX_BUF.init([0; 1024]))?;
    INSTANCE.store(usize::from(u.instance), Ordering::Relaxed);
    Some((uart, rx))
}

fn now_ms() -> u32 {
    #[allow(
        clippy::cast_possible_truncation,
        reason = "wraps; the setup takes wrapping time"
    )]
    let ms = embassy_time::Instant::now().as_millis() as u32;
    ms
}

/// Receiver search, configuration and parsing; never returns.
#[embassy_executor::task]
pub async fn task(uart: Uart, mut rx: DmaRx, t0_us: u64) -> ! {
    let mut driver = ubx::Driver::new(SensorId(0));
    let mut setup = Setup::new();
    let mut out = [0u8; 128];
    let (mut sent, mut queued) = (0usize, 0usize);
    loop {
        let now = now_ms();
        let us = embassy_time::Instant::now().as_micros();
        let t = Timestamp::from_micros(us.saturating_sub(t0_us));
        while let Some(b) = rx.pop() {
            let Some(m) = driver.push_message(b, t) else {
                continue;
            };
            setup.on_message(&m, now);
            if let Message::Fix(f) = m {
                FIX.publish(f);
                RAW.publish(raw(&f, driver.extras(), us));
                LAST_MS.store(now.max(1), Ordering::Relaxed);
            }
        }
        if sent < queued {
            sent += uart.try_write(&out[sent..queued]);
        }
        let idle = sent >= queued && uart.tx_idle();
        let step = setup.poll(now, idle, &mut out);
        if let Some(b) = step.baud {
            uart.set_baud(b);
        }
        if step.send > 0 {
            queued = step.send.min(out.len());
            sent = uart.try_write(&out[..queued]);
        }
        let c = driver.counters();
        BAD.store(
            c.bad_checksums.saturating_add(c.oversize),
            Ordering::Relaxed,
        );
        NMEA.store(c.nmea, Ordering::Relaxed);
        STATUS.publish(setup.status());
        embassy_time::Timer::after_millis(if sent < queued { 1 } else { 5 }).await;
    }
}

/// `GPS_FIX_TYPE` of a solution.
const fn fix_code(f: GnssFixType) -> u8 {
    match f {
        GnssFixType::NoFix => 1,
        GnssFixType::Fix2d => 2,
        GnssFixType::Fix3d => 3,
        GnssFixType::Dgps => 4,
        GnssFixType::RtkFloat => 5,
        GnssFixType::RtkFixed => 6,
    }
}

#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "clamped to the field's range first"
)]
fn raw(f: &GnssFix, x: ubx::PvtExtras, boot_us: u64) -> GpsRawInt {
    let mm = |m: f32| (m * 1000.0).clamp(0.0, 4.0e9) as u32;
    let (n, e) = (f.vel_ned_mps.x, f.vel_ned_mps.y);
    let speed = libm::sqrtf(n * n + e * e);
    let cog = if speed >= 0.5 {
        let deg = libm::atan2f(e, n).to_degrees();
        let deg = if deg < 0.0 { deg + 360.0 } else { deg };
        ((deg * 100.0) as u16).min(35_999)
    } else {
        u16::MAX
    };
    GpsRawInt {
        time_usec: if f.utc_us != 0 { f.utc_us } else { boot_us },
        lat: f.lat_1e7,
        lon: f.lon_1e7,
        alt: x.alt_msl_mm,
        // NAV-PVT carries the position DOP only; it stands in for HDOP.
        eph: if x.pdop_x100 == 0 {
            u16::MAX
        } else {
            x.pdop_x100
        },
        epv: u16::MAX,
        vel: (speed * 100.0).clamp(0.0, 65_534.0) as u16,
        cog,
        fix_type: fix_code(f.fix_type),
        satellites_visible: f.satellites,
        alt_ellipsoid: f.alt_mm,
        h_acc: mm(f.h_acc_m),
        v_acc: mm(f.v_acc_m),
        vel_acc: mm(f.s_acc_mps),
        hdg_acc: 0,
        yaw: 0,
    }
}

/// `GPS_RAW_INT` for the ground station while a GPS port runs: the last
/// solution within 2 s, else "no fix"; `None` without a GPS port.
pub fn raw_message() -> Option<GpsRawInt> {
    if INSTANCE.load(Ordering::Relaxed) == 0 {
        return None;
    }
    let last = LAST_MS.load(Ordering::Relaxed);
    let live = last != 0 && now_ms().wrapping_sub(last) <= 2000;
    Some(match RAW.latest() {
        Some(r) if live => r,
        _ => GpsRawInt {
            fix_type: 1,
            eph: u16::MAX,
            epv: u16::MAX,
            vel: u16::MAX,
            cog: u16::MAX,
            satellites_visible: u8::MAX,
            ..GpsRawInt::default()
        },
    })
}

/// The GPS for `SYS_STATUS` (B7a): `None` without a port with the GPS
/// role; healthy while a 3D (or better) solution came within 2 s.
pub fn health() -> Option<bool> {
    if INSTANCE.load(Ordering::Relaxed) == 0 {
        return None;
    }
    let last = LAST_MS.load(Ordering::Relaxed);
    let live = last != 0 && now_ms().wrapping_sub(last) <= 2000;
    Some(
        live && FIX
            .latest()
            .is_some_and(|f| !matches!(f.fix_type, GnssFixType::NoFix | GnssFixType::Fix2d)),
    )
}

/// `gps6 115200 m10 10Hz 3d sat 14 hacc 1.2 bad 0` (port, baud,
/// generation, rate, fix, satellites, horizontal accuracy in metres, bad
/// frames), or what the search is doing.
pub fn text(t: &mut impl core::fmt::Write) {
    let inst = INSTANCE.load(Ordering::Relaxed);
    if inst == 0 {
        let _ = write!(t, "gps: no port with the GPS role");
        return;
    }
    let Some(s) = STATUS.latest() else {
        let _ = write!(t, "gps usart{inst}: starting");
        return;
    };
    let bad = BAD.load(Ordering::Relaxed);
    match s.phase {
        Phase::Detecting => {
            let _ = write!(
                t,
                "gps usart{inst}: searching, {} baud, nmea {} bad {bad}",
                s.baud,
                NMEA.load(Ordering::Relaxed)
            );
        }
        Phase::Switching | Phase::Configuring => {
            let _ = write!(
                t,
                "gps usart{inst} {} {}: configuring",
                s.baud,
                s.generation.name()
            );
        }
        Phase::Running => {
            let fix = FIX.latest();
            let (kind, sats, hacc_dm) = fix.map_or(("-", 0, 0), |f| {
                #[allow(
                    clippy::cast_possible_truncation,
                    clippy::cast_sign_loss,
                    reason = "plausible range"
                )]
                let dm = (f.h_acc_m * 10.0).clamp(0.0, 9999.0) as u32;
                let kind = match f.fix_type {
                    GnssFixType::NoFix => "nofix",
                    GnssFixType::Fix2d => "2d",
                    GnssFixType::Fix3d => "3d",
                    GnssFixType::Dgps => "dgps",
                    GnssFixType::RtkFloat => "rtkfl",
                    GnssFixType::RtkFixed => "rtk",
                };
                (kind, f.satellites, dm)
            });
            // 50 characters at most: "gps6 115200 m10 10Hz 3d sat 14 hacc 1.2 bad 0".
            let _ = write!(
                t,
                "gps{} {} {} {}Hz {kind} sat {sats} hacc {}.{} bad {bad}",
                inst,
                s.baud,
                s.generation.name(),
                s.rate_hz,
                hacc_dm / 10,
                hacc_dm % 10
            );
        }
    }
}
