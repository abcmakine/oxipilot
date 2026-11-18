// SPDX-License-Identifier: GPL-3.0-or-later
//! RC receiver link (CRSF / ExpressLRS) on the UART the board image names
//! `crsf`.
//!
//! [`task`] parses the DMA stream; every decoded frame is published on
//! [`FRAME`], which the control interrupt hands to the core
//! (`Inputs::rc`): the sticks fly the vehicle and the arm, mode, Return and
//! kill switches act through `Autopilot::rc_switches` (ADR-0015). The task
//! also pings the receiver once a second and keeps its `DEVICE_INFO`
//! answer, and keeps the channels and link quality for telemetry
//! (`RC_CHANNELS`, the STATUSTEXT rotation) and for the motor test's
//! throttle check ([`channel_up`]).

use core::sync::atomic::{AtomicU16, AtomicU32, AtomicUsize, Ordering};

use oxi_bus::Topic;
use oxi_drivers::Rc as _;
use oxi_drivers::rc::crsf::{self, DeviceInfo};
use platform_embassy::uart::{DmaRx, Uart};
use static_cell::StaticCell;

/// CRSF on ExpressLRS receivers (default; configurable on the receiver).
pub const BAUD: u32 = 420_000;

/// DMA buffer for the RC USART.
static RX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
static RX_COUNT: AtomicU32 = AtomicU32::new(0);
static GOOD: AtomicU32 = AtomicU32::new(0);
static BAD: AtomicU32 = AtomicU32::new(0);
static INFOS: AtomicU32 = AtomicU32::new(0);
static PINGS: AtomicU32 = AtomicU32::new(0);
/// `RX_COUNT` when the device line was last written: no byte since then
/// means the receiver went silent (it is powered by the battery only).
static RX_SHOWN: AtomicU32 = AtomicU32::new(u32::MAX);
static DEVICE: Topic<DeviceInfo, 1> = Topic::new();
static CH: [AtomicU16; 16] = [const { AtomicU16::new(0) }; 16];
/// Link quality, percent (255: not reported yet).
static LQ: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(255);
/// When the last channel frame arrived, ms since boot (0: never).
static LAST_MS: AtomicU32 = AtomicU32::new(0);
/// Every decoded frame, for the control loop (the core takes RC from here).
pub static FRAME: Topic<core_types::RcInput, 1> = Topic::new();
/// USART instance in use (0: none found).
pub static INSTANCE: AtomicUsize = AtomicUsize::new(0);

/// The USART for RC from the image, set up at [`BAUD`], receiving by DMA.
pub fn setup(u: &oxi_board::image::Uart) -> Option<(Uart, DmaRx)> {
    let uart = Uart::init(u, BAUD).ok()?;
    let rx = uart.start_rx_dma(RX_BUF.init([0; 512]))?;
    INSTANCE.store(usize::from(u.instance), Ordering::Relaxed);
    Some((uart, rx))
}

/// Parses the stream and pings the receiver once a second.
#[embassy_executor::task]
pub async fn task(uart: Uart, mut rx: DmaRx) -> ! {
    let mut parser = crsf::Driver::new(core_types::SensorId(0));
    let mut tick: u32 = 0;
    loop {
        while let Some(b) = rx.pop() {
            if let Some(rc) = parser.push(b, core_types::Timestamp::ZERO) {
                FRAME.publish(rc);
                for (slot, &us) in CH.iter().zip(rc.channels.iter()) {
                    slot.store(us, Ordering::Relaxed);
                }
                if let Some(lq) = rc.link.lq_percent {
                    LQ.store(lq, Ordering::Relaxed);
                }
                let now = embassy_time::Instant::now().as_millis();
                LAST_MS.store(
                    u32::try_from(now).unwrap_or(u32::MAX).max(1),
                    Ordering::Relaxed,
                );
            }
        }
        RX_COUNT.store(rx.received(), Ordering::Relaxed);
        let c = parser.counters();
        GOOD.store(c.good, Ordering::Relaxed);
        BAD.store(c.bad_crc, Ordering::Relaxed);
        INFOS.store(c.device_info, Ordering::Relaxed);
        if let Some(d) = parser.device() {
            DEVICE.publish(d);
        }
        if tick.is_multiple_of(1000) {
            uart.write(&crsf::ping_frame());
            let _ = PINGS.fetch_add(1, Ordering::Relaxed);
        }
        tick = tick.wrapping_add(1);
        embassy_time::Timer::after_millis(1).await;
    }
}

/// Ground-station sticks (MAVLink `MANUAL_CONTROL`, ADR-0024 D2) as the
/// RC input, on a board that runs no receiver port: published on
/// [`FRAME`] like a receiver frame, so the core's RC timeout runs the
/// RC-loss chain when they stop. Ignored (false) while a receiver task
/// runs: the receiver keeps sole control.
pub fn virtual_sticks(sticks: [u16; 4], rssi_dbm: Option<i16>) -> bool {
    if INSTANCE.load(Ordering::Relaxed) != 0 {
        return false;
    }
    let mut r = core_types::RcInput {
        channel_count: 4,
        link: core_types::LinkQuality {
            rssi_dbm,
            ..core_types::LinkQuality::default()
        },
        ..core_types::RcInput::default()
    };
    r.channels[..4].copy_from_slice(&sticks);
    FRAME.publish(r);
    for (slot, &us) in CH.iter().zip(sticks.iter()) {
        slot.store(us, Ordering::Relaxed);
    }
    let now = embassy_time::Instant::now().as_millis();
    LAST_MS.store(
        u32::try_from(now).unwrap_or(u32::MAX).max(1),
        Ordering::Relaxed,
    );
    true
}

/// Whether a live receiver reports channel `ch` (0-based) above 1100 us:
/// the motor test stops while the throttle stick is up.
pub fn channel_up(ch: usize) -> bool {
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    let last = LAST_MS.load(Ordering::Relaxed);
    let live = last != 0 && now.saturating_sub(last) <= 500;
    live && CH.get(ch).is_some_and(|c| c.load(Ordering::Relaxed) > 1100)
}

/// The RC receiver for `SYS_STATUS` (B7a): present with a receiver port,
/// or once ground-station sticks arrived on a board without one; healthy
/// while frames come (within 500 ms, as `RC_CHANNELS`).
pub fn health() -> Option<bool> {
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    let last = LAST_MS.load(Ordering::Relaxed);
    if INSTANCE.load(Ordering::Relaxed) == 0 && last == 0 {
        return None;
    }
    Some(last != 0 && now.saturating_sub(last) <= 500)
}

/// `rc usart2 rx B ok G bad X ping P info I`.
pub fn link_text(t: &mut impl core::fmt::Write) {
    let _ = write!(
        t,
        "rc usart{} rx {} ok {} bad {} ping {} info {}",
        INSTANCE.load(Ordering::Relaxed),
        RX_COUNT.load(Ordering::Relaxed),
        GOOD.load(Ordering::Relaxed),
        BAD.load(Ordering::Relaxed),
        PINGS.load(Ordering::Relaxed),
        INFOS.load(Ordering::Relaxed)
    );
}

/// `rc dev <name> v<a.b.c> ch <1..4>`, a note when nothing answered, or
/// `rc dev silent, was <name>` when no byte came since the line before.
pub fn device_text(t: &mut impl core::fmt::Write) {
    let ch = |i: usize| CH[i].load(Ordering::Relaxed);
    let rx = RX_COUNT.load(Ordering::Relaxed);
    let silent = RX_SHOWN.swap(rx, Ordering::Relaxed) == rx;
    match DEVICE.latest() {
        Some(d) if silent => {
            let _ = write!(t, "rc dev silent, was {}", d.name_str());
        }
        Some(d) => {
            let v = d.sw_version;
            let _ = write!(
                t,
                "rc dev {} v{}.{}.{} ch {} {} {} {}",
                d.name_str(),
                (v >> 16) & 0xFF,
                (v >> 8) & 0xFF,
                v & 0xFF,
                ch(0),
                ch(1),
                ch(2),
                ch(3)
            );
        }
        None => {
            let _ = write!(
                t,
                "rc: no device answer yet; ch {} {} {} {}",
                ch(0),
                ch(1),
                ch(2),
                ch(3)
            );
        }
    }
}

/// The last link quality a receiver reported, percent (`None`: never).
pub fn link_quality() -> Option<u8> {
    Some(LQ.load(Ordering::Relaxed)).filter(|&lq| lq <= 100)
}

/// The last value of channel `ch` (0-based), us (`None`: no frame yet).
pub fn channel_us(ch: usize) -> Option<u16> {
    CH.get(ch)
        .map(|c| c.load(Ordering::Relaxed))
        .filter(|&v| v > 0)
}

/// `RC_CHANNELS` for the ground station: the 16 CRSF channels while frames
/// arrive (within 500 ms), `chancount = 0` otherwise; link quality as
/// `rssi` scaled to 0..=254.
pub fn channels_message() -> oxi_mavlink::RcChannels {
    let now = u32::try_from(embassy_time::Instant::now().as_millis()).unwrap_or(u32::MAX);
    let last = LAST_MS.load(Ordering::Relaxed);
    let live = last != 0 && now.saturating_sub(last) <= 500;
    let ch = |i: usize| {
        if live {
            CH[i].load(Ordering::Relaxed)
        } else {
            u16::MAX
        }
    };
    let lq = LQ.load(Ordering::Relaxed);
    oxi_mavlink::RcChannels {
        time_boot_ms: now,
        chan1_raw: ch(0),
        chan2_raw: ch(1),
        chan3_raw: ch(2),
        chan4_raw: ch(3),
        chan5_raw: ch(4),
        chan6_raw: ch(5),
        chan7_raw: ch(6),
        chan8_raw: ch(7),
        chan9_raw: ch(8),
        chan10_raw: ch(9),
        chan11_raw: ch(10),
        chan12_raw: ch(11),
        chan13_raw: ch(12),
        chan14_raw: ch(13),
        chan15_raw: ch(14),
        chan16_raw: ch(15),
        chan17_raw: u16::MAX,
        chan18_raw: u16::MAX,
        chancount: if live { 16 } else { 0 },
        rssi: if live && lq <= 100 {
            u8::try_from(u16::from(lq) * 254 / 100).unwrap_or(254)
        } else {
            255
        },
    }
}
