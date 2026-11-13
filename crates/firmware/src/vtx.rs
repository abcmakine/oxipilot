// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog video transmitter over SmartAudio, on the UART the board image
//! names `smartaudio`.
//!
//! At boot the transmitter is asked for its settings and, when it reports
//! a power above its lowest level, set to that lowest level (SmartAudio
//! 2.1, dBm). On the bench a VTX at 800 mW without airflow heats up; a
//! parameter for the flight power is an open item.

use core::sync::atomic::{AtomicU32, Ordering};

use oxi_board::image::BoardImage;
use oxi_bus::Topic;
use oxi_drivers::vtx::smartaudio::{self, Parser, Reply, Settings};
use platform_embassy::uart::{DmaRx, Options, Uart};
use static_cell::StaticCell;

static RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
static SETTINGS: Topic<Settings, 1> = Topic::new();
static QUERIES: AtomicU32 = AtomicU32::new(0);
static BAD: AtomicU32 = AtomicU32::new(0);
static SET_TO: AtomicU32 = AtomicU32::new(0);

/// SmartAudio UART from the image: 4800 baud, one wire, 2 stop bits,
/// pull-down.
pub fn setup(b: &BoardImage) -> Option<(Uart, DmaRx)> {
    let u = b
        .uarts
        .iter()
        .flatten()
        .find(|u| u.function.as_str() == "smartaudio")?;
    let opt = Options {
        half_duplex: true,
        two_stop_bits: true,
        pull_down: true,
    };
    let uart = Uart::init_with(u, 4800, opt).ok()?;
    let rx = uart.start_rx_dma(RX_BUF.init([0; 128]))?;
    Some((uart, rx))
}

/// Sends `req` and collects the answer for `ms` milliseconds.
async fn ask(
    uart: &Uart,
    rx: &mut DmaRx,
    parser: &mut Parser,
    req: &[u8],
    ms: u64,
) -> Option<Reply> {
    uart.write(req);
    let _ = QUERIES.fetch_add(1, Ordering::Relaxed);
    let mut got = None;
    for _ in 0..ms / 5 {
        embassy_time::Timer::after_millis(5).await;
        while let Some(b) = rx.pop() {
            if let Some(r) = parser.push(b) {
                got = Some(r);
            }
        }
    }
    BAD.store(parser.bad_crc, Ordering::Relaxed);
    got
}

/// Queries the transmitter, lowers its power once, then reports it.
#[embassy_executor::task]
pub async fn task(uart: Uart, mut rx: DmaRx) -> ! {
    let mut parser = Parser::new();
    // The transmitter needs a moment after power-up.
    embassy_time::Timer::after_millis(2000).await;
    let mut lowered = false;
    loop {
        if let Some(Reply::Settings(s)) = ask(
            &uart,
            &mut rx,
            &mut parser,
            &smartaudio::get_settings(),
            300,
        )
        .await
        {
            SETTINGS.publish(s);
            if !lowered
                && let (Some(now), Some(low)) = (s.dbm, s.lowest_dbm())
                && now > low
            {
                let _ = ask(
                    &uart,
                    &mut rx,
                    &mut parser,
                    &smartaudio::set_power_dbm(low),
                    300,
                )
                .await;
                SET_TO.store(u32::from(low), Ordering::Relaxed);
                lowered = true;
                continue;
            }
            lowered = true;
        }
        embassy_time::Timer::after_millis(if lowered { 5000 } else { 1000 }).await;
    }
}

/// `vtx sa2.1 5865MHz 14dBm levels 14..29 set 14 q N bad B`.
pub fn text(t: &mut impl core::fmt::Write) {
    let q = QUERIES.load(Ordering::Relaxed);
    let bad = BAD.load(Ordering::Relaxed);
    match SETTINGS.latest() {
        Some(s) => {
            let ver = match s.version {
                1 => "1",
                2 => "2",
                _ => "2.1",
            };
            let _ = write!(t, "vtx sa{} {}MHz", ver, s.freq_mhz);
            match s.dbm {
                Some(d) => {
                    let _ = write!(t, " {d}dBm");
                }
                None => {
                    let _ = write!(t, " pwr {}", s.power);
                }
            }
            let _ = write!(
                t,
                " set {} q {} bad {}",
                SET_TO.load(Ordering::Relaxed),
                q,
                bad
            );
        }
        None => {
            let _ = write!(t, "vtx: no SmartAudio answer, q {q} bad {bad}");
        }
    }
}
