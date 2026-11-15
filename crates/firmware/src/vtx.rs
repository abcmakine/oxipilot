// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog video transmitter over SmartAudio, on the UART the board image
//! names `smartaudio`.
//!
//! The power follows two parameters, as in Betaflight and ArduPilot:
//! `VTX_LOW_DISARM` (lowest level while disarmed: on the bench a VTX at
//! 800 mW without airflow heats up) and `VTX_POWER` (mW when armed,
//! rounded down to a level the VTX has). SmartAudio 2.1 sets power in dBm.

use core::sync::atomic::{AtomicU32, Ordering};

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
pub fn setup(u: &oxi_board::image::Uart) -> Option<(Uart, DmaRx)> {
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

/// The power the parameters ask for now: the lowest level while disarmed
/// (when `VTX_LOW_DISARM`), else `VTX_POWER` rounded down to a level the
/// transmitter has.
fn wanted_dbm(s: &Settings) -> Option<u8> {
    use core_autopilot::params::{VTX_LOW_DISARM, VTX_POWER};
    use core_types::ParamValue;
    let table = crate::params::TABLE.latest()?;
    let armed = crate::OUTPUTS.latest().is_some_and(|o| o.is_armed());
    let low_disarm = !matches!(table.get(VTX_LOW_DISARM), Some(ParamValue::Bool(false)));
    if !armed && low_disarm {
        return s.lowest_dbm();
    }
    let mw = match table.get(VTX_POWER) {
        Some(ParamValue::I32(v)) => u16::try_from(v.clamp(0, 1000)).unwrap_or(25),
        _ => 25,
    };
    s.level_for_mw(mw)
}

/// The channel index the parameters ask for; `None` when `VTX_BAND` is 0
/// (leave the transmitter as it is).
fn wanted_channel() -> Option<u8> {
    use core_autopilot::params::{VTX_BAND, VTX_CHANNEL};
    let table = crate::params::TABLE.latest()?;
    smartaudio::channel_index(table.i32(VTX_BAND), table.i32(VTX_CHANNEL))
}

/// Queries the transmitter once a second and sets the channel and the
/// power the parameters and the arm state ask for (SmartAudio 2.1).
#[embassy_executor::task]
pub async fn task(uart: Uart, mut rx: DmaRx) -> ! {
    let mut parser = Parser::new();
    // The transmitter needs a moment after power-up.
    embassy_time::Timer::after_millis(2000).await;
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
            if let Some(want) = wanted_channel()
                && s.channel != want
            {
                let _ = ask(
                    &uart,
                    &mut rx,
                    &mut parser,
                    &smartaudio::set_channel(want),
                    300,
                )
                .await;
                continue;
            }
            if let (Some(now), Some(want)) = (s.dbm, wanted_dbm(&s))
                && now != want
            {
                let _ = ask(
                    &uart,
                    &mut rx,
                    &mut parser,
                    &smartaudio::set_power_dbm(want),
                    300,
                )
                .await;
                SET_TO.store(u32::from(want), Ordering::Relaxed);
                continue;
            }
        }
        embassy_time::Timer::after_millis(1000).await;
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
            // Band letter and channel number of the standard table.
            let band = [b'A', b'B', b'E', b'F', b'R']
                .get(usize::from(s.channel / 8))
                .copied()
                .unwrap_or(b'?');
            let _ = write!(
                t,
                "vtx sa{} {}{} {}MHz",
                ver,
                band as char,
                s.channel % 8 + 1,
                s.freq_mhz
            );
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
