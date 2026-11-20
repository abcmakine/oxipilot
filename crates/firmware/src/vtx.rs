// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog video transmitter control on the port with the VTX role:
//! SmartAudio (1, 2, 2.1) or IRC Tramp (`VTX_PROTO`).
//!
//! Once a second the task asks the transmitter what it is doing and sends
//! one correction when that differs from what the parameters ask for:
//!
//! - **Frequency:** `VTX_FREQ` (MHz) when set; else `VTX_BAND` and
//!   `VTX_CHANNEL` of the standard table; else left alone. SmartAudio is
//!   told the table channel when there is one (works on transmitters with
//!   locked user frequencies) and the frequency otherwise; Tramp always the
//!   frequency.
//! - **Power:** `VTX_LEVEL` (the transmitter's nth level) when set, else
//!   `VTX_POWER` (mW) rounded down to a level the transmitter has. While
//!   disarmed: pit mode (`VTX_PIT`, where supported) or the lowest level
//!   (`VTX_LOW_DISARM`); on the bench a VTX at 800 mW without airflow
//!   heats up.
//!
//! What levels a transmitter has comes from the driver
//! (`oxi_drivers::vtx::Levels`), so nothing here is specific to one
//! transmitter.

use core::sync::atomic::{AtomicU32, Ordering};

use core_autopilot::params::{
    VTX_BAND, VTX_CHANNEL, VTX_FREQ, VTX_LEVEL, VTX_LOW_DISARM, VTX_PIT, VTX_POWER,
};
use core_types::ParamValue;
use oxi_drivers::vtx::{self, Levels, smartaudio, tramp};
use platform_embassy::uart::{DmaRx, Options, Uart};
use static_cell::StaticCell;

static RX_BUF: StaticCell<[u8; 128]> = StaticCell::new();
static STATUS: crate::topic::VtxStatus = crate::topic::VtxStatus::new();
static QUERIES: AtomicU32 = AtomicU32::new(0);
static BAD: AtomicU32 = AtomicU32::new(0);
/// Answers decoded so far, and how many there were when the status line
/// was last written: no new one between two lines means the transmitter
/// went silent (bench 2026-11-19: the last answer stayed on the line
/// after the battery was pulled).
static ANSWERS: AtomicU32 = AtomicU32::new(0);
static ANSWERS_SHOWN: AtomicU32 = AtomicU32::new(0);

/// What the transmitter last reported, in protocol-independent terms.
#[derive(Clone, Copy)]
pub(crate) struct Status {
    /// 0 Tramp; 1, 2, 3 SmartAudio version (3 = 2.1).
    proto: u8,
    freq_mhz: u16,
    /// Level in effect (index into `levels`), when it is one of them.
    level: Option<usize>,
    levels: Levels,
    pit: bool,
}

/// The UART from the image: one wire. SmartAudio 4800 baud, 2 stop bits,
/// pull-down; Tramp 9600 baud, 1 stop bit.
pub fn setup(u: &oxi_board::image::Uart, is_tramp: bool) -> Option<(Uart, DmaRx)> {
    let opt = Options {
        half_duplex: true,
        two_stop_bits: !is_tramp,
        pull_down: !is_tramp,
    };
    let uart = Uart::init_with(u, if is_tramp { 9600 } else { 4800 }, opt).ok()?;
    let rx = uart.start_rx_dma(RX_BUF.init([0; 128]))?;
    Some((uart, rx))
}

/// What the parameters and the arm state ask for now.
struct Want {
    /// Frequency, MHz; `None`: leave the transmitter alone.
    freq_mhz: Option<u16>,
    /// The frequency is `VTX_BAND`/`VTX_CHANNEL` of the standard table.
    table: Option<u8>,
    level: Option<usize>,
    pit: bool,
}

fn want(levels: &Levels) -> Option<Want> {
    let table = crate::params::TABLE.latest()?;
    let armed = crate::OUTPUTS.latest().is_some_and(|o| o.is_armed());
    let flag = |i: usize| matches!(table.get(i), Some(ParamValue::Bool(true)));
    let (band, channel) = (table.i32(VTX_BAND), table.i32(VTX_CHANNEL));
    let direct = u16::try_from(table.i32(VTX_FREQ)).ok().filter(|f| *f > 0);
    let from_table = vtx::table_mhz(band, channel);
    let mw = u16::try_from(table.i32(VTX_POWER).clamp(0, 5000)).unwrap_or(25);
    let low = !armed && !matches!(table.get(VTX_LOW_DISARM), Some(ParamValue::Bool(false)));
    Some(Want {
        freq_mhz: direct.or(from_table),
        table: if direct.is_none() {
            smartaudio::channel_index(band, channel)
        } else {
            None
        },
        level: if low {
            levels.pick(1, 0)
        } else {
            levels.pick(table.i32(VTX_LEVEL), mw)
        },
        pit: !armed && flag(VTX_PIT),
    })
}

/// Sends `req`, then feeds what comes back within `ms` to `on_byte`.
async fn exchange(uart: &Uart, rx: &mut DmaRx, req: &[u8], ms: u64, mut on_byte: impl FnMut(u8)) {
    uart.write(req);
    let _ = QUERIES.fetch_add(1, Ordering::Relaxed);
    for _ in 0..ms / 5 {
        embassy_time::Timer::after_millis(5).await;
        while let Some(b) = rx.pop() {
            on_byte(b);
        }
    }
}

/// Queries the transmitter once a second and corrects one thing at a time.
#[embassy_executor::task]
pub async fn task(uart: Uart, mut rx: DmaRx, is_tramp: bool) -> ! {
    // The transmitter needs a moment after power-up.
    embassy_time::Timer::after_millis(2000).await;
    if is_tramp {
        run_tramp(&uart, &mut rx).await
    } else {
        run_smartaudio(&uart, &mut rx).await
    }
}

async fn run_smartaudio(uart: &Uart, rx: &mut DmaRx) -> ! {
    let mut parser = smartaudio::Parser::new();
    loop {
        let mut got = None;
        exchange(uart, rx, &smartaudio::get_settings(), 300, |b| {
            if let Some(smartaudio::Reply::Settings(s)) = parser.push(b) {
                got = Some(s);
            }
        })
        .await;
        BAD.store(parser.bad_crc, Ordering::Relaxed);
        let Some(s) = got else {
            embassy_time::Timer::after_millis(1000).await;
            continue;
        };
        let levels = s.power_levels();
        let _ = ANSWERS.fetch_add(1, Ordering::Relaxed);
        STATUS.publish(Status {
            proto: s.version,
            freq_mhz: s.freq_mhz,
            level: s.level_now(),
            levels,
            pit: s.pit(),
        });
        let Some(w) = want(&levels) else { continue };
        // One correction per round, then ask again.
        let fix: Option<&[u8]>;
        let (f7, f8);
        if let Some(mhz) = w.freq_mhz.filter(|f| *f != s.freq_mhz) {
            if let Some(index) = w.table {
                f7 = smartaudio::set_channel(index);
                fix = Some(&f7);
            } else {
                f8 = smartaudio::set_frequency(mhz);
                fix = Some(&f8);
            }
        } else if w.pit && s.version == 3 {
            // 2.1: 0 dBm is pit mode, without making it the power-up state.
            if s.pit() {
                fix = None;
            } else {
                f7 = smartaudio::set_power_dbm(0);
                fix = Some(&f7);
            }
        } else if let Some(i) = w.level.filter(|i| Some(*i) != s.level_now()) {
            f7 = smartaudio::set_power_raw(levels.raw[i]);
            fix = Some(&f7);
        } else {
            fix = None;
        }
        match fix {
            Some(req) => {
                exchange(uart, rx, req, 300, |b| {
                    let _ = parser.push(b);
                })
                .await
            }
            None => embassy_time::Timer::after_millis(1000).await,
        }
    }
}

async fn run_tramp(uart: &Uart, rx: &mut DmaRx) -> ! {
    let mut parser = tramp::Parser::new();
    let mut max_mw = 0u16;
    loop {
        // Limits first (once), then the status every round.
        if max_mw == 0 {
            exchange(uart, rx, &tramp::get_limits(), 200, |b| {
                if let Some(tramp::Reply::Limits { max_mw: m, .. }) = parser.push(b) {
                    max_mw = m;
                }
            })
            .await;
        }
        let mut got = None;
        exchange(uart, rx, &tramp::get_status(), 200, |b| {
            if let Some(tramp::Reply::Status {
                freq_mhz,
                power_mw,
                pit,
                ..
            }) = parser.push(b)
            {
                got = Some((freq_mhz, power_mw, pit));
            }
        })
        .await;
        BAD.store(parser.bad_crc, Ordering::Relaxed);
        let Some((freq_mhz, power_mw, pit)) = got else {
            embassy_time::Timer::after_millis(1000).await;
            continue;
        };
        let levels = tramp::levels(max_mw);
        let now = levels.raw[..usize::from(levels.n)]
            .iter()
            .position(|r| *r == power_mw);
        let _ = ANSWERS.fetch_add(1, Ordering::Relaxed);
        STATUS.publish(Status {
            proto: 0,
            freq_mhz,
            level: now,
            levels,
            pit,
        });
        let Some(w) = want(&levels) else { continue };
        let fix = if let Some(mhz) = w.freq_mhz.filter(|f| *f != freq_mhz) {
            Some(tramp::set_frequency(mhz))
        } else if w.pit != pit {
            Some(tramp::set_pit(w.pit))
        } else {
            w.level
                .filter(|i| Some(*i) != now)
                .map(|i| tramp::set_power(levels.raw[i]))
        };
        match fix {
            // Set commands are not answered; give the transmitter time.
            Some(req) => {
                exchange(uart, rx, &req, 200, |b| {
                    let _ = parser.push(b);
                })
                .await
            }
            None => embassy_time::Timer::after_millis(1000).await,
        }
    }
}

fn proto_name(p: u8) -> &'static str {
    match p {
        0 => "tramp",
        1 => "sa1",
        2 => "sa2",
        _ => "sa2.1",
    }
}

/// `vtx sa2.1 A1 5865MHz 25mW L1/4 [pit] q N bad B`, that there is no
/// answer, or `vtx silent, was sa2.1 5865MHz, ...` when no answer came
/// since the line before.
pub fn text(t: &mut impl core::fmt::Write) {
    let q = QUERIES.load(Ordering::Relaxed);
    let bad = BAD.load(Ordering::Relaxed);
    let Some(s) = STATUS.latest() else {
        let _ = write!(t, "vtx: no answer, q {q} bad {bad}");
        return;
    };
    let answers = ANSWERS.load(Ordering::Relaxed);
    if ANSWERS_SHOWN.swap(answers, Ordering::Relaxed) == answers {
        let _ = write!(
            t,
            "vtx silent, was {} {}MHz, q {q} bad {bad}",
            proto_name(s.proto),
            s.freq_mhz
        );
        return;
    }
    let _ = write!(t, "vtx {} ", proto_name(s.proto));
    if let Some((b, c)) = vtx::table_entry(s.freq_mhz) {
        let _ = write!(t, "{}{} ", vtx::BAND_LETTERS[usize::from(b)] as char, c + 1);
    }
    let _ = write!(t, "{}MHz ", s.freq_mhz);
    match s.level {
        Some(i) => {
            let _ = write!(t, "{}mW L{}/{}", s.levels.mw[i], i + 1, s.levels.n);
        }
        None => {
            let _ = write!(t, "?mW L?/{}", s.levels.n);
        }
    }
    if s.pit {
        let _ = write!(t, " pit");
    }
    let _ = write!(t, " q {q} bad {bad}");
}

/// `vtx levels 25 100 400 800 mW`: what this transmitter offers, for the
/// ground station's power list.
pub fn levels_text(t: &mut impl core::fmt::Write) {
    let Some(s) = STATUS.latest() else {
        let _ = write!(t, "vtx levels ?");
        return;
    };
    let _ = write!(t, "vtx levels");
    for mw in &s.levels.mw[..usize::from(s.levels.n).min(8)] {
        let _ = write!(t, " {mw}");
    }
    let _ = write!(t, " mW");
}
