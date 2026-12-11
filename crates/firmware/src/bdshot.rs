// SPDX-License-Identifier: BSD-3-Clause
//! Bidirectional DShot (B11, ADR-0025): the ESCs' motor speed replies.
//!
//! `MOT_BIDIR` 1 at boot and a board image with capture entries
//! (`TAG_BDSHOT_CAPTURE`) switch the DShot output to inverted frames and
//! start the reply capture (`platform_embassy::bdshot`). The control
//! interrupt only brackets the frame; the replies are decoded here, in an
//! I/O task ([`task`], `oxi_drivers::esc::bdshot`), and handed to the core
//! as `EscRpmSample` through [`SAMPLE`] (in `Inputs`, so in the log). The
//! speed is shown (a rotating STATUSTEXT line, `ESC_STATUS`) and checked
//! before arming (`RejectReason::NoEscRpm`); nothing controls on it yet.
//!
//! `MOT_BIDIR` 0 (default): nothing here runs and the output is exactly
//! the plain DShot of before.
//!
//! The reply path (the capture, [`task`], the decoder, the counts) is built
//! only for an MCU with reply capture (`oxi_dshot_capture`, from the MCU
//! table's `gpio_dma` in `build.rs`; DL-new-layering). Without it `MOT_BIDIR` 1 only
//! says so ("no reply capture"), and the output stays plain DShot.

use core::sync::atomic::{AtomicU8, Ordering};
#[cfg(oxi_dshot_capture)]
use core::sync::atomic::{AtomicU16, AtomicU32};

#[cfg(oxi_dshot_capture)]
use core_types::{EscRpmSample, MAX_ESC_OUTPUTS, Timestamp};
use oxi_board::image::BoardImage;
#[cfg(oxi_dshot_capture)]
use oxi_board::image::NONE;
#[cfg(oxi_dshot_capture)]
use oxi_drivers::esc::bdshot::{self as proto, Reply};
#[cfg(oxi_dshot_capture)]
use platform_embassy::bdshot::{self as cap, CapturePort};
use platform_embassy::dshot::Dshot;

#[cfg(oxi_dshot_capture)]
const _: () = assert!(proto::CAPTURE_SAMPLES == cap::CAPTURE_SAMPLES);

/// The latest decoded replies (time set by the control loop when it
/// takes them).
pub static SAMPLE: crate::topic::EscRpm = crate::topic::EscRpm::new();

/// Not asked for (`MOT_BIDIR` 0).
const OFF: u8 = 0;
/// Asked for, but the board image has no capture for the motor pins (or
/// this MCU has no reply capture at all).
const NO_CAPTURE: u8 = 1;
/// Asked for, but the capture could not be set up (bad image entry).
#[cfg(oxi_dshot_capture)]
const SETUP_FAILED: u8 = 2;
/// Inverted frames out, replies captured.
#[cfg(oxi_dshot_capture)]
const RUNNING: u8 = 3;
/// Asked for, but the outputs are not DShot (brushed).
const NOT_DSHOT: u8 = 4;
/// Asked for, but the DShot outputs run at two rates (two instances, one
/// reply capture).
const TWO_RATES: u8 = 5;
static STATE: AtomicU8 = AtomicU8::new(OFF);

/// `MOT_POLES` at boot (display only).
static POLES: AtomicU8 = AtomicU8::new(14);
/// Outputs decoded.
#[cfg(oxi_dshot_capture)]
static OUTPUTS: AtomicU8 = AtomicU8::new(0);
/// Latest eRPM period per output, µs (0: no valid reply last time).
#[cfg(oxi_dshot_capture)]
static PERIOD: [AtomicU16; MAX_ESC_OUTPUTS] = [const { AtomicU16::new(0) }; MAX_ESC_OUTPUTS];
/// Last valid reply per output, ms since boot (0: never).
#[cfg(oxi_dshot_capture)]
static LAST_OK_MS: [AtomicU32; MAX_ESC_OUTPUTS] = [const { AtomicU32::new(0) }; MAX_ESC_OUTPUTS];
/// Replies decoded and rejected, all outputs, since boot.
#[cfg(oxi_dshot_capture)]
static GOOD: AtomicU32 = AtomicU32::new(0);
#[cfg(oxi_dshot_capture)]
static BAD: AtomicU32 = AtomicU32::new(0);
/// Extended telemetry frames seen (not decoded further).
#[cfg(oxi_dshot_capture)]
static TELEMETRY: AtomicU32 = AtomicU32::new(0);
/// The counts at the last status line, for its error rate.
#[cfg(oxi_dshot_capture)]
static GOOD_SHOWN: AtomicU32 = AtomicU32::new(0);
#[cfg(oxi_dshot_capture)]
static BAD_SHOWN: AtomicU32 = AtomicU32::new(0);

/// A reply older than this marks its output as silent, ms.
#[cfg(oxi_dshot_capture)]
const SILENT_MS: u32 = 1000;

/// `MOT_BIDIR` was 1 at boot.
pub fn requested() -> bool {
    STATE.load(Ordering::Relaxed) != OFF
}

/// Replies are being captured.
#[cfg(oxi_dshot_capture)]
pub fn running() -> bool {
    STATE.load(Ordering::Relaxed) == RUNNING
}

/// Outputs that are not DShot: say so when bidirectional DShot was asked
/// for.
pub fn not_dshot(table: &core_autopilot::params::Params) {
    if table.outputs.mot_bidir == 1 {
        STATE.store(NOT_DSHOT, Ordering::Relaxed);
    }
}

/// DShot outputs at more than one rate (OUT_TIMk): say so when
/// bidirectional DShot was asked for; every output stays plain DShot.
pub fn two_rates(table: &core_autopilot::params::Params) {
    if table.outputs.mot_bidir == 1 {
        STATE.store(TWO_RATES, Ordering::Relaxed);
    }
}

/// With `MOT_BIDIR` 1, switches `d` to bidirectional DShot from the board
/// image's capture entries; `bit_rate` is the DShot rate. Without them, or
/// when they cannot be used, `d` stays plain DShot and the state says why.
pub fn setup(b: &BoardImage, table: &core_autopilot::params::Params, d: &mut Dshot, bit_rate: u32) {
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "clamped"
    )]
    POLES.store(
        table.outputs.mot_poles.clamp(2, 48) as u8,
        Ordering::Relaxed,
    );
    if table.outputs.mot_bidir != 1 {
        return;
    }
    #[cfg(oxi_dshot_capture)]
    start(b, d, bit_rate);
    #[cfg(not(oxi_dshot_capture))]
    {
        let _ = (b, d, bit_rate);
        STATE.store(NO_CAPTURE, Ordering::Relaxed);
    }
}

/// Switches `d` to bidirectional DShot from the board image's capture
/// entries; the state says how it went.
#[cfg(oxi_dshot_capture)]
fn start(b: &BoardImage, d: &mut Dshot, bit_rate: u32) {
    let mut ports = [CapturePort {
        port: NONE,
        timer: 0,
        request: 0,
        dma: 0,
        stream: 0,
        channel: 0,
        ticks: 0,
    }; oxi_board::image::MAX_CAPTURE_PORTS];
    let mut n = 0;
    for (slot, c) in ports.iter_mut().zip(b.capture.iter().flatten()) {
        let Some(ticks) = platform_embassy::pwm::timer_clock_hz(c.timer)
            .and_then(|hz| proto::sample_period_ticks(hz, bit_rate))
        else {
            STATE.store(SETUP_FAILED, Ordering::Relaxed);
            return;
        };
        *slot = CapturePort {
            port: c.port,
            timer: c.timer,
            request: c.request,
            dma: c.dma.controller,
            stream: c.dma.stream,
            channel: c.dma.channel,
            ticks,
        };
        n += 1;
    }
    if n == 0 {
        STATE.store(NO_CAPTURE, Ordering::Relaxed);
        return;
    }
    match d.enable_bidirectional(&ports[..n]) {
        Ok(()) => {
            #[allow(clippy::cast_possible_truncation, reason = "at most 8 outputs")]
            OUTPUTS.store(d.len().min(MAX_ESC_OUTPUTS) as u8, Ordering::Relaxed);
            STATE.store(RUNNING, Ordering::Relaxed);
        }
        Err(cap::CaptureError::NoCapture) => STATE.store(NO_CAPTURE, Ordering::Relaxed),
        Err(_) => STATE.store(SETUP_FAILED, Ordering::Relaxed),
    }
}

#[cfg(oxi_dshot_capture)]
fn now_ms() -> u32 {
    #[allow(clippy::cast_possible_truncation, reason = "wraps after 49 days")]
    let ms = embassy_time::Instant::now().as_millis() as u32;
    ms.max(1)
}

#[cfg(oxi_dshot_capture)]
/// Decodes every finished capture into an [`EscRpmSample`], below the
/// control interrupt (I/O executor): one capture a step at most, each
/// output's reply scanned once ([`proto::decode_reply`]).
#[embassy_executor::task]
pub async fn task() -> ! {
    loop {
        while let Some(r) = cap::take() {
            let n = usize::from(OUTPUTS.load(Ordering::Relaxed));
            let mut s = EscRpmSample {
                t: Timestamp::ZERO,
                #[allow(clippy::cast_possible_truncation, reason = "at most 8")]
                n: n as u8,
                period_us: [0; MAX_ESC_OUTPUTS],
            };
            let ms = now_ms();
            for (k, p) in s.period_us.iter_mut().enumerate().take(n) {
                let Some((slot, pin)) = cap::motor_slot(k) else {
                    continue;
                };
                match proto::decode_reply(r.port(slot), pin) {
                    Ok(Reply::Erpm { period_us }) if period_us != 0 => {
                        *p = period_us;
                        LAST_OK_MS[k].store(ms, Ordering::Relaxed);
                        let _ = GOOD.fetch_add(1, Ordering::Relaxed);
                    }
                    Ok(Reply::Telemetry { .. }) => {
                        // Not a speed: the output keeps its last one.
                        *p = PERIOD[k].load(Ordering::Relaxed);
                        let _ = TELEMETRY.fetch_add(1, Ordering::Relaxed);
                    }
                    // A zero period is no speed (0 means "no reply").
                    Ok(Reply::Erpm { .. }) | Err(_) => {
                        let _ = BAD.fetch_add(1, Ordering::Relaxed);
                    }
                }
                PERIOD[k].store(*p, Ordering::Relaxed);
            }
            drop(r);
            SAMPLE.publish(s);
        }
        embassy_time::Timer::after_micros(500).await;
    }
}

#[cfg(oxi_dshot_capture)]
/// Motor rpm of output `k` from its latest reply (`None`: no valid one).
fn rpm(k: usize) -> Option<u32> {
    let p = PERIOD.get(k)?.load(Ordering::Relaxed);
    core_types::erpm_of_period(p)
        .map(|e| core_types::mechanical_rpm(e, POLES.load(Ordering::Relaxed)))
}

#[cfg(oxi_dshot_capture)]
/// Whether output `k` answered within [`SILENT_MS`].
fn answering(k: usize, now: u32) -> bool {
    let t = LAST_OK_MS.get(k).map_or(0, |a| a.load(Ordering::Relaxed));
    t != 0 && now.wrapping_sub(t) <= SILENT_MS
}

/// The rotating status line (only while `MOT_BIDIR` is 1): the state, or
/// the motor rpm per output (`-`: silent for a second) and the share of
/// rejected replies since the last line. Returns whether it is a warning.
pub fn text(t: &mut impl core::fmt::Write) -> bool {
    let warning = match STATE.load(Ordering::Relaxed) {
        NO_CAPTURE => "bdshot: board has no reply capture, plain DShot",
        NOT_DSHOT => "bdshot: outputs are not DShot",
        TWO_RATES => "bdshot: DShot at two rates, plain DShot",
        #[cfg(oxi_dshot_capture)]
        SETUP_FAILED => "bdshot: capture setup failed, plain DShot",
        #[cfg(oxi_dshot_capture)]
        RUNNING => return replies_text(t),
        _ => return false,
    };
    let _ = t.write_str(warning);
    true
}

/// The status line while the replies run: motor rpm per output and the
/// share of rejected replies since the last line.
#[cfg(oxi_dshot_capture)]
fn replies_text(t: &mut impl core::fmt::Write) -> bool {
    let now = now_ms();
    let n = usize::from(OUTPUTS.load(Ordering::Relaxed));
    let silent = (0..n).filter(|&k| !answering(k, now)).count();
    if silent == n {
        let _ = t.write_str("bdshot: no ESC replies (ESC without bidir DShot?)");
        return true;
    }
    let _ = t.write_str("rpm");
    for k in 0..n.min(4) {
        match rpm(k).filter(|_| answering(k, now)) {
            Some(r) => {
                let _ = write!(t, " {r}");
            }
            None => {
                let _ = t.write_str(" -");
            }
        }
    }
    let good = GOOD.load(Ordering::Relaxed);
    let bad = BAD.load(Ordering::Relaxed);
    let dg = good.wrapping_sub(GOOD_SHOWN.swap(good, Ordering::Relaxed));
    let db = bad.wrapping_sub(BAD_SHOWN.swap(bad, Ordering::Relaxed));
    let all = dg.saturating_add(db);
    let pct = if all == 0 {
        0
    } else {
        db.saturating_mul(100) / all
    };
    let (skipped, cut) = cap::stats();
    let _ = write!(t, " err {pct}% skip {skipped} cut {cut}");
    silent > 0
}

/// `ESC_STATUS` for outputs 1..4 while the replies run (motor rpm; no
/// voltage or current: 0).
#[cfg(oxi_dshot_capture)]
pub fn status_message() -> Option<oxi_mavlink::EscStatus> {
    if !running() {
        return None;
    }
    let now = now_ms();
    let r = |k: usize| {
        rpm(k)
            .filter(|_| answering(k, now))
            .and_then(|v| i32::try_from(v).ok())
            .unwrap_or(0)
    };
    Some(oxi_mavlink::EscStatus {
        time_usec: embassy_time::Instant::now().as_micros(),
        rpm0: r(0),
        rpm1: r(1),
        rpm2: r(2),
        rpm3: r(3),
        index: 0,
        ..oxi_mavlink::EscStatus::default()
    })
}

/// No `ESC_STATUS`: this MCU has no reply capture.
#[cfg(not(oxi_dshot_capture))]
pub fn status_message() -> Option<oxi_mavlink::EscStatus> {
    None
}
