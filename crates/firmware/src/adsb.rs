// SPDX-License-Identifier: BSD-3-Clause
//! ADS-B traffic receiver on the UART with the traffic role (`traffic` in
//! the board file, or `SERn_FUNC` 6). Built only for a board whose file
//! gives a port that role (`cfg(oxi_traffic)`, from `build.rs`): every
//! other board carries none of this code (DL312).
//!
//! [`task`] owns the port's receive side: it reads MAVLink 1 and 2 frames
//! by DMA, follows the receiver (`oxi_mavlink::Receiver`) and publishes
//! every report that is not simulated on [`REPORTS`], a ring of 16 (the
//! depth of PX4's report queue). Each ground station link subscribes to it
//! and passes the reports on at 5 Hz ([`Forward`]). Nothing here reaches
//! the control step, and nothing is said about a receiver that is silent:
//! no warning, no event, no line (owner, 2026-11-27).

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

use oxi_mavlink::{AdsbVehicle, Heard, Receiver, TrafficParser};
use platform_embassy::uart::{DmaRx, Uart};
use static_cell::StaticCell;

/// The receiver's rate: PX4 starts its receiver link at 57600 on the Cube
/// Orange and Orange+.
pub const BAUD: u32 = 57_600;

/// Reports passed on per link pass at most: the whole ring on USB, two on
/// the radio (a frame is 50 B and the radio carries a few hundred bytes a
/// second).
pub const PER_PASS_USB: usize = 16;
/// See [`PER_PASS_USB`].
pub const PER_PASS_RADIO: usize = 2;

/// DMA buffer: 89 ms of traffic at 57600 baud; the task drains it every
/// 5 ms.
static RX_BUF: StaticCell<[u8; 512]> = StaticCell::new();
/// Every report that is not simulated, for the ground station links.
pub static REPORTS: crate::topic::Traffic = crate::topic::Traffic::new();
/// Bytes received, reports passed on, simulated reports dropped, bytes the
/// parser skipped.
static COUNTS: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
/// 0 nothing came yet, 1 bytes came (no receiver heartbeat), 2 a receiver
/// was heard (its `MAV_TYPE_ADSB` heartbeat).
static HEARD: AtomicU8 = AtomicU8::new(0);
/// 1 while a receiver that was heard is silent (PX4's 3 s).
static LOST: AtomicU8 = AtomicU8::new(0);
/// UART instance in use (0: no traffic port).
static INSTANCE: AtomicU8 = AtomicU8::new(0);

/// The UART from the image at [`BAUD`], receiving by DMA.
pub fn setup(u: &oxi_board::image::Uart) -> Option<(Uart, DmaRx)> {
    let uart = Uart::init(u, BAUD).ok()?;
    let rx = uart.start_rx_dma(RX_BUF.init([0; 512]))?;
    INSTANCE.store(u.instance, Ordering::Relaxed);
    Some((uart, rx))
}

/// Whether anything came on the port since boot (until then the port says
/// nothing at all; a byte is enough, so a wrong rate shows as bytes the
/// parser skips).
pub fn heard() -> bool {
    HEARD.load(Ordering::Relaxed) != 0
}

fn now_ms() -> u32 {
    #[allow(
        clippy::cast_possible_truncation,
        reason = "wraps; the receiver takes wrapping time"
    )]
    let ms = embassy_time::Instant::now().as_millis() as u32;
    ms
}

/// Parsing; never returns. The UART is kept for its receive DMA: nothing
/// is sent to the receiver.
#[embassy_executor::task]
pub async fn task(_uart: Uart, mut rx: DmaRx) -> ! {
    let mut parser = TrafficParser::traffic();
    let mut receiver = Receiver::new();
    loop {
        let now = now_ms();
        while let Some(b) = rx.pop() {
            let Some(f) = parser.push(b) else {
                continue;
            };
            if let Heard::Report(r) = receiver.on_frame(&f, now) {
                REPORTS.publish(r);
            }
        }
        let _ = receiver.poll(now);
        let heard = if receiver.identified() {
            2
        } else {
            u8::from(rx.received() > 0)
        };
        HEARD.store(heard, Ordering::Relaxed);
        LOST.store(u8::from(receiver.is_lost()), Ordering::Relaxed);
        COUNTS[0].store(rx.received(), Ordering::Relaxed);
        COUNTS[1].store(receiver.reports(), Ordering::Relaxed);
        COUNTS[2].store(receiver.simulated(), Ordering::Relaxed);
        COUNTS[3].store(parser.dropped(), Ordering::Relaxed);
        embassy_time::Timer::after_millis(5).await;
    }
}

/// One ground station link's place in [`REPORTS`].
pub struct Forward {
    rx: crate::topic::TrafficRx<'static>,
}

impl Forward {
    /// From now on: a link that connects later gets fresh traffic only.
    pub fn new() -> Self {
        Self {
            rx: REPORTS.subscribe(),
        }
    }

    /// The oldest report not sent yet on this link.
    pub fn next(&mut self) -> Option<AdsbVehicle> {
        self.rx.try_recv()
    }
}

/// `adsb uart7: 5120 B 12 fwd 0 sim 3 bad, hb` for the rotation, once
/// anything came: bytes received, reports passed on, simulated dropped,
/// bytes the parser skipped, then `hb` (the receiver's heartbeat came),
/// `no hb` (bytes but no heartbeat: a wrong rate shows here as skipped
/// bytes) or `silent` (heard, then nothing for 3 s).
pub fn text(t: &mut impl core::fmt::Write) {
    let state = match (HEARD.load(Ordering::Relaxed), LOST.load(Ordering::Relaxed)) {
        (2, 0) => "hb",
        (2, _) => "silent",
        _ => "no hb",
    };
    let _ = write!(
        t,
        "adsb uart{}: {} B {} fwd {} sim {} bad, {}",
        INSTANCE.load(Ordering::Relaxed),
        COUNTS[0].load(Ordering::Relaxed),
        COUNTS[1].load(Ordering::Relaxed),
        COUNTS[2].load(Ordering::Relaxed),
        COUNTS[3].load(Ordering::Relaxed),
        state
    );
}
