// SPDX-License-Identifier: BSD-3-Clause
//! The K3 family's MAVLink transport (ADR-0059 Decision 7): one RPMsg
//! endpoint to Linux, where `tools/k3-bridge` forwards the frames to and
//! from UDP. A message is one MAVLink frame. The link loop is the STM32
//! families' (`link.rs`); this file gives it the same `Transport` surface
//! as `targets/stm32/transport.rs`, with the endpoint's own counts in place of the
//! USB receive statistics.

use core::cell::Cell;
use core::fmt::Write as _;

use oxi_mavlink::{StatusText, Text50, severity};
use platform_embassy::rpmsg::{Link, MAX_PAYLOAD};

use crate::link::mavlink_link;
use crate::telemetry::TextBuf;

/// The endpoint's name in Linux's name service.
const NAME: &str = "oxi-mavlink";
/// The endpoint's local address: the one `tools/k3-bridge` connects to by
/// default.
pub(crate) const ADDR: u32 = 14;

/// Bytes the link loop reads at a time: a whole message.
pub(crate) const RX_CHUNK: usize = MAX_PAYLOAD;

/// The receive diagnostic lines the link loop rotates through.
pub(crate) const RX_LINES: u8 = 1;

/// Why a frame could not be written.
pub(crate) type WriteError = platform_embassy::rpmsg::Error;

/// The RPMsg channel: set up once Linux's virtio device is ready, then
/// every received message handed to its endpoint.
#[embassy_executor::task]
pub(crate) async fn rpmsg_router() -> ! {
    platform_embassy::rpmsg::run().await
}

/// MAVLink over RPMsg: opens the endpoint (again every 100 ms until Linux
/// takes the announcement) and runs the link loop on it.
#[embassy_executor::task]
pub(crate) async fn rpmsg_link() -> ! {
    let link = loop {
        match Link::open(NAME, ADDR).await {
            Ok(l) => break l,
            Err(_) => embassy_time::Timer::after_millis(100).await,
        }
    };
    mavlink_link(Transport::Rpmsg(Rpmsg {
        link,
        frames: Cell::new(0),
        stale_cuts: Cell::new(0),
        parser: Cell::new((0, 0)),
        send_failed: 0,
    }))
    .await
}

/// Writes a frame as one message (a longer write, which MAVLink does not
/// make, in pieces of [`MAX_PAYLOAD`]).
pub(crate) async fn write(class: &mut Transport, bytes: &[u8]) -> Result<(), WriteError> {
    let Transport::Rpmsg(r) = class;
    for chunk in bytes.chunks(MAX_PAYLOAD) {
        if let Err(e) = r.link.send(chunk).await {
            r.send_failed = r.send_failed.wrapping_add(1);
            return Err(e);
        }
    }
    Ok(())
}

/// The endpoint and its counts for the receive line.
pub(crate) struct Rpmsg {
    link: Link,
    frames: Cell<u32>,
    stale_cuts: Cell<u32>,
    /// The parser's skipped and held bytes.
    parser: Cell<(u32, u32)>,
    send_failed: u32,
}

/// A MAVLink transport (ADR-0024 D4): on this family, RPMsg only.
pub(crate) enum Transport {
    /// An RPMsg endpoint to Linux.
    Rpmsg(Rpmsg),
}

impl Transport {
    pub(crate) async fn wait_connection(&mut self) {
        let Self::Rpmsg(r) = self;
        r.link.wait_connection().await;
    }

    /// Received bytes: one message.
    pub(crate) async fn read(&mut self, buf: &mut [u8]) -> usize {
        let Self::Rpmsg(r) = self;
        r.link.recv(buf).await
    }

    /// Not the radio tunnel: the link runs at the full telemetry pace.
    pub(crate) const fn is_radio(&self) -> bool {
        false
    }

    /// Whether the link is still there: a lost bridge is a peer that stops
    /// writing, not an error, so always.
    pub(crate) fn alive(&self) -> bool {
        true
    }

    /// Receive events (messages dropped on a full queue, half frames cut):
    /// a change brings the receive line out.
    pub(crate) fn rx_events(&self) -> u32 {
        let Self::Rpmsg(r) = self;
        r.link.dropped().wrapping_add(r.stale_cuts.get())
    }

    /// The receive line: address, peer, frames, cuts, queue drops, the
    /// parser's skipped and held bytes, failed sends.
    pub(crate) fn rx_text(&self, _k: u8) -> StatusText {
        let Self::Rpmsg(r) = self;
        let (skipped, held) = r.parser.get();
        let mut t = TextBuf { b: [0; 50], n: 0 };
        let _ = write!(
            t,
            "rpmsg a{} p{} f{} c{} d{} x{} n{} s{}",
            r.link.addr(),
            r.link.remote().unwrap_or(0),
            r.frames.get(),
            r.stale_cuts.get(),
            r.link.dropped(),
            skipped,
            held,
            r.send_failed
        );
        StatusText {
            severity: severity::INFO,
            text: Text50(t.b),
        }
    }

    /// Counts a frame received.
    pub(crate) fn note_frame(&self) {
        let Self::Rpmsg(r) = self;
        r.frames.set(r.frames.get().wrapping_add(1));
    }

    /// Counts a half frame cut after a pause.
    pub(crate) fn note_stale_cut(&self) {
        let Self::Rpmsg(r) = self;
        r.stale_cuts.set(r.stale_cuts.get().wrapping_add(1));
    }

    /// The parser's skipped and held bytes, for the receive line.
    pub(crate) fn note_parser(&self, dropped: u32, pending: usize) {
        let Self::Rpmsg(r) = self;
        r.parser
            .set((dropped, u32::try_from(pending).unwrap_or(u32::MAX)));
    }

    /// Sends that failed (no buffer from Linux, or no peer yet).
    pub(crate) fn tx_aborts(&self) -> u32 {
        let Self::Rpmsg(r) = self;
        r.send_failed
    }
}
