// SPDX-License-Identifier: BSD-3-Clause
//! The flight log to a file on the board's Linux (ADR-0059 Decision 9):
//! the log destination `host` (`oxi_board::logdest::HOST`).
//!
//! The writer puts the frames into the USB stream's ring, as for the USB
//! destination (`log::run`, `log/stream.rs`); this task takes them out as
//! LOGGING_DATA messages (`log::StreamTx`, the same packing) and sends each
//! as one MAVLink frame over the log's own RPMsg endpoint, where
//! `k3-bridge --log <dir>` unpacks them into an `.oxl` file.
//!
//! Nothing here can hold up the control step: the step only copies frames
//! into the log's ring and counts a drop when it is full (`log::RING`).
//! Nor can it hold up the MAVLink link for long: a send that finds no free
//! RPMsg buffer within [`SEND_WAIT_MS`] is given up and counted as a
//! dropped record of the stream (`log::stream_lost`: the status line, and
//! a note in the log itself); the bridge sees the sequence gap and drops
//! the cut record. The bridge's first message (and every later one: a bridge
//! started again) restarts the stream, so each file begins with the log's
//! header.

use embassy_futures::select::{Either, select};
use oxi_mavlink::{MAX_FRAME_LEN, encode};
use platform_embassy::rpmsg::{Link, MAX_PAYLOAD};

use crate::link::VEHICLE;

/// The endpoint's name in Linux's name service.
const NAME: &str = "oxi-log";
/// The endpoint's local address: the one `k3-bridge --log` connects to.
pub(crate) const ADDR: u32 = 15;
/// Longest wait for a free RPMsg buffer before a message is dropped.
const SEND_WAIT_MS: u64 = 20;
/// The task's round when nothing is queued.
const IDLE_MS: u64 = 5;

/// Sends the log stream to the bridge, from its first message on. Spawned
/// only when `host` is this boot's log destination.
#[embassy_executor::task]
pub(crate) async fn log_host() -> ! {
    let mut link = loop {
        match Link::open(NAME, ADDR).await {
            Ok(l) => break l,
            Err(_) => embassy_time::Timer::after_millis(100).await,
        }
    };
    let mut tx = crate::log::StreamTx::new();
    let mut hello = [0u8; MAX_PAYLOAD];
    // The bridge's first message gives its address.
    let _ = link.recv(&mut hello).await;
    tx.restart();
    let mut seq = 0u8;
    let mut frame = [0u8; MAX_FRAME_LEN];
    loop {
        while let Some(m) = tx.next() {
            let n = encode(&m, seq, VEHICLE, &mut frame);
            seq = seq.wrapping_add(1);
            let start = embassy_time::Instant::now();
            let sent = embassy_time::with_timeout(
                embassy_time::Duration::from_millis(SEND_WAIT_MS),
                link.send(&frame[..n]),
            )
            .await;
            if matches!(sent, Ok(Ok(()))) {
                // The status line's rate and longest write.
                let us = start.elapsed().as_micros();
                tx.sent(&m, u32::try_from(us).unwrap_or(u32::MAX));
            } else {
                crate::log::stream_lost();
            }
        }
        // A bridge started again: a new file, from the header.
        let idle = embassy_time::Timer::after_millis(IDLE_MS);
        if let Either::First(_) = select(link.recv(&mut hello), idle).await {
            tx.restart();
        }
    }
}
