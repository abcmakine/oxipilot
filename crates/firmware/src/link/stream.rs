// SPDX-License-Identifier: BSD-3-Clause
//! The log stream as LOGGING_DATA (ADR-0028).

use oxi_mavlink::{MAX_FRAME_LEN, encode};

use super::VEHICLE;
use crate::log;
use crate::target::transport::{Transport, WriteError, write};

/// How long one link iteration sends the log stream at most (ADR-0028):
/// with the 5 ms poll the telemetry is never more than about 20 ms late.
pub(crate) const STREAM_SEND_WINDOW: embassy_time::Duration =
    embassy_time::Duration::from_millis(15);

/// Sends the queued log stream as LOGGING_DATA for up to
/// [`STREAM_SEND_WINDOW`] (ADR-0028), timing each write.
pub(crate) async fn send_stream(
    class: &mut Transport,
    seq: &mut u8,
    tx: &mut log::StreamTx,
) -> Result<(), WriteError> {
    let until = embassy_time::Instant::now() + STREAM_SEND_WINDOW;
    while embassy_time::Instant::now() < until {
        let Some(m) = tx.next() else {
            break;
        };
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = encode(&m, *seq, VEHICLE, &mut b);
        *seq = seq.wrapping_add(1);
        let t0 = embassy_time::Instant::now();
        if let Err(e) = write(class, &b[..n]).await {
            log::stream_lost();
            return Err(e);
        }
        tx.sent(
            &m,
            u32::try_from(t0.elapsed().as_micros()).unwrap_or(u32::MAX),
        );
    }
    Ok(())
}
