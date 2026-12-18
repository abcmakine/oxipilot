// SPDX-License-Identifier: BSD-3-Clause
//! Log download: the requests queued for the log writer and its replies.

use oxi_log::download::{Reply, Request};
use oxi_mavlink::{
    Data90, Frame, LogData, LogEntry, LogRequestData, LogRequestEnd, LogRequestList, MAX_FRAME_LEN,
    StatusText, Text50, encode, severity,
};

use super::VEHICLE;
use crate::commands::is_armed;
use crate::log;
use crate::target::transport::{Transport, WriteError, write};

/// How long one link iteration sends log download replies.
pub(crate) const LOG_SEND_WINDOW: embassy_time::Duration = embassy_time::Duration::from_millis(35);

/// LOG_REQUEST_LIST / LOG_REQUEST_DATA / LOG_REQUEST_END: queued for the
/// log writer, which answers from the flash (`log.rs`). While armed only
/// the end is taken; a list request gets a warning instead. False when the
/// frame is none of these.
pub(crate) async fn handle_log(f: &Frame, class: &mut Transport, seq: &mut u8) -> bool {
    let r = if let Some(m) = f.parse::<LogRequestList>() {
        Request::List {
            start: m.start,
            end: m.end,
        }
    } else if let Some(m) = f.parse::<LogRequestData>() {
        Request::Data {
            id: m.id,
            ofs: m.ofs,
            count: m.count,
        }
    } else if f.parse::<LogRequestEnd>().is_some() {
        Request::End
    } else {
        return false;
    };
    if r != Request::End && is_armed() {
        if matches!(r, Request::List { .. }) {
            let st = StatusText {
                severity: severity::WARNING,
                text: Text50::from_text("log download: not while armed"),
            };
            let mut b = [0u8; MAX_FRAME_LEN];
            let n = encode(&st, *seq, VEHICLE, &mut b);
            *seq = seq.wrapping_add(1);
            let _ = write(class, &b[..n]).await;
        }
        return true;
    }
    // A full queue drops the request: the ground asks again.
    let _ = log::download_request(r);
    true
}

/// Sends the writer's download replies for up to [`LOG_SEND_WINDOW`].
pub(crate) async fn send_log_replies(
    class: &mut Transport,
    seq: &mut u8,
) -> Result<(), WriteError> {
    let until = embassy_time::Instant::now() + LOG_SEND_WINDOW;
    let mut idle = 0;
    while embassy_time::Instant::now() < until {
        let Some(r) = log::download_reply() else {
            // The writer fills the queue every millisecond; a few empty
            // looks mean there is nothing to send now.
            idle += 1;
            if idle > 3 {
                break;
            }
            embassy_time::Timer::after_millis(1).await;
            continue;
        };
        idle = 0;
        let mut b = [0u8; MAX_FRAME_LEN];
        let n = match r {
            Reply::Entry {
                id,
                num_logs,
                last_log_num,
                size,
            } => encode(
                &LogEntry {
                    time_utc: 0,
                    size,
                    id,
                    num_logs,
                    last_log_num,
                },
                *seq,
                VEHICLE,
                &mut b,
            ),
            Reply::Data {
                id,
                ofs,
                count,
                data,
            } => encode(
                &LogData {
                    ofs,
                    id,
                    count,
                    data: Data90(data),
                },
                *seq,
                VEHICLE,
                &mut b,
            ),
        };
        *seq = seq.wrapping_add(1);
        write(class, &b[..n]).await?;
    }
    Ok(())
}
