// SPDX-License-Identifier: BSD-3-Clause
//! The log download service's queues: the link task's requests to the
//! writer and the writer's replies.

use super::*;

/// Download requests, link task to writer.
pub(super) static DL_REQ: Queue<Request, 8> = Queue::new();
/// Download replies, writer to link task (~0.8 KB, in `.data`: an empty
/// slot is not all zero bytes). Refilled every millisecond: 8 replies a
/// millisecond is more than the USB link takes.
pub(super) static DL_OUT: Queue<Reply, 8> = Queue::new();
/// A download session is running (the log is paused).
pub(super) static DL_ACTIVE: AtomicBool = AtomicBool::new(false);
/// A session with no request and nothing sent for this long ends (a
/// ground station that listed and went away must not keep the log
/// paused).
pub(super) const DL_IDLE: embassy_time::Duration = embassy_time::Duration::from_secs(60);
/// Units the catalog holds: a 16 MB chip in 64 KB units.
pub(super) const CATALOG_UNITS: usize = 256;

/// Link task: queues a download request; false when the queue is full
/// (the ground asks again).
pub fn download_request(r: Request) -> bool {
    DL_REQ.push(r)
}

/// Link task: the next download reply to send.
pub fn download_reply() -> Option<Reply> {
    DL_OUT.pop()
}

/// Link task: a download reply is waiting.
pub fn download_pending() -> bool {
    !DL_OUT.is_empty()
}

/// A download session is running.
pub fn download_active() -> bool {
    DL_ACTIVE.load(Ordering::Relaxed)
}

/// Without a log (no flash, flash error): every list request is answered
/// with "no logs", the rest dropped.
pub(super) fn answer_no_logs() {
    while let Some(r) = DL_REQ.pop() {
        if matches!(r, Request::List { .. }) {
            let _ = DL_OUT.push(Reply::Entry {
                id: 0,
                num_logs: 0,
                last_log_num: 0,
                size: 0,
            });
        }
    }
}
