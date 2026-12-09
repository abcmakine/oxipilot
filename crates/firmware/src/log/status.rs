// SPDX-License-Identifier: BSD-3-Clause
//! The log's health for `SYS_STATUS` and its status line.

use super::*;

/// The log for `SYS_STATUS` (B7a): `None` with `LOG_MODE` 0 or no
/// destination; healthy while the writer runs (a download pause and a
/// stream without a host included), not while starting, after a flash
/// error, or when the flash shares the IMU bus.
pub fn health() -> Option<bool> {
    if mode() == Mode::Off || DEST.load(Ordering::Relaxed) == 0 {
        return None;
    }
    Some(STATE.load(Ordering::Relaxed) == RUNNING)
}

/// Every other visit of the log line shows a standing choice warning
/// instead of the numbers.
static WARN_TURN: AtomicBool = AtomicBool::new(false);

/// The log status line: `log flash fN K KB drop D hi H feed F us` or `log
/// usb B B/s drop C+S wr W us feed F us` (C: frames the control side lost,
/// S: frames the host did not take in time, W: the longest write of one
/// LOGGING_DATA into USB); with a choice warning standing, every other
/// line is that warning.
pub fn text(t: &mut impl core::fmt::Write) {
    let warn = (REFUSED.load(Ordering::Relaxed) != i32::MIN
        || LOWERED_FROM.load(Ordering::Relaxed) != 0)
        && !WARN_TURN.fetch_xor(true, Ordering::Relaxed);
    if warn && (choice_warning(0, t) || choice_warning(1, t)) {
        return;
    }
    let ctrl = RING.dropped() + STEPS_DROPPED.load(Ordering::Relaxed);
    let feed = FEED_MAX_US.load(Ordering::Relaxed);
    let dest = DEST.load(Ordering::Relaxed);
    // The USB stream and the host's file share the stream's counters.
    let usb = dest == logdest::USB || dest == logdest::HOST;
    let name = logdest::name(dest);
    let _ = match STATE.load(Ordering::Relaxed) {
        RUNNING if usb && STREAM_STOPPED.load(Ordering::Relaxed) => write!(
            t,
            "log {name}: stopped (LOGGING_STOP), drop {ctrl}+{}",
            STREAM_DROPPED.load(Ordering::Relaxed)
        ),
        RUNNING if usb && !STREAM_ON.load(Ordering::Relaxed) => write!(
            t,
            "log {name}: no host reading, drop {ctrl}+{}",
            STREAM_DROPPED.load(Ordering::Relaxed)
        ),
        RUNNING if usb => write!(
            t,
            "log {name} {}B/s drop {ctrl}+{} wr {}us feed {feed}us",
            STREAM_BPS.load(Ordering::Relaxed),
            STREAM_DROPPED.load(Ordering::Relaxed),
            STREAM_WRITE_MAX_US.load(Ordering::Relaxed)
        ),
        RUNNING if download_active() => write!(
            t,
            "log flash f{} PAUSED: download, drop {ctrl}",
            FLIGHT.load(Ordering::Relaxed)
        ),
        RUNNING => {
            let _ = write!(
                t,
                "log flash f{} {}KB drop {ctrl} hi {} feed {feed}us",
                FLIGHT.load(Ordering::Relaxed),
                WRITTEN_KB.load(Ordering::Relaxed),
                RING.high()
            );
            match INPUTS_OFF.load(Ordering::Relaxed) {
                0 => Ok(()),
                off => write!(t, " off {off}"),
            }
        }
        NO_FLASH => write!(t, "log: the flash in the board image did not answer"),
        FAILED => write!(t, "log: FLASH ERROR, logging stopped"),
        SHARED_BUS => write!(t, "log: OFF, flash shares the IMU bus"),
        OFF => write!(t, "log: off (LOG_MODE 0)"),
        NO_DEST => write!(t, "log: none, the board offers no destination"),
        _ => write!(t, "log: starting"),
    };
}
