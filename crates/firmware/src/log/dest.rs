// SPDX-License-Identifier: BSD-3-Clause
//! This boot's log destination and mode (ADR-0028): the choice and its
//! warnings.

use super::*;

/// This boot's destination (`oxi_board::logdest` number, 0: none).
pub(super) static DEST: AtomicU8 = AtomicU8::new(0);
/// `LOG_DEST` asked for a destination that is not there: its value
/// (`i32::MIN`: nothing refused).
pub(super) static REFUSED: AtomicI32 = AtomicI32::new(i32::MIN);
/// `LOG_MODE` was above the destination's limit: the mode asked for (0:
/// not lowered).
pub(super) static LOWERED_FROM: AtomicU8 = AtomicU8::new(0);

/// Picks this boot's destination and mode from `LOG_DEST` and `LOG_MODE`
/// among the destinations of the board image (ADR-0028), and keeps the
/// choice for the status lines. Called once at boot, before [`Feed::new`].
pub fn choose(image: Option<&BoardImage>, log_dest: i32, log_mode: i32) -> logdest::Choice {
    let dests = image.map_or([None; MAX_LOG_DESTS], BoardImage::log_destinations);
    let c = logdest::choose(&dests, log_dest, log_mode, &crate::LOG_DESTS);
    DEST.store(c.dest.map_or(0, |d| d.kind), Ordering::Relaxed);
    REFUSED.store(c.refused.unwrap_or(i32::MIN), Ordering::Relaxed);
    LOWERED_FROM.store(c.lowered_from.unwrap_or(0), Ordering::Relaxed);
    c
}

/// The choice is the USB stream with the log on.
pub fn stream_selected_by(c: &logdest::Choice) -> bool {
    c.mode != 0 && c.dest.is_some_and(|d| d.kind == logdest::USB)
}

/// The host's file (`logdest::HOST`) is this boot's log destination and
/// the log is on.
pub fn host_selected() -> bool {
    DEST.load(Ordering::Relaxed) == logdest::HOST && mode() != Mode::Off
}

/// The USB stream is this boot's log destination and the log is on.
pub fn stream_selected() -> bool {
    DEST.load(Ordering::Relaxed) == logdest::USB && mode() != Mode::Off
}

/// The warnings of this boot's choice, as a STATUSTEXT line each (`k`: 0
/// a refused destination, 1 a lowered mode); false when there is none.
pub fn choice_warning(k: u8, t: &mut impl core::fmt::Write) -> bool {
    let dest = DEST.load(Ordering::Relaxed);
    let name = if dest == 0 {
        "no log"
    } else {
        logdest::name(dest)
    };
    match k {
        0 => {
            let v = REFUSED.load(Ordering::Relaxed);
            if v == i32::MIN {
                return false;
            }
            let _ = write!(t, "log: LOG_DEST {v} not on this board, using {name}");
        }
        _ => {
            let m = LOWERED_FROM.load(Ordering::Relaxed);
            if m == 0 {
                return false;
            }
            let _ = write!(
                t,
                "log: LOG_MODE {m} above the {name} limit, using {}",
                MODE.load(Ordering::Relaxed)
            );
        }
    }
    true
}
