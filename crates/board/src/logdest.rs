// SPDX-License-Identifier: BSD-3-Clause
//! Log destinations as a board capability (ADR-0028).
//!
//! The board file lists where the board can write its flight log and the
//! limits of each (`[log.dest.<name>]`); the image carries one
//! [`crate::image::TAG_LOG_DEST`] record per destination. The parameter
//! `LOG_DEST` picks one of them at boot ([`choose`]): 0 is the board's
//! default, the others are the destination numbers below. A destination
//! the board does not offer, or this firmware cannot write to, is refused
//! visibly: the board's default is used instead and [`Choice`] says what
//! was asked. A board without the records behaves as before them: its
//! `flash` sensor, when it has one, is its only destination.
//!
//! The numbering is fixed (it is the parameter's value and the image's
//! kind byte): never reuse or renumber one.

use crate::image::{BoardImage, LogDest, MAX_LOG_DESTS};

/// `LOG_DEST` 0: the board's default destination.
pub const DEFAULT: u8 = 0;
/// The SPI NOR flash named by the board's `flash` sensor (ADR-0013).
pub const FLASH: u8 = 1;
/// A live stream of the log over the USB MAVLink link (LOGGING_DATA).
pub const USB: u8 = 2;
/// A region of the MCU's own flash (address and size from the board;
/// normal mode only). Reserved: no firmware writes it yet.
pub const INTERNAL: u8 = 3;

/// A file on the processor beside the flight controller, written by a
/// service there (the K3 family: Linux, over the log's own RPMsg
/// endpoint, ADR-0059 Decision 9). The frames are those of the USB stream.
pub const HOST: u8 = 4;

/// The destination names of the board file, by number.
pub const NAMES: [(u8, &str); 4] = [
    (FLASH, "flash"),
    (USB, "usb"),
    (INTERNAL, "internal"),
    (HOST, "host"),
];

/// The highest `LOG_MODE` (2: replay).
pub const MODE_MAX: u8 = 2;

/// A destination's board-file name ("?" for an unknown number).
#[must_use]
pub fn name(kind: u8) -> &'static str {
    NAMES
        .iter()
        .find(|(k, _)| *k == kind)
        .map_or("?", |(_, n)| n)
}

/// A destination's number from its board-file name.
#[must_use]
pub fn kind_of(name: &str) -> Option<u8> {
    NAMES.iter().find(|(_, n)| *n == name).map(|(k, _)| *k)
}

/// `LOG_MODE` as the firmware reads it: 0 off, 2 replay, anything else
/// normal.
#[must_use]
pub const fn mode_of(log_mode: i32) -> u8 {
    match log_mode {
        0 => 0,
        2 => 2,
        _ => 1,
    }
}

impl BoardImage {
    /// The board's log destinations: the declared ones, or, without a
    /// declaration, its `flash` sensor (replay allowed, the default), as
    /// before destinations were declared.
    #[must_use]
    pub fn log_destinations(&self) -> [Option<LogDest>; MAX_LOG_DESTS] {
        if self.log_dests.iter().any(Option::is_some) {
            return self.log_dests;
        }
        let mut out = [None; MAX_LOG_DESTS];
        if self.sensors().any(|s| s.family.as_str() == "flash") {
            out[0] = Some(LogDest {
                kind: FLASH,
                max_mode: MODE_MAX,
                default: true,
                address: 0,
                size: 0,
            });
        }
        out
    }
}

/// What the log does this boot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Choice {
    /// The destination written to (`None`: the board offers none this
    /// firmware can write).
    pub dest: Option<LogDest>,
    /// The `LOG_MODE` in effect: 0 off, 1 normal, 2 replay.
    pub mode: u8,
    /// `LOG_DEST` asked for a destination the board does not offer or
    /// this firmware cannot write: its value (the default is used).
    pub refused: Option<i32>,
    /// `LOG_MODE` was above the destination's limit: the mode asked for
    /// (the limit is used).
    pub lowered_from: Option<u8>,
}

/// Picks the destination and the mode from `LOG_DEST` and `LOG_MODE`.
/// `dests`: the board's ([`BoardImage::log_destinations`]); `supported`:
/// the destination numbers this firmware writes.
#[must_use]
pub fn choose(dests: &[Option<LogDest>], log_dest: i32, log_mode: i32, supported: &[u8]) -> Choice {
    let usable = || {
        dests
            .iter()
            .flatten()
            .filter(|d| supported.contains(&d.kind))
    };
    let default = usable().find(|d| d.default).or_else(|| usable().next());
    let asked = usable().find(|d| i32::from(d.kind) == log_dest);
    let (dest, refused) = match (log_dest, asked) {
        (0, _) => (default.copied(), None),
        (_, Some(d)) => (Some(*d), None),
        (v, None) => (default.copied(), Some(v)),
    };
    let mut mode = mode_of(log_mode);
    let mut lowered_from = None;
    if let Some(d) = dest
        && mode > d.max_mode
    {
        lowered_from = Some(mode);
        mode = d.max_mode;
    }
    Choice {
        dest,
        mode,
        refused,
        lowered_from,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn d(kind: u8, max_mode: u8, default: bool) -> Option<LogDest> {
        Some(LogDest {
            kind,
            max_mode,
            default,
            address: 0,
            size: 0,
        })
    }

    const BOTH: [Option<LogDest>; 4] = [d(FLASH, 2, true), d(USB, 1, false), None, None];
    const FW: [u8; 2] = [FLASH, USB];

    #[test]
    fn zero_is_the_board_default_and_a_listed_number_is_taken() {
        let c = choose(&BOTH, 0, 1, &FW);
        assert_eq!(c.dest.map(|d| d.kind), Some(FLASH));
        assert_eq!((c.refused, c.lowered_from), (None, None));
        assert_eq!(choose(&BOTH, 2, 1, &FW).dest.map(|d| d.kind), Some(USB));
    }

    #[test]
    fn a_destination_the_board_lacks_is_refused_and_the_default_used() {
        let usb_only = [d(USB, 2, true), None, None, None];
        let c = choose(&usb_only, i32::from(FLASH), 1, &FW);
        assert_eq!(c.dest.map(|d| d.kind), Some(USB));
        assert_eq!(c.refused, Some(1));
        assert_eq!(choose(&usb_only, 7, 1, &FW).refused, Some(7));
        assert_eq!(choose(&usb_only, -1, 1, &FW).refused, Some(-1));
    }

    #[test]
    fn a_destination_the_firmware_cannot_write_is_refused_too() {
        let internal = [d(INTERNAL, 1, true), d(USB, 2, false), None, None];
        let c = choose(&internal, i32::from(INTERNAL), 1, &FW);
        assert_eq!(c.dest.map(|d| d.kind), Some(USB));
        assert_eq!(c.refused, Some(3));
        // Its default flag does not make it the default either.
        assert_eq!(choose(&internal, 0, 1, &FW).dest.map(|d| d.kind), Some(USB));
    }

    #[test]
    fn a_mode_above_the_limit_is_lowered_and_said() {
        let c = choose(&BOTH, i32::from(USB), 2, &FW);
        assert_eq!((c.mode, c.lowered_from), (1, Some(2)));
        let c = choose(&BOTH, 0, 2, &FW);
        assert_eq!((c.mode, c.lowered_from), (2, None));
        // Off stays off; an odd value is normal, as LOG_MODE reads it.
        assert_eq!(choose(&BOTH, 2, 0, &FW).mode, 0);
        assert_eq!(choose(&BOTH, 0, 9, &FW).mode, 1);
    }

    #[test]
    fn a_board_without_destinations_logs_nowhere() {
        let c = choose(&[None; 4], 0, 1, &FW);
        assert_eq!(c.dest, None);
        assert_eq!(choose(&[None; 4], 2, 1, &FW).refused, Some(2));
    }

    #[test]
    fn names_and_numbers_agree() {
        for (k, n) in NAMES {
            assert_eq!(kind_of(n), Some(k));
            assert_eq!(name(k), n);
        }
        assert_eq!(kind_of("sd"), None);
        assert_eq!(name(9), "?");
    }
}
