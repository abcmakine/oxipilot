// SPDX-License-Identifier: BSD-3-Clause
//! The vehicle classes a board is for (DL71, ADR-0052 section 2, stage
//! FW1).
//!
//! A board file lists them in `[board] classes`; absent means
//! `["multirotor"]`, the first name is the board's default class. The
//! build takes one cargo feature per class (`class-<name>`, from
//! `tools/fw-build.sh`), the board image carries the list as a bit mask
//! ([`crate::image::TAG_CLASSES`], only when it is not the default), and
//! the firmware refuses at boot an image that asks for a class it was not
//! built with ([`first_missing`]).

/// Bit of the multirotor class.
pub const MULTIROTOR: u8 = 1 << 0;
/// Bit of the plane class (fixed wing, ADR-0052).
pub const PLANE: u8 = 1 << 1;
/// Bit reserved for the rover class (ground; a boat is a rover frame,
/// ADR-0053). Not in [`NAMES`]: boardlint refuses `"rover"` until stage
/// R1 adds it there.
pub const ROVER: u8 = 1 << 2;
/// Bit reserved for the sub class (underwater, ROV, ADR-0053). Not in
/// [`NAMES`] until stage S1.
pub const SUB: u8 = 1 << 3;
/// Bit reserved for the VTOL class (ADR-0053). Not in [`NAMES`] until
/// stage V1.
pub const VTOL: u8 = 1 << 4;
/// The classes whose bit is reserved but which no board file may name
/// yet, with the name each will take (ADR-0053). A class moves from here
/// to [`NAMES`] in its stage 1.
pub const RESERVED: [(&str, u8); 3] = [("rover", ROVER), ("sub", SUB), ("vtol", VTOL)];
/// Every class name a board file may write, with its bit, in bit order.
pub const NAMES: [(&str, u8); 2] = [("multirotor", MULTIROTOR), ("plane", PLANE)];
/// The classes of a board file that lists none, and of an image without
/// the record.
pub const DEFAULT: u8 = MULTIROTOR;

/// The bit of a class name (`None`: not a class).
#[must_use]
pub fn bit(name: &str) -> Option<u8> {
    NAMES.iter().find(|(n, _)| *n == name).map(|&(_, b)| b)
}

/// The name of a single class bit (`None`: not exactly one known class).
#[must_use]
pub fn name(bit: u8) -> Option<&'static str> {
    NAMES.iter().find(|&&(_, b)| b == bit).map(|&(n, _)| n)
}

/// The lowest class the image asks for that the firmware was not built
/// with (`None`: every class asked for is built).
#[must_use]
pub const fn first_missing(asked: u8, built: u8) -> Option<u8> {
    let missing = asked & !built;
    if missing == 0 {
        None
    } else {
        Some(missing & missing.wrapping_neg())
    }
}

/// The checks of `[board] classes`: a known name, none twice, a list that
/// is not empty. The output count is not checked (owner, 2026-12-01:
/// limiting by outputs can block experimental work; ADR-0052 section 2
/// item 2). Whether the image fits the flash with its classes is the
/// `size` gate's (ADR-0049).
#[cfg(feature = "std")]
pub(crate) fn lint(board: &crate::board::BoardDef, r: &mut crate::lint::Report) {
    use std::format;
    let Some(list) = &board.board.classes else {
        return;
    };
    if list.is_empty() {
        r.schema("board.classes is empty: list at least one class or leave it out".into());
    }
    let mut seen = 0u8;
    for n in list {
        let Some(b) = bit(n) else {
            let known: std::vec::Vec<&str> = NAMES.iter().map(|(n, _)| *n).collect();
            r.schema(format!(
                "board.classes: unknown class \"{n}\" (known: {})",
                known.join(", ")
            ));
            continue;
        };
        if seen & b != 0 {
            r.schema(format!("board.classes: \"{n}\" listed twice"));
        }
        seen |= b;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_bits_round_trip() {
        for (n, b) in NAMES {
            assert_eq!(bit(n), Some(b));
            assert_eq!(name(b), Some(n));
        }
        assert_eq!(bit("rover"), None);
        assert_eq!(name(MULTIROTOR | PLANE), None);
    }

    #[test]
    fn a_reserved_class_is_not_a_class_yet() {
        for (n, b) in RESERVED {
            assert_eq!(bit(n), None, "{n} is reserved, not a class");
            assert_eq!(name(b), None);
            assert!(NAMES.iter().all(|&(_, k)| k & b == 0), "{n} bit taken");
        }
    }

    #[test]
    fn a_class_not_built_is_found_and_a_built_one_is_not() {
        assert_eq!(first_missing(MULTIROTOR, MULTIROTOR), None);
        assert_eq!(first_missing(MULTIROTOR, MULTIROTOR | PLANE), None);
        assert_eq!(first_missing(PLANE, MULTIROTOR), Some(PLANE));
        assert_eq!(first_missing(MULTIROTOR | PLANE, PLANE), Some(MULTIROTOR));
        assert_eq!(first_missing(0, 0), None);
    }

    /// The class errors boardlint gives for the GEPRC's file with
    /// `classes` set to `list` (four DShot motor outputs, nothing else).
    #[cfg(feature = "std")]
    fn errors_with(list: &str) -> std::vec::Vec<std::string::String> {
        let text = include_str!("../../../boards/geprc-f405-hd.toml")
            .replace("[board]\n", &std::format!("[board]\nclasses = {list}\n"));
        let board = crate::board::parse(&text).unwrap();
        let mut r = crate::lint::Report::default();
        lint(&board, &mut r);
        r.diagnostics.into_iter().map(|d| d.message).collect()
    }

    #[cfg(feature = "std")]
    #[test]
    fn boardlint_refuses_an_unknown_repeated_or_empty_class_list() {
        assert!(errors_with("[\"multirotor\"]").is_empty());
        assert!(errors_with("[\"multirotor\", \"plane\"]").is_empty());
        assert!(errors_with("[\"rover\"]")[0].contains("unknown class \"rover\""));
        assert!(errors_with("[\"vtol\"]")[0].contains("unknown class \"vtol\""));
        assert!(errors_with("[\"plane\", \"plane\"]")[0].contains("listed twice"));
        assert!(errors_with("[]")[0].contains("empty"));
    }

    #[cfg(feature = "std")]
    #[test]
    fn a_class_is_not_refused_for_its_output_count() {
        // One motor output, both classes: allowed (owner, 2026-12-01).
        let text = include_str!("../../../boards/geprc-f405-hd.toml")
            .replace(
                "pins = [\"PA8\", \"PA9\", \"PA10\", \"PC8\"]",
                "pins = [\"PA8\"]",
            )
            .replace(
                "[board]\n",
                "[board]\nclasses = [\"multirotor\", \"plane\"]\n",
            );
        let board = crate::board::parse(&text).unwrap();
        let mut r = crate::lint::Report::default();
        lint(&board, &mut r);
        assert!(r.diagnostics.is_empty(), "{:?}", r.diagnostics);
    }
}
