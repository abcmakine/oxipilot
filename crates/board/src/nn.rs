// SPDX-License-Identifier: BSD-3-Clause
//! A board's neural-network budget (ADR-0054 sections 6 and 7, stage NNb).
//!
//! The MCU table states what its chip can give a network (`[nn]`:
//! `step_macs_per_ms`, `window_bytes`, `backend`); a board file may only
//! lower it (its own `[nn]`, every field optional). An image is
//! NN-capable when the budget left is above zero and the backend is not
//! `"none"`: the build then enables the `nn` feature of the core crates
//! (`tools/fw-build.sh`, checked by the firmware's `build.rs`), and the
//! placement keeps the manifest's entries marked `when = "nn"` (the NN
//! topics, the NN task and its executor). Without it the image is the
//! one built before the door, byte for byte.

use std::format;
use std::string::{String, ToString};

use serde::Deserialize;

use crate::board::BoardDef;
use crate::lint::Report;
use crate::mcu::McuDef;

/// The backends a budget may name.
pub const BACKENDS: &[&str] = &["cpu", "npu", "none"];

/// The capability name of an NN-capable image (a manifest entry's `when`).
pub const CAPABILITY: &str = "nn";

/// An MCU table's `[nn]`.
#[derive(Debug, Deserialize, Clone, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct NnBudget {
    /// Multiply-adds per millisecond a network may take on the control
    /// core (measured on the bench, conservative). 0: none.
    pub step_macs_per_ms: u32,
    /// RAM for a network's time window, bytes (ADR-0054 section 10).
    pub window_bytes: u32,
    /// Where networks run: `cpu`, `npu` or `none`.
    pub backend: String,
}

impl NnBudget {
    /// No budget: an MCU table without `[nn]`.
    #[must_use]
    pub fn none() -> Self {
        Self {
            step_macs_per_ms: 0,
            window_bytes: 0,
            backend: "none".to_string(),
        }
    }

    /// The image carries the door (the `nn` feature).
    #[must_use]
    pub fn capable(&self) -> bool {
        self.step_macs_per_ms > 0 && self.backend != "none"
    }
}

/// A board file's `[nn]`: each field may only lower the MCU's.
#[derive(Debug, Deserialize, Clone, Default, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct NnLimit {
    /// At most the MCU's.
    #[serde(default)]
    pub step_macs_per_ms: Option<u32>,
    /// At most the MCU's.
    #[serde(default)]
    pub window_bytes: Option<u32>,
    /// The MCU's backend or `"none"` (turns the door off on this board).
    #[serde(default)]
    pub backend: Option<String>,
}

/// The budget an image of `board` on `mcu` gets: the MCU's, lowered by
/// the board file (a higher board value is a lint error and is ignored
/// here: the MCU's stands).
#[must_use]
pub fn budget(board: Option<&BoardDef>, mcu: &McuDef) -> NnBudget {
    let mut b = mcu.nn.clone().unwrap_or_else(NnBudget::none);
    if let Some(l) = board.and_then(|d| d.nn.as_ref()) {
        if let Some(m) = l.step_macs_per_ms {
            b.step_macs_per_ms = b.step_macs_per_ms.min(m);
        }
        if let Some(w) = l.window_bytes {
            b.window_bytes = b.window_bytes.min(w);
        }
        if l.backend.as_deref() == Some("none") {
            b.backend = "none".to_string();
        }
    }
    b
}

/// The capabilities of an image (the manifest's `when` values it keeps).
#[must_use]
pub fn capabilities(board: Option<&BoardDef>, mcu: &McuDef) -> std::vec::Vec<&'static str> {
    if budget(board, mcu).capable() {
        std::vec![CAPABILITY]
    } else {
        std::vec::Vec::new()
    }
}

/// The checks of `[nn]` in the MCU table and the board file.
pub(crate) fn lint(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    let m = mcu.nn.clone().unwrap_or_else(NnBudget::none);
    if !BACKENDS.contains(&m.backend.as_str()) {
        r.schema(format!(
            "mcu/{}.toml: nn.backend = \"{}\" is unknown (known: {})",
            mcu.mcu.name,
            m.backend,
            BACKENDS.join(", ")
        ));
    }
    let Some(l) = &board.nn else {
        return;
    };
    for (name, v, max) in [
        ("step_macs_per_ms", l.step_macs_per_ms, m.step_macs_per_ms),
        ("window_bytes", l.window_bytes, m.window_bytes),
    ] {
        if let Some(v) = v
            && v > max
        {
            r.schema(format!(
                "nn.{name} = {v}: a board may only lower its MCU's budget (mcu/{}.toml: {max})",
                mcu.mcu.name
            ));
        }
    }
    if let Some(be) = &l.backend
        && be != "none"
        && *be != m.backend
    {
        r.schema(format!(
            "nn.backend = \"{be}\": a board may keep its MCU's backend (\"{}\") or turn it off (\"none\")",
            m.backend
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mcu(nn: &str) -> McuDef {
        let text = format!("[mcu]\nname = \"x\"\nsource = \"test\"\n{nn}");
        toml::from_str(&text).unwrap_or_else(|e| panic!("{e}"))
    }

    fn board(nn: &str) -> BoardDef {
        let text = format!("[board]\nname = \"b\"\nuid = \"b\"\nmcu = \"x\"\n{nn}");
        toml::from_str(&text).unwrap_or_else(|e| panic!("{e}"))
    }

    const CPU: &str = "[nn]\nstep_macs_per_ms = 500\nwindow_bytes = 4096\nbackend = \"cpu\"\n";

    #[test]
    fn an_mcu_without_a_budget_is_not_capable() {
        assert!(!budget(None, &mcu("")).capable());
        assert!(capabilities(None, &mcu("")).is_empty());
    }

    #[test]
    fn an_mcu_budget_makes_its_boards_capable() {
        assert!(budget(None, &mcu(CPU)).capable());
        assert_eq!(capabilities(Some(&board("")), &mcu(CPU)), [CAPABILITY]);
    }

    #[test]
    fn a_board_may_lower_or_turn_off_the_budget() {
        let m = mcu(CPU);
        let b = budget(Some(&board("[nn]\nstep_macs_per_ms = 100\n")), &m);
        assert_eq!(b.step_macs_per_ms, 100);
        assert!(b.capable());
        assert!(!budget(Some(&board("[nn]\nbackend = \"none\"\n")), &m).capable());
        assert!(!budget(Some(&board("[nn]\nstep_macs_per_ms = 0\n")), &m).capable());
    }

    #[test]
    fn a_board_may_not_raise_the_budget() {
        let m = mcu(CPU);
        let b = board("[nn]\nstep_macs_per_ms = 600\nbackend = \"npu\"\n");
        let mut r = Report::default();
        lint(&b, &m, &mut r);
        assert_eq!(r.diagnostics.len(), 2, "{:?}", r.diagnostics);
        // And the higher number is not taken.
        assert_eq!(budget(Some(&b), &m).step_macs_per_ms, 500);
    }

    #[test]
    fn an_unknown_backend_is_refused() {
        let mut r = Report::default();
        lint(
            &board(""),
            &mcu("[nn]\nstep_macs_per_ms = 1\nwindow_bytes = 0\nbackend = \"gpu\"\n"),
            &mut r,
        );
        assert!(r.has_errors());
    }
}
