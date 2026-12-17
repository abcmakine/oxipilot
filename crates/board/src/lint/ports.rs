// SPDX-License-Identifier: BSD-3-Clause
//! The ports' default functions (ADR-0014).

use std::format;

use crate::board::BoardDef;
use crate::mcu::McuDef;

use super::Report;

/// ADR-0014: the board's default function must fit the port it names.
pub(super) fn check_port_functions(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    use crate::ports::{PortCaps, UartFunction, check};
    for (name, u) in &board.uart {
        let Some(f) = &u.default else { continue };
        let Some(func) = UartFunction::from_name(f) else {
            r.schema(format!(
                "uart.{name}.default = \"{f}\": no port rule for this function (crates/board/src/ports.rs)"
            ));
            continue;
        };
        let caps = PortCaps {
            tx: u.tx.is_some(),
            rx: u.rx.is_some(),
            rx_inverted: u.rx_inverted,
            mcu_invert: mcu.mcu.uart_invert,
            flow: u.flow.is_some(),
        };
        if let Err(why) = check(func, caps) {
            r.schema(format!("uart.{name}.default = \"{f}\": {}", why.text()));
        }
    }
}
