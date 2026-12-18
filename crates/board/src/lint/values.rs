// SPDX-License-Identifier: BSD-3-Clause
//! Plain values: the application offset, the loop rate, output
//! frequencies, UART extras.

use std::format;

use crate::board::BoardDef;
use crate::mcu::McuDef;

use super::{Level, Report, Severity};

/// Longest `[out.*] labels` entry (the ground station's column).
pub const MAX_LABEL: usize = 16;

pub(super) fn check_board_values(board: &BoardDef, mcu: &McuDef, r: &mut Report) {
    // The Cortex-M vector table sits on a boundary of its size rounded up
    // to a power of two: the MCU table's `vector_table_align`.
    let align = mcu.vector_table_align();
    if let Some(off) = board.board.app_offset
        && off % align != 0
    {
        r.schema(format!(
            "board.app_offset = {off:#x}: must be a multiple of {align:#x} (vector table alignment)"
        ));
    }
    if let Some(hz) = board.board.loop_hz
        && !(50..=8000).contains(&hz)
    {
        r.schema(format!("board.loop_hz = {hz}: expected 50..8000 Hz"));
    } else if let Some(hz) = board.board.loop_hz
        && crate::load::loop_rate(hz).is_none()
    {
        r.push(
            Severity::Warning,
            Level::Schema,
            format!(
                "board.loop_hz = {hz}: this firmware runs {:?} Hz; the board boots with a loop-rate fault",
                crate::load::SUPPORTED_LOOP_HZ
            ),
        );
    }
    for (name, o) in &board.out {
        if name != "motor" && (o.positions.is_some() || o.spin.is_some()) {
            r.schema(format!(
                "out.{name}: positions and spin belong to the motor group"
            ));
        }
        if let Some(pos) = &o.positions {
            if pos.len() != o.pins.len() {
                r.schema(format!(
                    "out.{name}.positions: {} entries for {} pins",
                    pos.len(),
                    o.pins.len()
                ));
            }
            let mut seen = [false; 9];
            for &p in pos {
                match seen.get_mut(usize::from(p)) {
                    Some(s) if p >= 1 && !*s => *s = true,
                    _ => r.schema(format!(
                        "out.{name}.positions: {p} is not a frame position 1..8, or appears twice"
                    )),
                }
            }
        }
        if let Some(labels) = &o.labels {
            if labels.len() != o.pins.len() {
                r.schema(format!(
                    "out.{name}.labels: {} entries for {} pins",
                    labels.len(),
                    o.pins.len()
                ));
            }
            for l in labels {
                if l.is_empty() || l.len() > MAX_LABEL || !l.is_ascii() {
                    r.schema(format!(
                        "out.{name}.labels: `{l}` must be 1..={MAX_LABEL} ASCII characters"
                    ));
                }
                let n = board
                    .out
                    .values()
                    .flat_map(|g| g.labels.iter().flatten())
                    .filter(|x| *x == l)
                    .count();
                if n > 1 {
                    r.schema(format!(
                        "out.{name}.labels: `{l}` names more than one output"
                    ));
                }
            }
        }
        match (o.protocol.takes_pwm_hz(), o.pwm_hz) {
            (true, Some(0)) => r.schema(format!("out.{name}.pwm_hz = 0: must be above 0")),
            (true, Some(hz))
                if o.protocol == crate::MotorProtocol::Pwm
                    && !(crate::PWM_HZ_MIN..=crate::PWM_HZ_MAX).contains(&hz) =>
            {
                r.schema(format!(
                    "out.{name}.pwm_hz = {hz}: a pwm output runs {}..={} Hz (one frame must hold the 2000 us pulse, ADR-0048)",
                    crate::PWM_HZ_MIN,
                    crate::PWM_HZ_MAX
                ));
            }
            (false, Some(_)) => r.schema(format!(
                "out.{name}.pwm_hz: {:?} has its own timing; pwm_hz is for brushed and pwm outputs",
                o.protocol
            )),
            (true, None) if o.protocol == crate::MotorProtocol::Brushed => r.schema(format!(
                "out.{name}: a brushed output needs pwm_hz (its frequency is a property of the board)"
            )),
            _ => {}
        }
    }
    let dshot: usize = board
        .out
        .values()
        .filter(|o| o.protocol.needs_dma())
        .map(|o| o.pins.len())
        .sum();
    if dshot > crate::MAX_DSHOT_OUTPUTS {
        r.schema(format!(
            "out: {dshot} DShot outputs; the firmware drives at most {} (all DShot rates together)",
            crate::MAX_DSHOT_OUTPUTS
        ));
    }
    for (name, u) in &board.uart {
        if u.baud == Some(0) {
            r.schema(format!("uart.{name}.baud = 0: must be above 0"));
        }
        if u.flow_pull_up && u.flow.is_none() {
            r.schema(format!("uart.{name}.flow_pull_up without a flow pin"));
        }
    }
}
