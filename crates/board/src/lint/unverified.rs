// SPDX-License-Identifier: BSD-3-Clause
//! Warnings for MCU table entries no one has verified on a board.

use std::format;
use std::string::{String, ToString};
use std::vec::Vec;

use crate::Pin;
use crate::board::BoardDef;
use crate::mcu::McuDef;

use super::assign::{Request, timer_of};
use super::pins::Usage;
use super::{Level, Report, Severity};

pub(super) fn warn_unverified(
    usages: &[Usage],
    reqs: &[Request],
    board: &BoardDef,
    mcu: &McuDef,
    r: &mut Report,
) {
    // Port pins in port order (PA2 before PA10), pads by name.
    let mut pins: Vec<String> = usages
        .iter()
        .map(|u| u.pin.clone())
        .filter(|p| mcu.pin.get(p).is_some_and(|c| !c.verified))
        .collect();
    pins.sort_by_key(|p| (Pin::parse(p), p.clone()));
    pins.dedup();

    // DMA requests in use: SPI rx/tx and the timer channels of DShot outputs
    // (all candidates if the channel chosen in the assignment is not known).
    let mut dma: Vec<String> = reqs
        .iter()
        .filter(|q| mcu.dma.contains_key(&q.name))
        .map(|q| q.name.clone())
        .collect();
    for o in board.out.values().filter(|o| o.protocol.needs_dma()) {
        for p in &o.pins {
            if let Some(c) = mcu.pin.get(p) {
                dma.extend(c.af.keys().filter(|a| timer_of(a).is_some()).cloned());
            }
        }
    }
    // The bidirectional DShot capture's timer requests (ADR-0025).
    dma.extend(
        r.assignment
            .iter()
            .filter(|(q, _)| q.starts_with("capture."))
            .filter_map(|(_, l)| l.split_whitespace().next().map(str::to_string)),
    );
    dma.retain(|d| mcu.dma.get(d).is_some_and(|x| !x.verified));
    dma.sort();
    dma.dedup();
    // Schema S1 sections a board relies on.
    let mut other: Vec<&str> = Vec::new();
    let uses_dma = reqs.iter().any(|q| mcu.dma.contains_key(&q.name))
        || board.out.values().any(|o| o.protocol.needs_dma());
    if uses_dma && mcu.dma_mux.as_ref().is_some_and(|m| !m.verified) {
        other.push("dma_mux");
    }
    if board.board.supply.is_some() && mcu.power.as_ref().is_some_and(|p| !p.verified) {
        other.push("power");
    }

    if !pins.is_empty() || !dma.is_empty() || !other.is_empty() {
        let other = if other.is_empty() {
            String::new()
        } else {
            format!(", other: [{}]", other.join(", "))
        };
        r.push(
            Severity::Warning,
            Level::Resource,
            format!(
                "unverified {} entries in use — pin: [{}], dma: [{}]{other}",
                mcu.mcu.name,
                pins.join(", "),
                dma.join(", ")
            ),
        );
    }
}
