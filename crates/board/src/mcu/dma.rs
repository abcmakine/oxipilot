// SPDX-License-Identifier: BSD-3-Clause
//! DMA requests and the choices boardlint offers for them.

use std::format;
use std::string::String;
use std::vec::Vec;

use serde::Deserialize;

use crate::DmaSlot;

use super::table::McuDef;

/// A place a DMA request can be bound to, as boardlint offers it: a fixed
/// slot, or a pool stream with the request number.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DmaChoice {
    /// Controller.
    pub dma: u8,
    /// Stream.
    pub stream: u8,
    /// F4: the stream's channel; with a multiplexer: the request number.
    pub line: u8,
    /// Whether `line` is a multiplexer request number.
    pub mux: bool,
}

impl DmaChoice {
    /// The solver label: `dma2.s3.c3` (channel) or `dma1.s0.r37` (request).
    #[must_use]
    pub fn label(&self) -> String {
        let k = if self.mux { 'r' } else { 'c' };
        format!("dma{}.s{}.{k}{}", self.dma, self.stream, self.line)
    }

    /// The conflict unit: the stream.
    #[must_use]
    pub fn stream_key(&self) -> String {
        format!("dma{}.s{}", self.dma, self.stream)
    }
}

/// Options of a DMA request: fixed slots (`options`, F4) or, on an MCU with
/// `[dma_mux]`, the multiplexer's request number (`request`).
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DmaRequest {
    /// Options; lint looks for a conflict-free one among them.
    #[serde(default)]
    pub options: Vec<DmaSlot>,
    /// The request number at the multiplexer (DMAMUX `DMAREQ_ID`).
    #[serde(default)]
    pub request: Option<u8>,
    /// Whether the entry was compared line by line with the source document.
    #[serde(default)]
    pub verified: bool,
}

/// One DMA form per table: fixed slots everywhere, or request numbers
/// everywhere with a `[dma_mux]` pool.
pub(super) fn check_dma_form(mcu: &McuDef, e: &mut Vec<String>) {
    if let Some(mux) = &mcu.dma_mux {
        if mux.pool.is_empty() {
            e.push("[dma_mux] pool: empty".into());
        }
        let mut channels: Vec<(u16, u16, u8)> = Vec::new();
        for (i, c) in mux.pool.iter().enumerate() {
            if c.dma == 0 || c.streams == 0 || c.streams > 16 {
                e.push(format!(
                    "[dma_mux] pool: dma {} with {} streams: a controller number above 0 and 1..=16 streams",
                    c.dma, c.streams
                ));
            }
            if mux.pool[..i].iter().any(|o| o.dma == c.dma) {
                e.push(format!("[dma_mux] pool: dma {} twice", c.dma));
            }
            let (a, b) = (
                u16::from(c.channel),
                u16::from(c.channel) + u16::from(c.streams),
            );
            if let Some(&(_, _, o)) = channels.iter().find(|(x, y, _)| a < *y && *x < b) {
                e.push(format!(
                    "[dma_mux] pool: the channels of dma {} overlap those of dma {o}",
                    c.dma
                ));
            }
            channels.push((a, b, c.dma));
        }
    }
    for (name, d) in &mcu.dma {
        let mux = mcu.dma_mux.is_some();
        match (d.request.is_some(), !d.options.is_empty()) {
            (true, true) => e.push(format!(
                "[dma.{name}]: fixed options and a request number; one form per entry"
            )),
            (false, false) => e.push(format!("[dma.{name}]: no options and no request")),
            (true, false) if !mux => e.push(format!(
                "[dma.{name}] request: a request number needs a [dma_mux] pool"
            )),
            (false, true) if mux => e.push(format!(
                "[dma.{name}] options: the table has a [dma_mux]; give the request number instead of fixed slots"
            )),
            _ => {}
        }
    }
}
