// SPDX-License-Identifier: BSD-3-Clause
//! The OSD chip (ADR-0027).

use std::format;

use crate::board::BoardDef;

use super::{Report, bus_kind};

/// ADR-0027: a known OSD chip on an SPI bus of its own, at a clock it
/// takes.
pub(super) fn check_osd(board: &BoardDef, r: &mut Report) {
    let Some(o) = &board.osd else { return };
    if !crate::board::OSD_CHIPS.contains(&o.kind.as_str()) {
        r.schema(format!(
            "osd.type = \"{}\": unknown OSD chip (known: {})",
            o.kind,
            crate::board::OSD_CHIPS.join(", ")
        ));
    }
    match board.bus.get(&o.bus).map(|_| bus_kind(&o.bus)) {
        None => r.schema(format!(
            "osd.bus = \"{}\": no such [bus.{}] is defined",
            o.bus, o.bus
        )),
        Some(Some("spi")) => {}
        Some(_) => r.schema(format!(
            "osd.bus = \"{}\": the OSD chip needs an SPI bus",
            o.bus
        )),
    }
    for name in board
        .sensor
        .iter()
        .filter(|(_, s)| s.bus == o.bus)
        .map(|(k, _)| k)
    {
        r.schema(format!(
            "osd.bus = \"{}\" is also sensor.{name}'s: the OSD needs its own SPI bus",
            o.bus
        ));
    }
    if let Some(hz) = o.spi_hz
        && !(1_000_000..=crate::board::OSD_SPI_HZ_MAX).contains(&hz)
    {
        r.schema(format!(
            "osd.spi_hz = {hz}: expected 1000000..={}",
            crate::board::OSD_SPI_HZ_MAX
        ));
    }
}
