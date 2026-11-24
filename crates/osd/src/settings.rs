// SPDX-License-Identifier: BSD-3-Clause
//! The OSD settings table (ADR-0027) and its ground-station contract.
//!
//! A table of its own, separate from the core's: the core's table is in
//! every log header and close to the size of its flash store, and an OSD
//! layout changes nothing the core computes. The firmware keeps it, saves
//! it in its own record next to the core's (one Save writes both) and
//! serves it over MAVLink as component [`COMPONENT_ID`].
//!
//! # Values
//!
//! | Name | Type | Range | Default | Meaning |
//! |---|---|---|---|---|
//! | `OSD_VIDEO` | INT32 | 0..2 | 0 | 0 the camera's standard (PAL without a camera), 1 PAL, 2 NTSC |
//! | `OSD_FONT` | INT32 | 0..1 | 0 | 0 ASCII glyphs only, 1 also the Betaflight font's horizon and crosshair symbols |
//! | `OSD_*_POS` | INT32 | 0..1535 | per element | one element: [`pack`] |
//!
//! An element value is `enabled * 1024 + row * 32 + column`: bits 0..4
//! the column (0..29), bits 5..9 the row (0..15), bit 10 shown. Rows are
//! counted on PAL's 16; on NTSC (13 rows) a row past 12 is drawn on row
//! 12. A value with a column past 29, a row past 15 or a bit above 10 is
//! refused (the answer carries the value in effect).

use core_types::{ParamId, ParamValue};
use oxi_params::{ParamDef, ParamError, ParamSet};

/// MAVLink component id the table is served under (`MAV_COMP_ID_OSD`).
pub const COMPONENT_ID: u8 = 157;

/// Highest column of an element.
pub const MAX_COL: u8 = 29;
/// Highest row of an element (PAL).
pub const MAX_ROW: u8 = 15;
/// The shown bit of a packed element.
pub const SHOWN: i32 = 1 << 10;

/// One element's packed position: `shown * 1024 + row * 32 + col`.
#[must_use]
pub const fn pack(shown: bool, col: u8, row: u8) -> i32 {
    (if shown { SHOWN } else { 0 }) | (((row & 0x1F) as i32) << 5) | ((col & 0x1F) as i32)
}

/// `(shown, column, row)` of a packed value; `None` when it is not one
/// (see the module docs).
#[must_use]
pub const fn unpack(v: i32) -> Option<(bool, u8, u8)> {
    if v < 0 || v > (SHOWN | 0x3FF) {
        return None;
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "masked"
    )]
    let (col, row) = ((v & 0x1F) as u8, ((v >> 5) & 0x1F) as u8);
    if col > MAX_COL || row > MAX_ROW {
        return None;
    }
    Some((v & SHOWN != 0, col, row))
}

/// What the OSD can show, in table order (after the two settings).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Element {
    /// The text `OXIPILOT`.
    Name,
    /// Pack voltage, `16.4V`.
    BatteryV,
    /// Average cell voltage, `4.10V` (cell count from `BAT_CELLS`, or
    /// counted from the voltage).
    CellV,
    /// Flight mode while armed (`STAB`, `ALTHLD`, ...).
    Mode,
    /// `ARMED` or `DISARMED`.
    Armed,
    /// One warning: why arming would be refused while disarmed, low
    /// battery, failsafe.
    Warnings,
    /// Armed time, `MM:SS`.
    FlightTime,
    /// Estimated height, `A 12.3M`.
    Altitude,
    /// Climb rate, `VS 1.2` (m/s).
    VerticalSpeed,
    /// Throttle stick, `THR 45` (percent).
    Throttle,
    /// RC link: `RC 100` (link quality), `RC OK`, `RC LOST`, `NO RC`.
    RcLink,
    /// GNSS: `SAT 12 3D`.
    Gnss,
    /// Heading, `HDG 123` (degrees).
    Heading,
    /// Artificial horizon, nine cells wide around its position.
    Horizon,
    /// Crosshair, three cells around its position.
    Crosshair,
}

/// Elements in table order.
pub const ELEMENTS: [Element; 15] = [
    Element::Name,
    Element::BatteryV,
    Element::CellV,
    Element::Mode,
    Element::Armed,
    Element::Warnings,
    Element::FlightTime,
    Element::Altitude,
    Element::VerticalSpeed,
    Element::Throttle,
    Element::RcLink,
    Element::Gnss,
    Element::Heading,
    Element::Horizon,
    Element::Crosshair,
];

/// `OSD_VIDEO`.
pub const VIDEO: usize = 0;
/// `OSD_FONT`.
pub const FONT: usize = 1;
/// Index of the first element.
pub const FIRST_ELEMENT: usize = 2;
/// Entries in the table.
pub const COUNT: usize = FIRST_ELEMENT + ELEMENTS.len();

/// The table type.
pub type Table = ParamSet<COUNT>;

const fn setting(name: &'static str, max: f32, doc: &'static str) -> ParamDef {
    ParamDef {
        name,
        default: ParamValue::I32(0),
        min: 0.0,
        max,
        disarmed_only: false,
        unit: "",
        doc,
        convert: oxi_params::Convert::Same,
    }
}

/// `doc` names the element; the packing is the same for all (module docs).
const fn element(name: &'static str, col: u8, row: u8, doc: &'static str) -> ParamDef {
    ParamDef {
        name,
        default: ParamValue::I32(pack(true, col, row)),
        min: 0.0,
        max: (SHOWN | (15 << 5) | 29) as f32,
        disarmed_only: false,
        unit: "",
        doc,
        convert: oxi_params::Convert::Same,
    }
}

/// The definitions. The default layout keeps everything in rows 1..12,
/// so it is the same picture on NTSC and PAL.
pub static DEFS: [ParamDef; COUNT] = [
    setting(
        "OSD_VIDEO",
        2.0,
        "Video standard: 0 the camera's (PAL without a camera), 1 PAL, 2 NTSC",
    ),
    setting(
        "OSD_FONT",
        1.0,
        "Glyphs: 0 ASCII only (any font), 1 also the Betaflight font's horizon and crosshair",
    ),
    element("OSD_NAME_POS", 11, 1, "Craft name"),
    element("OSD_BATV_POS", 1, 1, "Pack voltage"),
    element("OSD_CELLV_POS", 1, 2, "Cell voltage"),
    element("OSD_MODE_POS", 1, 10, "Flight mode"),
    element("OSD_ARM_POS", 1, 11, "Armed state"),
    element("OSD_WARN_POS", 1, 12, "Warnings line"),
    element("OSD_TIME_POS", 24, 1, "Flight time"),
    element("OSD_ALT_POS", 22, 10, "Altitude"),
    element("OSD_VSPD_POS", 22, 11, "Vertical speed"),
    element("OSD_THR_POS", 1, 9, "Throttle"),
    element("OSD_LINK_POS", 22, 2, "RC link"),
    element("OSD_GPS_POS", 1, 3, "GNSS satellites and fix"),
    element("OSD_HDG_POS", 22, 3, "Heading"),
    element("OSD_AHI_POS", 14, 6, "Artificial horizon centre"),
    element("OSD_CROSS_POS", 14, 6, "Crosshair centre"),
];

/// The table at its defaults.
#[must_use]
pub fn defaults() -> Table {
    ParamSet::new(&DEFS)
}

/// Index of an element's entry.
#[must_use]
pub const fn index(e: Element) -> usize {
    FIRST_ELEMENT + e as usize
}

/// A change from the ground: the table's own checks plus the packing
/// rule for element values.
///
/// # Errors
/// See [`ParamError`]; a refused change leaves the table untouched.
pub fn set(t: &mut Table, id: &ParamId, value: ParamValue) -> Result<usize, ParamError> {
    let i = t.index_of(id).ok_or(ParamError::Unknown)?;
    if i >= FIRST_ELEMENT
        && let ParamValue::I32(v) = value
        && unpack(v).is_none()
    {
        return Err(ParamError::OutOfRange);
    }
    t.set(id, value, false)
}

/// Where an element is drawn: `(column, row)`, `None` when hidden.
#[must_use]
pub fn position(t: &Table, e: Element) -> Option<(u8, u8)> {
    match unpack(t.i32(index(e))) {
        Some((true, col, row)) => Some((col, row)),
        _ => None,
    }
}

/// `OSD_VIDEO`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Video {
    /// The camera's standard.
    Auto,
    /// Always PAL.
    Pal,
    /// Always NTSC.
    Ntsc,
}

/// `OSD_VIDEO` of the table.
#[must_use]
pub fn video(t: &Table) -> Video {
    match t.i32(VIDEO) {
        1 => Video::Pal,
        2 => Video::Ntsc,
        _ => Video::Auto,
    }
}

/// `OSD_FONT` of the table.
#[must_use]
pub fn font(t: &Table) -> crate::Font {
    if t.i32(FONT) == 1 {
        crate::Font::Betaflight
    } else {
        crate::Font::Ascii
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_fit_mavlink_and_are_unique() {
        for (i, d) in DEFS.iter().enumerate() {
            assert!(
                d.name.len() <= 16 && d.name.starts_with("OSD_"),
                "{}",
                d.name
            );
            assert!(DEFS[..i].iter().all(|o| o.name != d.name), "{}", d.name);
        }
    }

    #[test]
    fn element_entries_follow_the_element_order() {
        for (k, e) in ELEMENTS.iter().enumerate() {
            assert_eq!(index(*e), FIRST_ELEMENT + k);
            assert!(DEFS[index(*e)].name.ends_with("_POS"));
        }
    }

    #[test]
    fn packing_round_trips_and_rejects_off_screen_values() {
        assert_eq!(pack(true, 29, 15), 1024 + 15 * 32 + 29);
        assert_eq!(unpack(pack(true, 29, 15)), Some((true, 29, 15)));
        assert_eq!(unpack(pack(false, 3, 4)), Some((false, 3, 4)));
        assert_eq!(unpack(30), None);
        assert_eq!(unpack(16 << 5), None);
        assert_eq!(unpack(2048), None);
        assert_eq!(unpack(-1), None);
    }

    #[test]
    fn every_default_is_a_valid_shown_element_inside_ntsc() {
        let t = defaults();
        for e in ELEMENTS {
            let (col, row) = position(&t, e).unwrap();
            assert!(col <= MAX_COL && row <= 12, "{e:?}");
        }
        assert_eq!(video(&t), Video::Auto);
        assert_eq!(font(&t), crate::Font::Ascii);
    }

    #[test]
    fn a_change_is_checked_and_a_refused_one_changes_nothing() {
        let mut t = defaults();
        let id = ParamId::from_name("OSD_ALT_POS");
        assert_eq!(
            set(&mut t, &id, ParamValue::I32(pack(true, 5, 14))),
            Ok(index(Element::Altitude))
        );
        assert_eq!(position(&t, Element::Altitude), Some((5, 14)));
        assert_eq!(
            set(&mut t, &id, ParamValue::I32(31)),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(position(&t, Element::Altitude), Some((5, 14)));
        assert_eq!(
            set(&mut t, &id, ParamValue::F32(1.0)),
            Err(ParamError::TypeMismatch)
        );
        assert_eq!(
            set(&mut t, &ParamId::from_name("OSD_VIDEO"), ParamValue::I32(3)),
            Err(ParamError::OutOfRange)
        );
        set(&mut t, &id, ParamValue::I32(pack(false, 5, 14))).unwrap();
        assert_eq!(position(&t, Element::Altitude), None);
    }

    #[test]
    fn the_table_survives_its_storage_format() {
        let mut t = defaults();
        set(&mut t, &ParamId::from_name("OSD_VIDEO"), ParamValue::I32(2)).unwrap();
        let mut b = [0u8; 512];
        let n = t.encode(&mut b);
        assert!(n > 0 && n <= 512, "{n}");
        let mut back = defaults();
        assert_eq!(back.load(&b[..n]), Ok((COUNT, 0)));
        assert_eq!(video(&back), Video::Ntsc);
    }
}
