// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog OSD, the part that is not the chip (ADR-0027).
//!
//! - [`settings`]: the OSD settings table. It is **not** in the core's
//!   parameter table: it lives on the platform side, in its own flash
//!   record, and the ground station reads and changes it with the standard
//!   MAVLink parameter protocol addressed to component
//!   [`settings::COMPONENT_ID`] (157, `MAV_COMP_ID_OSD`). One packed value
//!   per element: enabled bit, column, row ([`settings::pack`]).
//! - [`screen`]: a character grid (30 columns, 13 or 16 rows) and the
//!   glyph rules: plain ASCII capitals, digits and a few punctuation marks,
//!   which every common OSD font maps to themselves; the few symbols of the
//!   Betaflight font only when `OSD_FONT` asks for them ([`screen::Font`]).
//! - [`render`]: draws a [`render::Snapshot`] of published flight data
//!   into a screen with the layout of the settings.
//!
//! Nothing here touches hardware or time: the firmware's OSD task fills
//! the snapshot from the topics the control loop and the I/O tasks already
//! publish, renders, and hands the screen to the chip driver
//! (`oxi_drivers::osd`), which writes only the cells that changed.
#![cfg_attr(not(test), no_std)]
#![forbid(clippy::mem_forget)]

pub mod render;
pub mod screen;
pub mod settings;

pub use render::{Attitude, Fix, Gnss, Link, Snapshot, render};
pub use screen::{COLUMNS, Font, ROWS_MAX, Screen};
