// SPDX-License-Identifier: GPL-3.0-or-later
//! Analog OSD character-overlay chips (ADR-0027).
//!
//! The chip mixes a grid of characters from its own font memory into the
//! camera's composite video: 30 columns by 16 rows (PAL) or 13 rows (NTSC).
//! A driver here only writes characters and reads the video status; what
//! is drawn where is `oxi-osd`'s job, and the firmware's OSD task joins
//! the two outside the control interrupt.
//!
//! | Chip | Module |
//! |---|---|
//! | MAX7456, AT7456E | [`max7456`] |
//!
//! The font is the chip's own non-volatile memory, never written here: the
//! glyph codes the layout relies on are listed in `oxi-osd`'s glyph table.

pub mod max7456;

/// Characters per row on every standard.
pub const COLUMNS: usize = 30;
/// Rows on PAL; the screen buffers are this large.
pub const ROWS_PAL: usize = 16;
/// Rows on NTSC.
pub const ROWS_NTSC: usize = 13;
/// Cells of a PAL screen (the largest).
pub const CELLS: usize = COLUMNS * ROWS_PAL;

/// Video standard the chip generates.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Standard {
    /// 625 lines, 16 character rows.
    Pal,
    /// 525 lines, 13 character rows.
    Ntsc,
}

impl Standard {
    /// Character rows on this standard.
    #[must_use]
    pub const fn rows(self) -> usize {
        match self {
            Self::Pal => ROWS_PAL,
            Self::Ntsc => ROWS_NTSC,
        }
    }

    /// Cells on this standard.
    #[must_use]
    pub const fn cells(self) -> usize {
        COLUMNS * self.rows()
    }
}
