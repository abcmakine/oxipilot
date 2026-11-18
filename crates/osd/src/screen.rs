// SPDX-License-Identifier: GPL-3.0-or-later
//! A character screen and the glyphs drawn on it.
//!
//! **Glyphs.** The chip draws each code from its own font memory, which
//! this firmware never writes. Text uses only codes that the common OSD
//! fonts (Betaflight's, INAV's, the chip's usual factory load from a
//! flight-controller vendor) map to the ASCII character itself:
//! `A`-`Z`, `0`-`9`, space, `.`, `:`, `-`, `+`, `/`. Lower case is drawn
//! in capitals; any other character is drawn as a space. The symbols below
//! come from the Betaflight font and are used only with `OSD_FONT` 1:
//!
//! | Codes | Betaflight glyph | Used by |
//! |---|---|---|
//! | `0x80`..`0x88` | horizon bar, nine heights in one cell (`0x80` top) | artificial horizon |
//! | `0x72`, `0x73`, `0x74` | crosshair left, centre, right | crosshair |
//!
//! With `OSD_FONT` 0 (the default) the horizon is drawn with `-` and the
//! crosshair as `-+-`: coarser, but right on any font.

/// Characters per row.
pub const COLUMNS: usize = 30;
/// Rows of the largest standard (PAL).
pub const ROWS_MAX: usize = 16;
/// Cells of the buffer.
pub const CELLS: usize = COLUMNS * ROWS_MAX;
/// The blank glyph.
pub const BLANK: u8 = b' ';

/// Which glyphs beyond plain ASCII may be used (`OSD_FONT`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Font {
    /// ASCII only: right on every font.
    Ascii,
    /// ASCII plus the Betaflight font's horizon and crosshair symbols.
    Betaflight,
}

/// Betaflight font: top line of the nine horizon-bar heights.
pub const SYM_AH_BAR9_0: u8 = 0x80;
/// Betaflight font: crosshair left, centre, right.
pub const SYM_CROSSHAIR: [u8; 3] = [0x72, 0x73, 0x74];

/// The glyph code of an ASCII character (see the module docs).
#[must_use]
pub const fn glyph(c: u8) -> u8 {
    match c {
        b'A'..=b'Z' | b'0'..=b'9' | b' ' | b'.' | b':' | b'-' | b'+' | b'/' => c,
        b'a'..=b'z' => c - 32,
        _ => BLANK,
    }
}

/// A character grid: `rows` rows of [`COLUMNS`] cells, row by row.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Screen {
    /// Glyph codes; only the first `rows * COLUMNS` are on screen.
    pub cells: [u8; CELLS],
    rows: usize,
}

impl Screen {
    /// A blank screen of `rows` rows (at most [`ROWS_MAX`], at least 1).
    #[must_use]
    pub const fn new(rows: usize) -> Self {
        Self {
            cells: [BLANK; CELLS],
            rows: if rows == 0 {
                1
            } else if rows > ROWS_MAX {
                ROWS_MAX
            } else {
                rows
            },
        }
    }

    /// Rows on screen.
    #[must_use]
    pub const fn rows(&self) -> usize {
        self.rows
    }

    /// The cells on screen.
    #[must_use]
    pub fn visible(&self) -> &[u8] {
        &self.cells[..self.rows * COLUMNS]
    }

    /// Everything blank.
    pub fn clear(&mut self) {
        self.cells = [BLANK; CELLS];
    }

    /// One raw glyph code; outside the screen it is dropped.
    pub fn put(&mut self, col: i32, row: i32, code: u8) {
        let (Ok(c), Ok(r)) = (usize::try_from(col), usize::try_from(row)) else {
            return;
        };
        if c < COLUMNS && r < self.rows {
            self.cells[r * COLUMNS + c] = code;
        }
    }

    /// ASCII text from `col` on (mapped with [`glyph`]), cut at the right
    /// edge.
    pub fn text(&mut self, col: i32, row: i32, s: &[u8]) {
        let mut c = col;
        for &b in s {
            self.put(c, row, glyph(b));
            c += 1;
        }
    }

    /// The code at a cell (`None` outside).
    #[must_use]
    pub fn at(&self, col: usize, row: usize) -> Option<u8> {
        (col < COLUMNS && row < self.rows).then(|| self.cells[row * COLUMNS + col])
    }
}

/// A short text being built (one element), without `core::fmt`'s float
/// code.
pub struct Line {
    b: [u8; COLUMNS],
    n: usize,
}

impl Line {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            b: [BLANK; COLUMNS],
            n: 0,
        }
    }

    /// The text so far.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.b[..self.n]
    }

    /// Appends bytes (dropped past [`COLUMNS`]).
    pub fn push(&mut self, s: &[u8]) -> &mut Self {
        for &c in s {
            if self.n < COLUMNS {
                self.b[self.n] = c;
                self.n += 1;
            }
        }
        self
    }

    /// Appends `v` in decimal with at least `digits` digits (zero-padded).
    pub fn uint(&mut self, v: u32, digits: usize) -> &mut Self {
        let mut d = [b'0'; 10];
        let mut x = v;
        let mut k = 0;
        while k < 10 {
            #[allow(clippy::cast_possible_truncation, reason = "a digit")]
            {
                d[9 - k] = b'0' + (x % 10) as u8;
            }
            x /= 10;
            k += 1;
            if x == 0 && k >= digits {
                break;
            }
        }
        self.push(&d[10 - k..])
    }

    /// Appends `v` padded on the left with spaces to `width` characters.
    pub fn uint_width(&mut self, v: u32, width: usize) -> &mut Self {
        let mut tmp = Self::new();
        tmp.uint(v, 1);
        let mut k = tmp.n;
        while k < width {
            self.push(b" ");
            k += 1;
        }
        self.push(tmp.as_bytes())
    }

    /// Appends `v` with `decimals` decimals (0..=2), rounded; `-` before a
    /// negative value. A value that is not finite appends nothing and
    /// returns false.
    pub fn fixed(&mut self, v: f32, decimals: u32) -> bool {
        if !v.is_finite() {
            return false;
        }
        let scale = match decimals {
            0 => 1.0,
            1 => 10.0,
            _ => 100.0,
        };
        let neg = v < 0.0;
        // Saturating float-to-int cast; values on an OSD are small.
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "rounded magnitude, saturating"
        )]
        let m = ((if neg { -v } else { v }) * scale + 0.5) as u32;
        if neg && m != 0 {
            self.push(b"-");
        }
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "1, 10, 100"
        )]
        let s = scale as u32;
        self.uint(m / s, 1);
        if decimals > 0 {
            self.push(b".");
            self.uint(m % s, decimals as usize);
        }
        true
    }
}

impl Default for Line {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_is_capitals_and_unknown_characters_are_blank() {
        let mut s = Screen::new(16);
        s.text(0, 0, b"ok (x)%");
        assert_eq!(&s.cells[..7], b"OK  X  ");
    }

    #[test]
    fn text_past_the_edge_is_cut_not_wrapped() {
        let mut s = Screen::new(13);
        s.text(27, 0, b"ABCDE");
        assert_eq!(&s.cells[27..30], b"ABC");
        assert_eq!(s.at(0, 1), Some(BLANK));
        s.put(0, 13, b'X');
        assert!(s.cells.iter().all(|&c| c != b'X'));
        s.put(-1, 0, b'X');
        assert!(s.cells.iter().all(|&c| c != b'X'));
    }

    #[test]
    fn numbers_are_formatted_without_float_formatting() {
        let mut l = Line::new();
        assert!(l.fixed(16.44, 1));
        assert_eq!(l.as_bytes(), b"16.4");
        let mut l = Line::new();
        l.fixed(-0.04, 1);
        assert_eq!(l.as_bytes(), b"0.0");
        let mut l = Line::new();
        l.fixed(-1.25, 2);
        assert_eq!(l.as_bytes(), b"-1.25");
        let mut l = Line::new();
        l.fixed(4.1, 2);
        assert_eq!(l.as_bytes(), b"4.10");
        let mut l = Line::new();
        assert!(!l.fixed(f32::NAN, 1));
        let mut l = Line::new();
        l.uint(5, 2).push(b":").uint(7, 2);
        assert_eq!(l.as_bytes(), b"05:07");
        let mut l = Line::new();
        l.uint_width(7, 3);
        assert_eq!(l.as_bytes(), b"  7");
    }

    #[test]
    fn a_screen_is_never_larger_than_pal() {
        assert_eq!(Screen::new(40).rows(), ROWS_MAX);
        assert_eq!(Screen::new(0).rows(), 1);
        assert_eq!(Screen::new(13).visible().len(), 390);
    }
}
