// SPDX-License-Identifier: GPL-3.0-or-later
//! Video transmitter control: SmartAudio (1, 2, 2.1) and IRC Tramp.
//!
//! Both protocols answer three questions: which frequency, which power,
//! pit mode or not. What differs per transmitter - the power levels it
//! has and how a level is named on the wire - is gathered in [`Levels`],
//! so the firmware picks a level the same way for every transmitter.

pub mod smartaudio;
pub mod tramp;

/// The standard 5.8 GHz table, MHz: bands A, B, E, F (Fatshark), R
/// (Raceband), eight channels each. Public frequencies; the band order is
/// the one SmartAudio's "set channel" index uses.
pub const BANDS_MHZ: [[u16; 8]; 5] = [
    [5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725],
    [5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866],
    [5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945],
    [5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880],
    [5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917],
];

/// Band letters of [`BANDS_MHZ`].
pub const BAND_LETTERS: [u8; 5] = [b'A', b'B', b'E', b'F', b'R'];

/// The frequency of `band` (1 = A .. 5 = R) and `channel` (1..=8), as the
/// parameters give them.
#[must_use]
pub fn table_mhz(band: i32, channel: i32) -> Option<u16> {
    let b = usize::try_from(band - 1).ok()?;
    let c = usize::try_from(channel - 1).ok()?;
    BANDS_MHZ.get(b)?.get(c).copied()
}

/// The first table entry with this frequency: `(band, channel)`, 0-based.
#[must_use]
pub fn table_entry(mhz: u16) -> Option<(u8, u8)> {
    for (b, band) in BANDS_MHZ.iter().enumerate() {
        if let Some(c) = band.iter().position(|f| *f == mhz) {
            return Some((u8::try_from(b).ok()?, u8::try_from(c).ok()?));
        }
    }
    None
}

/// The power levels a transmitter offers, lowest first: what each is in
/// mW (for the user) and the value that selects it on the wire.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Levels {
    /// Power of each level, mW.
    pub mw: [u16; 8],
    /// Wire value of each level (protocol-specific).
    pub raw: [u16; 8],
    /// Number of valid levels.
    pub n: u8,
}

impl Levels {
    /// From `(mW, wire value)` pairs.
    #[must_use]
    pub fn from_pairs(pairs: &[(u16, u16)]) -> Self {
        let mut l = Self::default();
        for (i, (mw, raw)) in pairs.iter().take(8).enumerate() {
            l.mw[i] = *mw;
            l.raw[i] = *raw;
            l.n = u8::try_from(i + 1).unwrap_or(8);
        }
        l
    }

    /// The level to use: `level` when it names one (1-based, `VTX_LEVEL`;
    /// beyond the last is the last), else the highest level of at most
    /// `mw` (`VTX_POWER`), else the lowest. `None` without levels.
    #[must_use]
    pub fn pick(&self, level: i32, mw: u16) -> Option<usize> {
        let n = usize::from(self.n).min(8);
        if n == 0 {
            return None;
        }
        if let Ok(l) = usize::try_from(level - 1) {
            return Some(l.min(n - 1));
        }
        Some(self.mw[..n].iter().rposition(|p| *p <= mw).unwrap_or(0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_gives_frequencies_and_finds_them_again() {
        assert_eq!(table_mhz(1, 1), Some(5865));
        assert_eq!(table_mhz(5, 8), Some(5917));
        assert_eq!(table_mhz(0, 1), None);
        assert_eq!(table_mhz(6, 1), None);
        assert_eq!(table_mhz(1, 9), None);
        assert_eq!(table_entry(5917), Some((4, 7)));
        // 5880 is in F and R: the first band wins.
        assert_eq!(table_entry(5880), Some((3, 7)));
        assert_eq!(table_entry(5000), None);
    }

    #[test]
    fn a_level_is_picked_by_number_or_by_power_rounded_down() {
        let l = Levels::from_pairs(&[(25, 0), (200, 1), (500, 2), (800, 3)]);
        assert_eq!(l.pick(0, 25), Some(0));
        assert_eq!(l.pick(0, 400), Some(1), "400 mW rounds down to 200");
        assert_eq!(l.pick(0, 5000), Some(3));
        assert_eq!(l.pick(0, 10), Some(0), "below the lowest: the lowest");
        assert_eq!(l.pick(3, 25), Some(2), "an explicit level wins");
        assert_eq!(l.pick(9, 25), Some(3), "beyond the last: the last");
        assert_eq!(Levels::default().pick(1, 25), None);
    }
}
