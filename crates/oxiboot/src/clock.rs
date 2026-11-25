// SPDX-License-Identifier: BSD-3-Clause
//! Clocks for USB (ADR-0042 part 3): on the F4 the 48 MHz USB clock needs
//! the crystal (HSE), whose frequency the board image gives; without an
//! image OxiBoot measures it against the internal oscillator (HSI).
//!
//! The measurement (in `f4`): the timer counts the HSI-derived clock while
//! its capture input sees the crystal divided by a prescaler; the count
//! over a number of input periods gives the crystal's frequency to the
//! HSI's accuracy (1 % at room temperature, from general knowledge: the
//! datasheet was not opened), which is enough to tell the whole-MHz
//! crystals apart.

/// The crystals OxiBoot accepts, MHz (the F4's HSE range).
pub const HSE_RANGE_MHZ: core::ops::RangeInclusive<u32> = 4..=26;

/// The crystal in whole MHz from a capture: `ticks` of a reference clock
/// at `ref_hz` spanned `periods` periods of the crystal divided by
/// `prescale`. `None`: no crystal (no periods, or a value outside
/// [`HSE_RANGE_MHZ`] or more than 2 % away from a whole MHz).
#[must_use]
pub fn hse_mhz(ref_hz: u32, ticks: u32, periods: u32, prescale: u32) -> Option<u8> {
    if ticks == 0 || periods == 0 || prescale == 0 {
        return None;
    }
    // In kHz, so the product stays in 32 bits (16 MHz x 248 x 64 fits) and
    // no 64-bit division is linked in.
    let khz = (ref_hz / 1000)
        .checked_mul(prescale)?
        .checked_mul(periods)?
        / ticks;
    let mhz = (khz + 500) / 1000;
    let err = khz.abs_diff(mhz * 1000);
    if !HSE_RANGE_MHZ.contains(&mhz) || err.checked_mul(50)? > khz {
        return None;
    }
    u8::try_from(mhz).ok()
}

/// A main PLL setting: input divided by `prediv`, times `mul`, divided by
/// `divp` for the system clock and by `divq` for USB.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Pll {
    /// Input divider (PLLM).
    pub prediv: u8,
    /// Multiplier (PLLN).
    pub mul: u16,
    /// System clock divider (PLLP).
    pub divp: u8,
    /// USB clock divider (PLLQ).
    pub divq: u8,
}

impl Pll {
    /// The system clock, Hz, from an input of `src_mhz`.
    #[must_use]
    pub fn sys_hz(&self, src_mhz: u32) -> u32 {
        src_mhz * 1_000_000 / u32::from(self.prediv) * u32::from(self.mul) / u32::from(self.divp)
    }

    /// The USB clock, Hz, from an input of `src_mhz`.
    #[must_use]
    pub fn usb_hz(&self, src_mhz: u32) -> u32 {
        src_mhz * 1_000_000 / u32::from(self.prediv) * u32::from(self.mul) / u32::from(self.divq)
    }
}

/// The PLL for a whole-MHz input: a 336 MHz VCO (from a 2 MHz input when
/// the input is even, else 1 MHz), 168 MHz system clock, 48 MHz USB.
#[must_use]
pub fn pll_for(src_mhz: u32) -> Option<Pll> {
    if !HSE_RANGE_MHZ.contains(&src_mhz) && src_mhz != 16 {
        return None;
    }
    let vco_in = if src_mhz.is_multiple_of(2) { 2 } else { 1 };
    Some(Pll {
        prediv: u8::try_from(src_mhz / vco_in).ok()?,
        mul: u16::try_from(336 / vco_in).ok()?,
        divp: 2,
        divq: 7,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the capture gives for a crystal of `hse_hz` (ideal clocks).
    fn ticks(ref_hz: u64, hse_hz: u64, periods: u64, prescale: u64) -> u32 {
        u32::try_from(ref_hz * prescale * periods / hse_hz).unwrap()
    }

    #[test]
    fn common_crystals_are_told_apart_with_a_one_percent_reference() {
        for mhz in [4u64, 8, 12, 16, 20, 24, 25, 26] {
            for ref_hz in [15_840_000u64, 16_000_000, 16_160_000] {
                // The timer believes its clock is 16 MHz; it is off by 1 %.
                let t = ticks(ref_hz, mhz * 1_000_000, 64, 31);
                assert_eq!(
                    hse_mhz(16_000_000, t, 64, 31),
                    Some(mhz as u8),
                    "{mhz} MHz at {ref_hz}"
                );
            }
        }
    }

    #[test]
    fn no_crystal_or_a_wild_value_is_none() {
        assert_eq!(hse_mhz(16_000_000, 0, 64, 31), None);
        assert_eq!(hse_mhz(16_000_000, 1000, 0, 31), None);
        // 40 MHz: outside the range.
        assert_eq!(
            hse_mhz(16_000_000, ticks(16_000_000, 40_000_000, 64, 31), 64, 31),
            None
        );
        // 8.5 MHz: not a whole MHz.
        assert_eq!(
            hse_mhz(16_000_000, ticks(16_000_000, 8_500_000, 64, 31), 64, 31),
            None
        );
    }

    #[test]
    fn every_crystal_gives_48_mhz_usb_and_168_mhz_core() {
        for mhz in HSE_RANGE_MHZ.chain([16]) {
            let p = pll_for(mhz).unwrap();
            assert_eq!(p.usb_hz(mhz), 48_000_000, "{mhz}");
            assert_eq!(p.sys_hz(mhz), 168_000_000, "{mhz}");
            let vco_in = mhz * 1_000_000 / u32::from(p.prediv);
            assert!((1_000_000..=2_000_000).contains(&vco_in));
            assert!((2..=63).contains(&p.prediv));
        }
        assert_eq!(pll_for(3), None);
        assert_eq!(pll_for(27), None);
    }
}
