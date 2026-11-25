// SPDX-License-Identifier: BSD-3-Clause
//! The request word between the firmware and OxiBoot (ADR-0042 part 3).
//!
//! One 32-bit word that survives a reset (on the STM32F4: RTC backup
//! register 0, which keeps its value across a system reset and loses it
//! when the backup domain loses power). The firmware writes it and resets;
//! OxiBoot reads it once at start and replaces or clears it. PX4's
//! behaviour, with values of our own (`0xB007_xxxx`, the same pattern).
//!
//! | Word | Written by | Means |
//! |---|---|---|
//! | [`STAY`] | firmware | stay in OxiBoot, USB on, no timeout (reboot to bootloader) |
//! | [`BOOT`] | firmware, OxiBoot after a download | start the firmware at once, no USB wait |
//! | [`OFF`] | firmware | start nothing and stay quiet until the next power cycle or reset (shutdown) |
//! | [`TRIAL_BASE`] + n | OxiBoot before the jump | the firmware was started n times without confirming |
//! | `0` | firmware after a healthy start | confirmed: nothing pending |
//!
//! Any other value (a fresh backup domain holds 0, garbage after a
//! brown-out) reads as "nothing asked".

/// Stay in OxiBoot with no timeout.
pub const STAY: u32 = 0xB007_B007;
/// Start the firmware at once.
pub const BOOT: u32 = 0xB007_0002;
/// Start nothing (the vehicle was told to shut down).
pub const OFF: u32 = 0xB007_0FF0;
/// The trial mark: `TRIAL_BASE + n`, `n` in `1..=TRIAL_MAX`.
pub const TRIAL_BASE: u32 = 0xB007_7A00;
/// Unconfirmed starts after which OxiBoot stays on USB instead.
pub const TRIAL_MAX: u8 = 3;

/// A decoded request word.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Request {
    /// Nothing asked (0, or a value that is none of ours).
    None,
    /// [`STAY`].
    Stay,
    /// [`BOOT`].
    Boot,
    /// [`OFF`].
    Off,
    /// [`TRIAL_BASE`] + n: started n times without a confirm.
    Trial(u8),
}

impl Request {
    /// Reads a word.
    #[must_use]
    pub fn decode(w: u32) -> Self {
        match w {
            STAY => Self::Stay,
            BOOT => Self::Boot,
            OFF => Self::Off,
            _ if w > TRIAL_BASE && w <= TRIAL_BASE + u32::from(TRIAL_MAX) => {
                Self::Trial(u8::try_from(w - TRIAL_BASE).unwrap_or(TRIAL_MAX))
            }
            _ => Self::None,
        }
    }

    /// The word for a trial mark of `n` starts (clamped to `1..=TRIAL_MAX`).
    #[must_use]
    pub fn trial_word(n: u8) -> u32 {
        TRIAL_BASE + u32::from(n.clamp(1, TRIAL_MAX))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_word_reads_back_and_garbage_asks_nothing() {
        assert_eq!(Request::decode(STAY), Request::Stay);
        assert_eq!(Request::decode(BOOT), Request::Boot);
        assert_eq!(Request::decode(OFF), Request::Off);
        assert_eq!(Request::decode(0), Request::None);
        assert_eq!(Request::decode(0xFFFF_FFFF), Request::None);
        assert_eq!(Request::decode(TRIAL_BASE), Request::None);
        assert_eq!(
            Request::decode(TRIAL_BASE + u32::from(TRIAL_MAX) + 1),
            Request::None
        );
        for n in 1..=TRIAL_MAX {
            assert_eq!(Request::decode(Request::trial_word(n)), Request::Trial(n));
        }
        assert_eq!(Request::trial_word(0), TRIAL_BASE + 1);
        assert_eq!(Request::trial_word(200), TRIAL_BASE + u32::from(TRIAL_MAX));
    }
}
