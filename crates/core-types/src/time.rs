// SPDX-License-Identifier: BSD-3-Clause
//! Monotonic time types.
//!
//! By ADR-0003 this module **deliberately** does not offer a `now()` function.
//! Time always enters the core as an argument; the platform layer knows who produces it.
//! This way the same code runs in real time, in accelerated SITL and
//! in log replay without distinction.

use core::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Monotonic duration elapsed since a reference point (typically boot),
/// at microsecond resolution.
///
/// `u64` microseconds covers ~584,000 years; overflow is not possible during a flight.
/// It is **not** wall-clock time (UTC): UTC is carried separately only for telemetry and Remote ID,
/// because wall-clock time can jump on GNSS loss and the control
/// loop must never be tied to a time that jumps.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct Timestamp {
    micros: u64,
}

impl Timestamp {
    /// The reference point itself.
    pub const ZERO: Self = Self { micros: 0 };

    /// Builds from microseconds.
    #[must_use]
    pub const fn from_micros(micros: u64) -> Self {
        Self { micros }
    }

    /// Builds from milliseconds.
    #[must_use]
    pub const fn from_millis(millis: u64) -> Self {
        Self {
            micros: millis.saturating_mul(1_000),
        }
    }

    /// Raw value in microseconds.
    #[must_use]
    pub const fn as_micros(self) -> u64 {
        self.micros
    }

    /// Rounds down to milliseconds.
    #[must_use]
    pub const fn as_millis(self) -> u64 {
        self.micros / 1_000
    }

    /// `f32` in seconds.
    ///
    /// Warning: in long runs `f32` mantissa resolution is lost (after 2^24 µs ≈ 17 s
    /// microsecond precision goes away). For differences always use
    /// [`Timestamp::duration_since`]; subtracting two `as_secs_f32()`
    /// results **must not be done**.
    #[must_use]
    pub fn as_secs_f32(self) -> f32 {
        // Start with integer division + remainder: a direct `as f32` conversion loses
        // needless precision at large values.
        let secs = (self.micros / 1_000_000) as f32;
        let rem = (self.micros % 1_000_000) as f32;
        secs + rem * 1e-6
    }

    /// Difference between `self` and `earlier`. Negative if `earlier` is larger;
    /// sensor timestamps arriving out of order is a real situation and
    /// is not silently clipped to zero. Total: a difference beyond the
    /// `i64` range saturates (only a corrupt stamp can be that far away).
    #[must_use]
    #[allow(
        clippy::cast_possible_wrap,
        reason = "the magnitude is at most i64::MAX when cast"
    )]
    pub const fn duration_since(self, earlier: Self) -> Duration {
        const MAX: u64 = u64::MAX >> 1; // i64::MAX
        let micros = if self.micros >= earlier.micros {
            let d = self.micros - earlier.micros;
            if d > MAX { i64::MAX } else { d as i64 }
        } else {
            let d = earlier.micros - self.micros;
            if d > MAX { i64::MIN } else { -(d as i64) }
        };
        Duration { micros }
    }

    /// Adds a duration; saturates at zero and at the largest time.
    #[must_use]
    #[allow(clippy::cast_sign_loss, reason = "d.micros is not negative there")]
    pub const fn saturating_add(self, d: Duration) -> Self {
        Self {
            micros: if d.micros >= 0 {
                self.micros.saturating_add(d.micros as u64)
            } else {
                self.micros.saturating_sub(d.micros.unsigned_abs())
            },
        }
    }

    /// Adds a duration; `None` below zero or past the largest time.
    #[must_use]
    #[allow(clippy::cast_sign_loss, reason = "d.micros is not negative there")]
    pub const fn checked_add(self, d: Duration) -> Option<Self> {
        let sum = if d.micros >= 0 {
            self.micros.checked_add(d.micros as u64)
        } else {
            self.micros.checked_sub(d.micros.unsigned_abs())
        };
        match sum {
            Some(micros) => Some(Self { micros }),
            None => None,
        }
    }
}

/// Signed duration, at microsecond resolution.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "plain", derive(oxi_plain::Plain))]
pub struct Duration {
    micros: i64,
}

impl Duration {
    /// Zero duration.
    pub const ZERO: Self = Self { micros: 0 };

    /// Builds from microseconds.
    #[must_use]
    pub const fn from_micros(micros: i64) -> Self {
        Self { micros }
    }

    /// Builds from milliseconds.
    #[must_use]
    pub const fn from_millis(millis: i64) -> Self {
        Self {
            micros: millis.saturating_mul(1_000),
        }
    }

    /// Builds from seconds.
    ///
    /// In Rust the float-to-integer `as` conversion is saturating: an out-of-range
    /// or NaN input produces no undefined behaviour, it goes to the limit or to zero.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "the `as` conversion is saturating"
    )]
    pub fn from_secs_f32(secs: f32) -> Self {
        Self {
            micros: (secs * 1e6) as i64,
        }
    }

    /// Builds a period from a frequency. Returns [`Duration::ZERO`] if `hz <= 0`.
    ///
    /// This is the preferred way to define the control loop period:
    /// a call like `Duration::from_hz(1000.0)` makes fewer mistakes than a hand-written
    /// `1000` µs constant.
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "the `as` conversion is saturating"
    )]
    pub fn from_hz(hz: f32) -> Self {
        if hz <= 0.0 {
            return Self::ZERO;
        }
        Self {
            micros: (1e6 / hz) as i64,
        }
    }

    /// Raw value in microseconds.
    #[must_use]
    pub const fn as_micros(self) -> i64 {
        self.micros
    }

    /// `f32` in seconds. Used as the control step `dt` value.
    #[must_use]
    pub fn as_secs_f32(self) -> f32 {
        let secs = (self.micros / 1_000_000) as f32;
        let rem = (self.micros % 1_000_000) as f32;
        secs + rem * 1e-6
    }

    /// Whether it is negative.
    #[must_use]
    pub const fn is_negative(self) -> bool {
        self.micros < 0
    }

    /// Absolute value.
    #[must_use]
    pub const fn abs(self) -> Self {
        Self {
            micros: self.micros.saturating_abs(),
        }
    }
}

impl Add for Duration {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            micros: self.micros.saturating_add(rhs.micros),
        }
    }
}

impl Sub for Duration {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self {
            micros: self.micros.saturating_sub(rhs.micros),
        }
    }
}

impl Neg for Duration {
    type Output = Self;
    fn neg(self) -> Self {
        Self {
            micros: self.micros.saturating_neg(),
        }
    }
}

impl Mul<u32> for Duration {
    type Output = Self;
    fn mul(self, rhs: u32) -> Self {
        Self {
            micros: self.micros.saturating_mul(i64::from(rhs)),
        }
    }
}

impl Div<u32> for Duration {
    type Output = Self;
    /// Returns [`Duration::ZERO`] if `rhs == 0`: there are no panics in core code.
    fn div(self, rhs: u32) -> Self {
        if rhs == 0 {
            return Self::ZERO;
        }
        Self {
            micros: self.micros / i64::from(rhs),
        }
    }
}

impl AddAssign for Duration {
    fn add_assign(&mut self, rhs: Self) {
        *self = *self + rhs;
    }
}

impl SubAssign for Duration {
    fn sub_assign(&mut self, rhs: Self) {
        *self = *self - rhs;
    }
}

impl Add<Duration> for Timestamp {
    type Output = Self;
    fn add(self, rhs: Duration) -> Self {
        self.saturating_add(rhs)
    }
}

impl Sub for Timestamp {
    type Output = Duration;
    fn sub(self, rhs: Self) -> Duration {
        self.duration_since(rhs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn difference_can_be_negative() {
        let early = Timestamp::from_micros(100);
        let late = Timestamp::from_micros(400);
        assert_eq!(late.duration_since(early).as_micros(), 300);
        // Out-of-order sensor sample: the difference must stay negative, not be clipped to zero.
        assert_eq!(early.duration_since(late).as_micros(), -300);
        assert!(early.duration_since(late).is_negative());
    }

    #[test]
    fn a_difference_beyond_the_signed_range_saturates_instead_of_overflowing() {
        let far = Timestamp::from_micros(u64::MAX);
        let near = Timestamp::ZERO;
        assert_eq!(far.duration_since(near).as_micros(), i64::MAX);
        assert_eq!(near.duration_since(far).as_micros(), i64::MIN);
        // At the edge of the range the difference is still exact.
        let edge = Timestamp::from_micros(u64::MAX >> 1);
        assert_eq!(edge.duration_since(near).as_micros(), i64::MAX);
        assert_eq!(near.duration_since(edge).as_micros(), -i64::MAX);
        assert_eq!((far - far).as_micros(), 0);
    }

    #[test]
    fn period_from_frequency() {
        assert_eq!(Duration::from_hz(1000.0).as_micros(), 1_000);
        assert_eq!(Duration::from_hz(400.0).as_micros(), 2_500);
        // An invalid frequency produces zero, not a panic.
        assert_eq!(Duration::from_hz(0.0), Duration::ZERO);
        assert_eq!(Duration::from_hz(-5.0), Duration::ZERO);
    }

    #[test]
    fn seconds_conversion_stays_precise_over_long_spans() {
        // 3 hours 25 minutes: a naive `micros as f32` eats the microseconds here.
        let t = Timestamp::from_micros(12_300_000_123);
        let s = t.as_secs_f32();
        assert!((s - 12_300.0).abs() < 0.01, "expected ~12300, got {s}");
    }

    #[test]
    fn division_by_zero_does_not_panic() {
        assert_eq!(Duration::from_millis(10) / 0, Duration::ZERO);
    }

    #[test]
    fn timestamp_does_not_go_negative() {
        let t = Timestamp::from_micros(100);
        assert_eq!(
            t.saturating_add(Duration::from_micros(-500)),
            Timestamp::ZERO
        );
        assert_eq!(t.checked_add(Duration::from_micros(-500)), None);
    }

    #[test]
    fn adding_to_a_time_past_the_signed_range_does_not_overflow() {
        let far = Timestamp::from_micros(u64::MAX - 10);
        let max = Duration::from_micros(i64::MAX);
        assert_eq!(far.saturating_add(max), Timestamp::from_micros(u64::MAX));
        assert_eq!(far.checked_add(max), None);
        // Still exact where it fits, both ways, from a time above i64::MAX.
        let d = Duration::from_micros(5);
        assert_eq!(far + d, Timestamp::from_micros(u64::MAX - 5));
        assert_eq!(
            far.checked_add(-d),
            Some(Timestamp::from_micros(u64::MAX - 15))
        );
        assert_eq!(
            Timestamp::ZERO.saturating_add(Duration::from_micros(i64::MIN)),
            Timestamp::ZERO
        );
    }
}
