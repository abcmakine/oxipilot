// SPDX-License-Identifier: BSD-3-Clause
//! Motor and servo outputs (PWM, OneShot125, DShot).
//!
//! # Raw value units
//!
//! [`PwmOut::write_raw`] takes the protocol's own unit:
//!
//! | Protocol | Range | Unit | Stop value |
//! |---|---|---|---|
//! | `Pwm` | 1000..=2000 | µs pulse width | 1000 |
//! | `OneShot125` | 1000..=2000 | 1/8 µs (125..=250 µs) | 1000 |
//! | `DShot*` | 48..=2047 | throttle step | 0 |
//!
//! Converting a normalized `[0, 1]` command to a raw value is a calculation
//! that does not depend on the protocol, and it is done in one place here as
//! [`OutputProtocol::normalized_to_raw`]; producing the pulse/bit sequence
//! (timer + DMA) is MCU-specific and is the job of the trait implementation.
//!
//! # DShot command range
//!
//! In DShot the values 1..=47 are not throttle but **ESC commands** (beep, 3D
//! mode, spin direction, save settings). Sending these values through the
//! throttle path could change the motor direction in flight. So `write_raw`
//! must reject this range ([`validate_raw`]); ESC commands will be sent
//! through a separate path that is used on the ground and while disarmed
//! (Phase 1).

use crate::error::{Error, ErrorKind};

/// Output protocol.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum OutputProtocol {
    /// Standard PWM at the given refresh frequency (servo 50 Hz, ESC up to
    /// 400 Hz).
    Pwm {
        /// Refresh frequency, Hz.
        freq_hz: u16,
    },
    /// OneShot125 (125..250 µs pulse).
    OneShot125,
    /// DShot150.
    DShot150,
    /// DShot300.
    DShot300,
    /// DShot600.
    DShot600,
}

impl OutputProtocol {
    /// Whether the protocol is digital (DShot).
    #[must_use]
    pub const fn is_digital(self) -> bool {
        matches!(self, Self::DShot150 | Self::DShot300 | Self::DShot600)
    }

    /// Throttle range (inclusive), in raw units.
    #[must_use]
    pub const fn throttle_range(self) -> (u16, u16) {
        if self.is_digital() {
            (48, 2047)
        } else {
            (1000, 2000)
        }
    }

    /// The value to send to stop the motor.
    #[must_use]
    pub const fn stop_value(self) -> u16 {
        if self.is_digital() { 0 } else { 1000 }
    }

    /// Converts a normalized command (`[0, 1]`) to a raw throttle value.
    ///
    /// An out-of-range value is clamped, and `NaN` is pulled to the lowest
    /// throttle. The result is always inside
    /// [`throttle_range`](Self::throttle_range): this function never lands in
    /// the DShot command range (1..=47) or on the stop value; stopping the
    /// motor is done with [`PwmOut::stop`].
    #[must_use]
    #[allow(
        clippy::cast_possible_truncation,
        reason = "the value is in the clamped range; a float-to-integer `as` conversion saturates"
    )]
    pub fn normalized_to_raw(self, v: f32) -> u16 {
        let (lo, hi) = self.throttle_range();
        let v = if v.is_nan() { 0.0 } else { v.clamp(0.0, 1.0) };
        let raw = f32::from(lo) + v * f32::from(hi - lo) + 0.5;
        (raw as u16).clamp(lo, hi)
    }
}

/// A motor/servo output group.
///
/// # Contract
///
/// - `write_raw` changes all channels in the group **in the same timer update
///   event**. Updating channels in different cycles means that in one control
///   step half the motors spin with the old command and half with the new one,
///   and this breaks the simultaneous actuation the control loop assumes.
/// - It is called from the control loop (interrupt context); it does not block.
/// - Values must be validated with [`validate_raw`]; a write that contains an
///   invalid value is rejected **without changing any channel** (no partial
///   write).
pub trait PwmOut {
    /// Error type.
    type Error: Error;

    /// Sets the protocol and (for PWM) the frequency. It can only be called
    /// while the motors are stopped; otherwise `InvalidState`.
    fn configure(&mut self, protocol: OutputProtocol) -> Result<(), Self::Error>;

    /// The current protocol.
    fn protocol(&self) -> OutputProtocol;

    /// Number of channels in this group.
    fn channel_count(&self) -> u8;

    /// Writes raw values. `values[i]` goes to channel `i`; if `values` is
    /// shorter than the channel count, the remaining channels are unchanged.
    fn write_raw(&mut self, values: &[u16]) -> Result<(), Self::Error>;

    /// Writes the stop value to all channels. Even if an error is returned,
    /// the implementation must at least have tried to pull the outputs to the
    /// stop value.
    fn stop(&mut self) -> Result<(), Self::Error>;
}

/// Validates the `write_raw` input. It is the single check point shared by
/// the implementations; the conformance test uses it too.
///
/// # Errors
///
/// - More values than channels: [`ErrorKind::OutOfBounds`].
/// - In DShot, 1..=47 (the ESC command range) or above 2047: `OutOfBounds`.
/// - In PWM/OneShot, outside 1000..=2000: `OutOfBounds`.
pub fn validate_raw(
    protocol: OutputProtocol,
    channel_count: u8,
    values: &[u16],
) -> Result<(), ErrorKind> {
    if values.len() > usize::from(channel_count) {
        return Err(ErrorKind::OutOfBounds);
    }
    let (lo, hi) = protocol.throttle_range();
    let stop = protocol.stop_value();
    if values.iter().all(|&v| v == stop || (lo..=hi).contains(&v)) {
        Ok(())
    } else {
        Err(ErrorKind::OutOfBounds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DSHOT: OutputProtocol = OutputProtocol::DShot600;
    const PWM: OutputProtocol = OutputProtocol::Pwm { freq_hz: 400 };

    #[test]
    fn normalize_extreme_values() {
        assert_eq!(DSHOT.normalized_to_raw(0.0), 48);
        assert_eq!(DSHOT.normalized_to_raw(1.0), 2047);
        assert_eq!(PWM.normalized_to_raw(0.0), 1000);
        assert_eq!(PWM.normalized_to_raw(1.0), 2000);
        assert_eq!(PWM.normalized_to_raw(0.5), 1500);
        assert_eq!(OutputProtocol::OneShot125.normalized_to_raw(0.5), 1500);
    }

    #[test]
    fn normalize_never_lands_in_the_dshot_command_range() {
        for v in [-10.0, -0.01, 0.0, 1e-9, f32::NAN, f32::NEG_INFINITY] {
            let raw = DSHOT.normalized_to_raw(v);
            assert!(raw >= 48, "v={v} -> {raw}: landed in the ESC command range");
        }
        assert_eq!(DSHOT.normalized_to_raw(f32::INFINITY), 2047);
        assert_eq!(DSHOT.normalized_to_raw(7.0), 2047);
    }

    #[test]
    fn dshot_command_values_are_rejected_on_the_throttle_path() {
        // 7 and 8: spin direction commands. They must not be accepted on the throttle path.
        for cmd in [1u16, 7, 8, 12, 47] {
            assert_eq!(
                validate_raw(DSHOT, 4, &[48, cmd, 48, 48]),
                Err(ErrorKind::OutOfBounds)
            );
        }
        assert_eq!(validate_raw(DSHOT, 4, &[0, 48, 1000, 2047]), Ok(()));
        assert_eq!(validate_raw(DSHOT, 4, &[2048]), Err(ErrorKind::OutOfBounds));
    }

    #[test]
    fn pwm_outside_the_range_is_rejected() {
        assert_eq!(
            validate_raw(PWM, 2, &[999, 1500]),
            Err(ErrorKind::OutOfBounds)
        );
        assert_eq!(validate_raw(PWM, 2, &[1000, 2000]), Ok(()));
        assert_eq!(validate_raw(PWM, 2, &[2001]), Err(ErrorKind::OutOfBounds));
    }

    #[test]
    fn more_values_than_channels_is_rejected() {
        assert_eq!(
            validate_raw(DSHOT, 4, &[48; 5]),
            Err(ErrorKind::OutOfBounds)
        );
        assert_eq!(validate_raw(DSHOT, 4, &[]), Ok(()));
    }

    #[test]
    fn stop_values() {
        assert_eq!(DSHOT.stop_value(), 0);
        assert_eq!(PWM.stop_value(), 1000);
        assert!(DSHOT.is_digital());
        assert!(!PWM.is_digital());
    }
}
