// SPDX-License-Identifier: GPL-3.0-or-later
//! Brushed motor output: motor command to timer PWM duty, and the timer
//! period for a board's `pwm_hz`.
//!
//! A brushed motor sits behind a transistor driven straight from a timer
//! pin, with no ESC in between: there is no "disarmed" state outside the
//! flight controller, no beep, no spin-direction command. Every safe state
//! therefore is **duty 0** written by the flight controller itself:
//!
//! - Disarmed: 0 on every output, except one output's motor test (the
//!   platform enforces the test's limits, as for DShot).
//! - Armed: each output with a motor gets its command `[0, 1]` as duty; a
//!   non-finite or negative command, or an output without a motor, gets 0.
//!   (DShot sends its lowest throttle there, an ESC idle; a brushed motor's
//!   lowest power is off.)
//! - Boot, fault and reset are the platform's: the compare registers are 0
//!   before a pin becomes a timer output, a panic stops the outputs, and a
//!   reset leaves the pins as inputs. Which board drives brushed motors,
//!   on which timer and at which frequency, is the board file's
//!   (`protocol = "brushed"`, `pwm_hz`); nothing here knows a board.
//!
//! The command maps linearly to duty, like DShot's throttle; the core's
//! thrust model and its learned thrust gain absorb the motor's curve.
//! Battery-voltage compensation (duty scaled by a reference over the
//! measured voltage, ADR-0024 §7) is not done here yet: the voltage on the
//! first such board comes over syslink (roadmap CF4).

use super::dshot::Disarmed;

/// Fewest timer ticks per PWM period accepted: below 1 % duty resolution
/// the board's `pwm_hz` is too high for the timer clock.
pub const MIN_PERIOD_TICKS: u32 = 100;

/// Prescaler and period for one timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimerSetup {
    /// Prescaler register value (the clock is divided by `psc + 1`).
    pub psc: u16,
    /// Ticks per PWM period; the auto-reload register gets `period - 1`.
    /// A compare value of `period` is 100 % duty.
    pub period: u32,
}

/// Prescaler and period that give `pwm_hz` from `timer_clk_hz` with the
/// finest duty resolution a 16-bit counter allows. `None` when the
/// frequency is 0 or so high that a period has fewer than
/// [`MIN_PERIOD_TICKS`] ticks.
#[must_use]
pub fn timer_setup(timer_clk_hz: u32, pwm_hz: u32) -> Option<TimerSetup> {
    if pwm_hz == 0 {
        return None;
    }
    let ticks = timer_clk_hz / pwm_hz;
    if ticks < MIN_PERIOD_TICKS {
        return None;
    }
    let div = (ticks - 1) / 65_536 + 1;
    let psc = u16::try_from(div - 1).ok()?;
    let period = timer_clk_hz / (div * pwm_hz);
    (period >= MIN_PERIOD_TICKS).then_some(TimerSetup { psc, period })
}

/// Duty `[0, 1]` to a compare value in `0..=period` (rounded; a
/// non-finite duty is 0).
#[must_use]
pub fn compare(duty: f32, period: u32) -> u32 {
    let d = if duty.is_finite() {
        duty.clamp(0.0, 1.0)
    } else {
        0.0
    };
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        clippy::cast_precision_loss,
        reason = "period is at most 65536; the product is clamped to it"
    )]
    let c = (d * period as f32 + 0.5) as u32;
    c.min(period)
}

/// What each output's duty is this step: the single safety decision for
/// brushed outputs (see the module docs). `out` gets one duty `[0, 1]`
/// per output.
pub fn duties(armed: bool, motors: &[Option<f32>], disarmed: Disarmed, out: &mut [f32]) {
    for (i, d) in out.iter_mut().enumerate() {
        let v = if armed {
            motors.get(i).copied().flatten().unwrap_or(0.0)
        } else {
            match disarmed {
                Disarmed::Test { output, throttle } if output == i => throttle,
                _ => 0.0,
            }
        };
        *d = if v.is_finite() {
            v.clamp(0.0, 1.0)
        } else {
            0.0
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::esc::dshot::Command;

    #[test]
    fn disarmed_gives_zero_duty_whatever_the_commands() {
        let mut out = [0.5f32; 4];
        for d in [
            Disarmed::Stop,
            Disarmed::Beep(Command::Beep3),
            Disarmed::Direction(0xFF),
        ] {
            duties(
                false,
                &[Some(1.0), Some(0.5), Some(f32::NAN), Some(2.0)],
                d,
                &mut out,
            );
            assert_eq!(out, [0.0; 4], "{d:?}");
        }
    }

    #[test]
    fn armed_commands_become_duty_clamped_to_full() {
        let mut out = [0.0f32; 4];
        duties(
            true,
            &[Some(0.25), Some(1.0), Some(1.7), Some(0.0)],
            Disarmed::Stop,
            &mut out,
        );
        assert_eq!(out, [0.25, 1.0, 1.0, 0.0]);
    }

    #[test]
    fn a_bad_or_missing_command_while_armed_is_off() {
        let mut out = [1.0f32; 5];
        duties(
            true,
            &[Some(f32::NAN), Some(-0.3), None, Some(f32::INFINITY)],
            Disarmed::Stop,
            &mut out,
        );
        assert_eq!(out, [0.0; 5]);
    }

    #[test]
    fn the_motor_test_spins_only_its_output_and_only_while_disarmed() {
        let mut out = [0.0f32; 4];
        let test = Disarmed::Test {
            output: 2,
            throttle: 0.1,
        };
        duties(false, &[Some(0.9); 4], test, &mut out);
        assert_eq!(out, [0.0, 0.0, 0.1, 0.0]);
        // Armed, the test is ignored: the core's commands rule.
        duties(true, &[Some(0.3); 4], test, &mut out);
        assert_eq!(out, [0.3; 4]);
        let wild = Disarmed::Test {
            output: 0,
            throttle: f32::NAN,
        };
        duties(false, &[None; 4], wild, &mut out);
        assert_eq!(out, [0.0; 4]);
    }

    #[test]
    fn compare_values_span_the_period() {
        assert_eq!(compare(0.0, 256), 0);
        assert_eq!(compare(1.0, 256), 256);
        assert_eq!(compare(0.5, 256), 128);
        assert_eq!(compare(2.0, 256), 256);
        assert_eq!(compare(-1.0, 256), 0);
        assert_eq!(compare(f32::NAN, 256), 0);
        assert_eq!(compare(1.0, 65_536), 65_536);
    }

    #[test]
    fn a_frequency_that_fits_the_counter_needs_no_prescaler() {
        // 84 MHz timer clock at 328.125 kHz: 256 ticks, 8-bit duty.
        assert_eq!(
            timer_setup(84_000_000, 328_125),
            Some(TimerSetup {
                psc: 0,
                period: 256
            })
        );
        assert_eq!(
            timer_setup(168_000_000, 32_000),
            Some(TimerSetup {
                psc: 0,
                period: 5250
            })
        );
    }

    #[test]
    fn a_low_frequency_gets_a_prescaler_and_keeps_its_rate() {
        let s = timer_setup(84_000_000, 50).unwrap();
        assert!(s.period <= 65_536 && s.period >= MIN_PERIOD_TICKS);
        let hz = 84_000_000 / ((u32::from(s.psc) + 1) * s.period);
        assert_eq!(hz, 50);
    }

    #[test]
    fn an_impossible_frequency_is_refused_not_approximated() {
        assert_eq!(timer_setup(84_000_000, 0), None);
        assert_eq!(timer_setup(84_000_000, 1_000_000), None);
        assert_eq!(timer_setup(84_000_000, 840_001), None);
        assert!(timer_setup(84_000_000, 840_000).is_some());
        // A slow timer clock cannot give fine duty at a modest frequency.
        assert_eq!(timer_setup(1_000, 20), None);
    }
}
