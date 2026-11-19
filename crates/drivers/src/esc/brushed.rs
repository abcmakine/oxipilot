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
//! hover thrust (`THR_HOVER`, learned in flight) absorbs the motor's curve.
//!
//! **Battery compensation** (ADR-0024 §7): a brushed motor's speed follows
//! the voltage across it, duty times pack voltage, so the same command
//! gives less thrust as the pack drains. While armed the platform scales
//! the duty by [`battery_factor`], full charge (cells x [`FULL_CELL_V`])
//! over the filtered pack voltage, clamped to 1..[`MAX_BATTERY_FACTOR`]:
//! a command then means the thrust it gives on a full pack, whatever the
//! charge. Without a usable voltage (none, stale, outside
//! [`PLAUSIBLE_CELL_V`] per cell) the factor is 1, the uncompensated
//! duty. No parameter: the cell count is the battery monitor's
//! (`BAT_CELLS`, or counted).
//!
//! **With the learned hover thrust** (`THR_HOVER`, ADR-0030): the hover
//! thrust estimator works on the command, before this scaling.
//! Compensated, command-to-thrust is the full-pack relation at any charge,
//! so the estimator sees one steady relation and `THR_HOVER` holds the
//! full-pack hover command (vehicle mass, motors, propellers), not the
//! charge. The two do not fight: the factor takes the fast, known part
//! (the voltage), the estimate the slow, unknown rest. Where the factor
//! cannot follow (under full / 1.3, about 3.2 V a cell, or a duty at 100 %
//! after scaling) the thrust falls short of the relation and the estimator
//! sees that, as it would without compensation.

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

/// Charge of a full LiPo cell, V: the voltage a command's thrust refers to.
pub const FULL_CELL_V: f32 = 4.2;
/// The largest battery factor: a pack at 1/1.3 of full (about 3.2 V a
/// cell) and below gets no more.
pub const MAX_BATTERY_FACTOR: f32 = 1.3;
/// A filtered voltage outside this range per cell, V, is not a reading
/// to scale motors by (a wrong cell count, a sensor fault): factor 1.
pub const PLAUSIBLE_CELL_V: (f32, f32) = (2.5, 4.5);

/// The duty factor that makes a command give its full-pack thrust:
/// `cells` x [`FULL_CELL_V`] over `filtered_v`, clamped to
/// 1..=[`MAX_BATTERY_FACTOR`]. 1 (no compensation) when the voltage is
/// unknown or stale (`None`; the battery monitor drops a voltage that
/// stopped coming), the cell count is unknown (0), or the voltage is not
/// plausible for that many cells.
#[must_use]
pub fn battery_factor(cells: u8, filtered_v: Option<f32>) -> f32 {
    let Some(v) = filtered_v else { return 1.0 };
    if cells == 0 || !v.is_finite() {
        return 1.0;
    }
    let n = f32::from(cells);
    let per_cell = v / n;
    if !(PLAUSIBLE_CELL_V.0..=PLAUSIBLE_CELL_V.1).contains(&per_cell) {
        return 1.0;
    }
    (n * FULL_CELL_V / v).clamp(1.0, MAX_BATTERY_FACTOR)
}

/// Scales each duty by `factor` (from [`battery_factor`]), clamped to
/// `[0, 1]`: 0 stays 0, so every safe state is kept. A factor outside
/// 1..=[`MAX_BATTERY_FACTOR`] or not finite leaves the duties as they are.
pub fn compensate(duty: &mut [f32], factor: f32) {
    if !(1.0..=MAX_BATTERY_FACTOR).contains(&factor) {
        return;
    }
    for d in duty {
        *d = (*d * factor).clamp(0.0, 1.0);
    }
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

    #[test]
    fn a_full_pack_needs_no_compensation_and_a_drained_one_gets_more_duty() {
        assert_eq!(battery_factor(1, Some(4.2)), 1.0);
        let f = battery_factor(1, Some(3.7));
        assert!((f - 4.2 / 3.7).abs() < 1e-6, "{f}");
        let f2 = battery_factor(2, Some(7.4));
        assert!((f2 - 8.4 / 7.4).abs() < 1e-6, "{f2}");
    }

    #[test]
    fn the_factor_never_reduces_duty_nor_goes_past_its_limit() {
        // A pack above 4.2 V a cell (just off the charger): not below 1.
        assert_eq!(battery_factor(1, Some(4.35)), 1.0);
        // Deeply drained: held at the limit.
        assert_eq!(battery_factor(1, Some(2.9)), MAX_BATTERY_FACTOR);
    }

    #[test]
    fn no_compensation_without_a_voltage_to_trust() {
        assert_eq!(battery_factor(1, None), 1.0);
        assert_eq!(battery_factor(0, Some(3.7)), 1.0);
        assert_eq!(battery_factor(1, Some(f32::NAN)), 1.0);
        assert_eq!(battery_factor(1, Some(f32::INFINITY)), 1.0);
        // Not plausible for the cell count: a wrong count or a bad sensor.
        assert_eq!(battery_factor(1, Some(2.0)), 1.0);
        assert_eq!(battery_factor(3, Some(4.0)), 1.0);
        assert_eq!(battery_factor(1, Some(8.0)), 1.0);
        assert_eq!(battery_factor(1, Some(-3.7)), 1.0);
    }

    #[test]
    fn compensation_keeps_off_off_and_full_full() {
        let mut d = [0.0, 0.5, 0.9, 1.0];
        compensate(&mut d, 1.2);
        assert_eq!(d[0], 0.0);
        assert!((d[1] - 0.6).abs() < 1e-6);
        assert_eq!(d[2], 1.0);
        assert_eq!(d[3], 1.0);
        // A factor that cannot come from battery_factor changes nothing.
        let mut e = [0.5f32; 2];
        for bad in [f32::NAN, 0.5, 2.0] {
            compensate(&mut e, bad);
            assert_eq!(e, [0.5; 2]);
        }
    }
}
