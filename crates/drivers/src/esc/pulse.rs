// SPDX-License-Identifier: BSD-3-Clause
//! Servo-type pulse outputs (board protocol `pwm` and `oneshot125`,
//! ADR-0048 AO2): a pulse whose width is the command, 1000..2000 us for
//! PWM, the same range divided by 8 for OneShot125 (125..250 us).
//!
//! Both run their timer at a tick that makes the compare value the
//! PWM-equivalent microseconds: 1 MHz for PWM, 8 MHz for OneShot125. So
//! one value, [`pulse_us`], drives either, and a protocol change does not
//! change what a setting means.
//!
//! **Safe states** (a PWM ESC spins above its low end): disarmed every
//! output gets [`DISARMED_US`] (1000 us, the bottom of a calibrated ESC's
//! range), except the motor test's one output; armed a motor's command
//! `[0, 1]` maps to [`MIN_US`]..[`MAX_US`] and a non-finite command is
//! the lowest, [`MIN_US`] (ADR-0015 rule 4); an output without a motor
//! holds its disarmed value. The per-output values (`OUTn_DIS`, `_MIN`,
//! `_MAX`) are ADR-0048 AO4; these are their defaults.

/// Disarmed pulse, us (PX4's PWM disarmed default).
pub const DISARMED_US: u32 = 1000;
/// Pulse at command 0, us.
pub const MIN_US: u32 = 1000;
/// Pulse at command 1, us.
pub const MAX_US: u32 = 2000;
/// PWM rate when the board file gives no `pwm_hz`, Hz (PX4's default
/// timer rate for PWM outputs).
pub const DEFAULT_PWM_HZ: u32 = 400;
/// OneShot125 frame rate, Hz: one pulse a millisecond, longer than the
/// longest pulse (250 us).
pub const ONESHOT_HZ: u32 = 1000;
/// Timer tick for PWM: a compare of `n` is `n` us.
pub const PWM_TICK_HZ: u32 = 1_000_000;
/// Timer tick for OneShot125: a compare of `n` is `n / 8` us.
pub const ONESHOT_TICK_HZ: u32 = 8_000_000;

/// Prescaler and period of one pulse timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TimerSetup {
    /// Prescaler register value (the clock is divided by `psc + 1`).
    pub psc: u16,
    /// Ticks per frame; the auto-reload register gets `period - 1`.
    pub period: u32,
}

/// The setup that runs a timer clocked at `timer_clk_hz` at `tick_hz`
/// ([`PWM_TICK_HZ`] or [`ONESHOT_TICK_HZ`]) and `rate_hz` frames a
/// second. `None` when the clock is not a whole multiple of the tick (the
/// pulse would not be the microseconds it says), the rate is 0, or a
/// frame is not longer than the longest pulse or not 16-bit.
#[must_use]
pub fn timer_setup(timer_clk_hz: u32, tick_hz: u32, rate_hz: u32) -> Option<TimerSetup> {
    if tick_hz == 0 || rate_hz == 0 || !timer_clk_hz.is_multiple_of(tick_hz) {
        return None;
    }
    let psc = u16::try_from(timer_clk_hz / tick_hz - 1).ok()?;
    let period = tick_hz / rate_hz;
    (period > MAX_US && period <= 65_536).then_some(TimerSetup { psc, period })
}

/// The pulse of one output this step, PWM-equivalent us (the compare
/// value at the protocol's tick). `motor`: armed, the output's motor
/// command (`None`: no motor on it); `test`: disarmed, the motor test's
/// throttle when it runs on this output.
#[must_use]
pub fn pulse_us(armed: bool, motor: Option<f32>, test: Option<f32>) -> u32 {
    let v = if armed { motor } else { test };
    match v {
        None => DISARMED_US,
        Some(m) => {
            let m = if m.is_finite() {
                m.clamp(0.0, 1.0)
            } else {
                0.0
            };
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                clippy::cast_precision_loss,
                reason = "clamped to [0, MAX_US - MIN_US]"
            )]
            let span = (m * (MAX_US - MIN_US) as f32 + 0.5) as u32;
            MIN_US + span.min(MAX_US - MIN_US)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disarmed_is_1000_us_unless_the_test_runs_on_the_output() {
        assert_eq!(pulse_us(false, Some(1.0), None), DISARMED_US);
        assert_eq!(pulse_us(false, None, None), 1000);
        assert_eq!(pulse_us(false, Some(1.0), Some(0.05)), 1050);
    }

    #[test]
    fn armed_scales_the_command_and_a_bad_one_is_the_lowest() {
        assert_eq!(pulse_us(true, Some(0.0), None), 1000);
        assert_eq!(pulse_us(true, Some(0.5), None), 1500);
        assert_eq!(pulse_us(true, Some(1.0), None), 2000);
        assert_eq!(pulse_us(true, Some(7.0), None), 2000);
        assert_eq!(pulse_us(true, Some(-1.0), None), 1000);
        assert_eq!(pulse_us(true, Some(f32::NAN), None), MIN_US);
        assert_eq!(pulse_us(true, Some(f32::INFINITY), None), MIN_US);
        // No motor on the output: its disarmed value, armed or not.
        assert_eq!(pulse_us(true, None, Some(1.0)), DISARMED_US);
    }

    #[test]
    fn the_tick_makes_the_compare_the_microseconds() {
        // H7 timers at 240 MHz, F405 APB2 at 168 MHz, APB1 at 84 MHz.
        let s = timer_setup(240_000_000, PWM_TICK_HZ, 400).unwrap();
        assert_eq!((s.psc, s.period), (239, 2500));
        assert_eq!(
            timer_setup(168_000_000, PWM_TICK_HZ, 50).unwrap().period,
            20_000
        );
        let s = timer_setup(168_000_000, ONESHOT_TICK_HZ, ONESHOT_HZ).unwrap();
        assert_eq!((s.psc, s.period), (20, 8000));
        // 84 MHz is not a multiple of 8 MHz: OneShot refused there.
        assert_eq!(timer_setup(84_000_000, ONESHOT_TICK_HZ, ONESHOT_HZ), None);
    }

    #[test]
    fn a_rate_whose_frame_cannot_hold_the_longest_pulse_is_refused() {
        assert_eq!(timer_setup(84_000_000, PWM_TICK_HZ, 0), None);
        assert!(timer_setup(84_000_000, PWM_TICK_HZ, 490).is_some());
        assert_eq!(timer_setup(84_000_000, PWM_TICK_HZ, 500), None);
        // 10 Hz is 100 000 ticks: more than a 16-bit counter.
        assert_eq!(timer_setup(84_000_000, PWM_TICK_HZ, 10), None);
    }
}
