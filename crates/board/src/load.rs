// SPDX-License-Identifier: BSD-3-Clause
//! Control loop load: the average step time over a 1 s window, as a
//! percentage of the step period.
//!
//! The firmware adds every step's duration from the control interrupt; a
//! step costs one add, one increment and one compare. The percentage and
//! the overload flag change once a window, when its last step is added.
//! A window is one second of steps that ran ([`WINDOW_STEPS`] at 1 kHz):
//! a period skipped after an overrun is not a step, so a loop whose every
//! step outlasts the period reads above 100 %.
//!
//! The flag is the arming rule: a window at or above [`OVERLOAD_PERCENT`]
//! sets it, a window below clears it (INAV refuses to arm at 100 %). It
//! judges a sustained load only. A single late step is an overrun, counted
//! apart; the worst step is measured apart too.
//!
//! The loop rate comes from the board image (`[board] loop_hz`, ADR-0024
//! D8): [`loop_rate`] says which rates a firmware runs, and
//! [`LoadWindow::for_rate`] keeps the window one second long at that rate.

/// Step period, microseconds (1 kHz loop, the default rate).
pub const PERIOD_US: u32 = 1000;
/// Steps in one window (1 s at 1 kHz).
pub const WINDOW_STEPS: u32 = 1000;
/// A window at or above this average load refuses arming.
pub const OVERLOAD_PERCENT: u32 = 80;

/// The loop rate of a board image that does not name one, Hz.
pub const DEFAULT_LOOP_HZ: u16 = 1000;
/// The loop rates the firmware runs, Hz. Each one divides a second into
/// whole microseconds and its 1 MHz timer reload fits 16 bits, so the
/// period, the 1 s windows and every per-second divisor are exact.
pub const SUPPORTED_LOOP_HZ: [u16; 2] = [500, 1000];

/// The loop rate for a board image's `loop_hz` (0: the image names none,
/// [`DEFAULT_LOOP_HZ`]); `None` for a rate the firmware does not run (a
/// boot fault, never a silent fallback).
#[must_use]
pub fn loop_rate(board_loop_hz: u16) -> Option<u16> {
    match board_loop_hz {
        0 => Some(DEFAULT_LOOP_HZ),
        hz if SUPPORTED_LOOP_HZ.contains(&hz) => Some(hz),
        _ => None,
    }
}

/// Steps in `ms` milliseconds at `loop_hz` (at least 1): a count the
/// firmware wrote for 1 kHz, kept the same length of time at another rate.
/// `steps_in_ms(100, 1000)` is 100, `steps_in_ms(100, 500)` is 50.
#[must_use]
pub const fn steps_in_ms(ms: u32, loop_hz: u16) -> u32 {
    let n = ms.saturating_mul(loop_hz as u32) / 1000;
    if n == 0 { 1 } else { n }
}

/// The running window and the result of the last full one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoadWindow {
    /// Steps in one window (one second of steps).
    window_steps: u32,
    /// Busy microseconds that make one percent of a window.
    us_per_percent: u32,
    sum_us: u32,
    steps: u32,
    last_percent: Option<u32>,
    max_percent: u32,
    overloaded: bool,
}

impl Default for LoadWindow {
    fn default() -> Self {
        Self::new()
    }
}

impl LoadWindow {
    /// No window closed yet: load unknown, not overloaded. A 1 kHz loop.
    #[must_use]
    pub const fn new() -> Self {
        Self::for_rate(DEFAULT_LOOP_HZ)
    }

    /// The same at `loop_hz` (a rate from [`loop_rate`]; 0 is taken as
    /// [`DEFAULT_LOOP_HZ`]): a window is one second of steps and a
    /// percent is of the period at that rate.
    #[must_use]
    pub const fn for_rate(loop_hz: u16) -> Self {
        let hz = if loop_hz == 0 {
            DEFAULT_LOOP_HZ
        } else {
            loop_hz
        };
        let window_steps = hz as u32;
        let period_us = 1_000_000 / window_steps;
        Self {
            window_steps,
            us_per_percent: window_steps * period_us / 100,
            sum_us: 0,
            steps: 0,
            last_percent: None,
            max_percent: 0,
            overloaded: false,
        }
    }

    /// Adds one step's duration. Returns the window's average load in
    /// percent when this step closed a window, `None` otherwise.
    pub fn add(&mut self, step_us: u32) -> Option<u32> {
        self.sum_us = self.sum_us.saturating_add(step_us);
        self.steps += 1;
        if self.steps < self.window_steps {
            return None;
        }
        let percent = self.sum_us / self.us_per_percent;
        self.sum_us = 0;
        self.steps = 0;
        self.last_percent = Some(percent);
        self.max_percent = self.max_percent.max(percent);
        self.overloaded = percent >= OVERLOAD_PERCENT;
        Some(percent)
    }

    /// The last full window's average load, percent; `None` before the
    /// first window closed.
    #[must_use]
    pub const fn last_percent(&self) -> Option<u32> {
        self.last_percent
    }

    /// The highest window average since start, percent.
    #[must_use]
    pub const fn max_percent(&self) -> u32 {
        self.max_percent
    }

    /// The last full window was at or above [`OVERLOAD_PERCENT`].
    #[must_use]
    pub const fn overloaded(&self) -> bool {
        self.overloaded
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn window(w: &mut LoadWindow, step_us: u32) -> Option<u32> {
        let mut last = None;
        for _ in 0..WINDOW_STEPS {
            last = w.add(step_us);
        }
        last
    }

    #[test]
    fn a_second_of_205_us_steps_is_20_percent() {
        let mut w = LoadWindow::new();
        assert_eq!(window(&mut w, 205), Some(20));
        assert_eq!(w.last_percent(), Some(20));
        assert!(!w.overloaded());
    }

    #[test]
    fn the_load_is_unknown_until_the_first_window_closes() {
        let mut w = LoadWindow::new();
        for _ in 0..WINDOW_STEPS - 1 {
            assert_eq!(w.add(900), None);
        }
        assert_eq!(w.last_percent(), None);
        assert!(!w.overloaded());
        assert_eq!(w.add(900), Some(90));
    }

    #[test]
    fn a_window_of_mixed_steps_gives_their_average() {
        let mut w = LoadWindow::new();
        // 900 steps of 200 us and 100 of 1200 us: 300 us on average.
        for _ in 0..900 {
            assert_eq!(w.add(200), None);
        }
        let mut last = None;
        for _ in 0..100 {
            last = w.add(1200);
        }
        assert_eq!(last, Some(30));
    }

    #[test]
    fn steps_longer_than_the_period_read_above_100_percent() {
        let mut w = LoadWindow::new();
        assert_eq!(window(&mut w, 1500), Some(150));
        assert!(w.overloaded());
    }

    #[test]
    fn the_flag_sets_at_80_percent_and_clears_below() {
        let mut w = LoadWindow::new();
        assert_eq!(window(&mut w, 799), Some(79));
        assert!(!w.overloaded());
        assert_eq!(window(&mut w, 800), Some(80));
        assert!(w.overloaded());
        // Stays set inside the next window, until it closes below 80.
        assert_eq!(w.add(100), None);
        assert!(w.overloaded());
        for _ in 0..WINDOW_STEPS - 2 {
            assert_eq!(w.add(790), None);
        }
        // (100 + 999 * 790) us over 1000 steps: 78 %.
        assert_eq!(w.add(790), Some(78));
        assert!(!w.overloaded());
        assert_eq!(w.max_percent(), 80);
    }

    #[test]
    fn a_500_hz_window_is_one_second_of_its_2_ms_steps() {
        let mut w = LoadWindow::for_rate(500);
        // 410 us of a 2 ms period: 20 %, after 500 steps, not 1000.
        for _ in 0..499 {
            assert_eq!(w.add(410), None);
        }
        assert_eq!(w.add(410), Some(20));
        // 1600 us of 2 ms: 80 %, overloaded.
        let mut last = None;
        for _ in 0..500 {
            last = w.add(1600);
        }
        assert_eq!(last, Some(80));
        assert!(w.overloaded());
    }

    #[test]
    fn the_default_window_is_the_1_khz_one() {
        assert_eq!(LoadWindow::new(), LoadWindow::for_rate(1000));
        assert_eq!(LoadWindow::new(), LoadWindow::for_rate(0));
    }

    #[test]
    fn only_the_listed_loop_rates_run_and_no_rate_means_1_khz() {
        assert_eq!(loop_rate(0), Some(1000));
        assert_eq!(loop_rate(1000), Some(1000));
        assert_eq!(loop_rate(500), Some(500));
        for hz in [1, 50, 250, 400, 501, 2000, 8000, u16::MAX] {
            assert_eq!(loop_rate(hz), None, "{hz}");
        }
        for hz in SUPPORTED_LOOP_HZ {
            // Whole microseconds, and a 16-bit reload of the 1 MHz timer.
            assert_eq!(1_000_000 % u32::from(hz), 0, "{hz}");
            assert!(1_000_000 / u32::from(hz) <= 65_536, "{hz}");
        }
    }

    #[test]
    fn a_count_written_for_1_khz_keeps_its_time_at_another_rate() {
        assert_eq!(steps_in_ms(100, 1000), 100);
        assert_eq!(steps_in_ms(100, 500), 50);
        assert_eq!(steps_in_ms(1000, 500), 500);
        assert_eq!(steps_in_ms(4, 500), 2);
        // Never zero (a divisor).
        assert_eq!(steps_in_ms(1, 500), 1);
        assert_eq!(steps_in_ms(0, 1000), 1);
    }

    #[test]
    fn a_huge_step_does_not_overflow() {
        let mut w = LoadWindow::new();
        assert_eq!(window(&mut w, u32::MAX), Some(u32::MAX / 10_000));
    }
}
