// SPDX-License-Identifier: Apache-2.0
//! Control loop load: the average step time over a 1 s window, as a
//! percentage of the step period.
//!
//! The firmware adds every step's duration from the control interrupt; a
//! step costs one add, one increment and one compare. The percentage and
//! the overload flag change once a window, when its last step is added.
//! A window is [`WINDOW_STEPS`] steps that ran: a period skipped after an
//! overrun is not a step, so a loop whose every step outlasts the period
//! reads above 100 %.
//!
//! The flag is the arming rule: a window at or above [`OVERLOAD_PERCENT`]
//! sets it, a window below clears it (INAV refuses to arm at 100 %). It
//! judges a sustained load only. A single late step is an overrun, counted
//! apart; the worst step is measured apart too.

/// Step period, microseconds (1 kHz loop).
pub const PERIOD_US: u32 = 1000;
/// Steps in one window (1 s at 1 kHz).
pub const WINDOW_STEPS: u32 = 1000;
/// A window at or above this average load refuses arming.
pub const OVERLOAD_PERCENT: u32 = 80;
/// Busy microseconds that make one percent of a window.
const US_PER_PERCENT: u32 = WINDOW_STEPS * PERIOD_US / 100;

/// The running window and the result of the last full one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoadWindow {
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
    /// No window closed yet: load unknown, not overloaded.
    #[must_use]
    pub const fn new() -> Self {
        Self {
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
        if self.steps < WINDOW_STEPS {
            return None;
        }
        let percent = self.sum_us / US_PER_PERCENT;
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
    fn a_huge_step_does_not_overflow() {
        let mut w = LoadWindow::new();
        assert_eq!(window(&mut w, u32::MAX), Some(u32::MAX / 10_000));
    }
}
