// SPDX-License-Identifier: BSD-3-Clause
//! Battery monitor (roadmap B2, ADR-0023): the pack voltage filtered, the
//! cell count, and the warning, critical and emergency levels.
//!
//! - **No sample is no battery.** A board without a sensor sends none,
//!   and a pack voltage under [`PRESENT_V`] is a board on USB power or a
//!   sensor without a pack: nothing is detected, nothing is refused,
//!   nothing triggers. Samples that stop for [`TIMEOUT`] make the battery
//!   unknown again.
//! - **Cells** come from `BAT_CELLS`, or with 0 are counted from the
//!   voltage once the pack has been present for [`SETTLE`]: as INAV does,
//!   one more than the voltage over [`DETECT_CELL_MAX_V`], 7, 9 and 11
//!   rounded up (packs of those counts are rare). A pack plugged in deeply
//!   discharged is counted one cell short (a 4S under 3.19 V a cell reads
//!   as a full 3S): set `BAT_CELLS` then.
//! - **The count is decided before the flight** (as PX4, whose cell count
//!   is a parameter and never changes in flight): it is taken disarmed,
//!   may still be raised while disarmed before the first arming on this
//!   pack (a reading that was still climbing as the pack was plugged in),
//!   and from the first arming on it is fixed until the pack goes away. A
//!   sensor that goes quiet in the air keeps it. A filtered voltage above
//!   what the counted cells can hold when charged is then not a new count
//!   but a sensor (or bus) fault, reported once per pack: the first real
//!   flight (GEPRC F405, 6S, 2026-12-01) saw the motors' braking pump the
//!   bus to 28.6 V, which recounted the pack as 8S in the air and put the
//!   critical level above the pack's real voltage.
//! - **Levels** use the voltage through a first-order low-pass with
//!   [`FILTER_TC_S`] and must hold for [`CONFIRM`]: a throttle punch sags
//!   the pack for a fraction of a second, which neither the filter nor
//!   the confirmation lets through. Each level raises its event once per
//!   pack (a pack that goes away and comes back starts again).
//! - **Emergency** (`BAT_EMERG_V`, PX4's `BAT_EMERGEN_THR`) is the third
//!   level, under critical: latched once per pack like critical, and a
//!   reached level raises the ones above it with it.

pub mod params;

use core_types::{BatterySample, Duration, SensorId, Timestamp};

/// Time constant of the voltage low-pass, s.
pub const FILTER_TC_S: f32 = 1.0;
/// How long the filtered voltage must stay under a level before it counts.
pub const CONFIRM: Duration = Duration::from_millis(2000);
/// No sample for this long: the battery is unknown.
pub const TIMEOUT: Duration = Duration::from_millis(1000);
/// Below this pack voltage there is no battery (USB power, no pack on the
/// sensor), V.
pub const PRESENT_V: f32 = 2.5;
/// A pack is counted once its voltage has stood still this long.
pub const SETTLE: Duration = Duration::from_millis(500);
/// "Stood still": a sample within this fraction of the filtered voltage.
/// While a pack is being plugged in the reading climbs for a moment; a
/// 6S pack counted 0.5 s after it appeared was taken for 2S at 7.86 V
/// (GEPRC F405 bench, 2026-11-18), which would have put the warning and
/// critical levels at a third of where they belong.
pub const SETTLE_BAND: f32 = 0.03;
/// Highest voltage of a charged cell for counting cells, V (INAV's
/// `vbat_cell_detect_voltage` default 4.25).
pub const DETECT_CELL_MAX_V: f32 = 4.25;
/// Most cells counted.
pub const MAX_CELLS: u8 = 12;

/// Levels from the parameters: `BAT_CELLS`, `BAT_WARN_V`, `BAT_CRIT_V`,
/// `BAT_EMERG_V`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Thresholds {
    /// Cells in series; 0 counts them from the voltage.
    pub cells: i32,
    /// Highest voltage of a charged cell for counting cells, V
    /// (`BAT_DET_V`; not finite or not positive: [`DETECT_CELL_MAX_V`]).
    pub detect_cell_v: f32,
    /// Warning voltage per cell, V.
    pub warn_cell_v: f32,
    /// Critical voltage per cell, V (taken as at most the warning level).
    pub crit_cell_v: f32,
    /// Emergency voltage per cell, V (taken as at most the critical
    /// level).
    pub emerg_cell_v: f32,
}

/// What an update found.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Change {
    /// The pack was counted: cells and the filtered voltage.
    pub detected: Option<(u8, f32)>,
    /// The warning level was reached (once per pack): filtered voltage.
    pub warning: Option<f32>,
    /// The critical level was reached (once per pack): filtered voltage.
    pub critical: Option<f32>,
    /// The emergency level was reached (once per pack): filtered voltage.
    pub emergency: Option<f32>,
    /// The filtered voltage is above what the counted cells can hold
    /// (once per pack): the sensor and the filtered voltage.
    pub implausible: Option<(SensorId, f32)>,
}

/// Battery state.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Level {
    /// No battery sample, no pack, or not counted yet.
    Unknown,
    /// Above the warning level.
    Ok,
    /// At or under the warning level (confirmed).
    Warning,
    /// At or under the critical level (confirmed).
    Critical,
    /// At or under the emergency level (confirmed).
    Emergency,
}

/// The monitor.
#[derive(Clone, Copy, Debug)]
pub struct Monitor {
    v_filt: f32,
    last_t: Option<Timestamp>,
    present_since: Option<Timestamp>,
    stable_since: Option<Timestamp>,
    cells: u8,
    warn_since: Option<Timestamp>,
    crit_since: Option<Timestamp>,
    emerg_since: Option<Timestamp>,
    warned: bool,
    critical: bool,
    emergency: bool,
    current_a: Option<f32>,
    /// Armed at least once on this pack: the count is fixed.
    armed_once: bool,
    /// The implausible voltage was reported on this pack.
    implausible: bool,
    /// Sensor of the latest sample.
    id: SensorId,
}

impl Default for Monitor {
    fn default() -> Self {
        Self::new()
    }
}

/// The charged-cell voltage used for counting: `detect_cell_v`, or
/// [`DETECT_CELL_MAX_V`] when it is not finite or not positive.
fn per_cell_v(detect_cell_v: f32) -> f32 {
    if detect_cell_v.is_finite() && detect_cell_v > 0.0 {
        detect_cell_v
    } else {
        DETECT_CELL_MAX_V
    }
}

/// Cells counted from a charged-or-partly-used pack voltage.
#[must_use]
pub fn count_cells(v: f32, detect_cell_v: f32) -> u8 {
    if !v.is_finite() || v < PRESENT_V {
        return 0;
    }
    let per_cell = per_cell_v(detect_cell_v);
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "finite, positive, clamped below"
    )]
    let n = ((v / per_cell) as u32).saturating_add(1);
    let n = if matches!(n, 7 | 9 | 11) { n + 1 } else { n };
    u8::try_from(n.min(u32::from(MAX_CELLS))).unwrap_or(MAX_CELLS)
}

impl Monitor {
    /// The step's clock was re-anchored to `t` (`clock.rs`): the kept
    /// times after it are pulled back to it, so the confirm and time-out
    /// durations restart rather than wait for the clock to catch up.
    pub(crate) fn reanchor(&mut self, t: Timestamp) {
        for s in [
            &mut self.last_t,
            &mut self.present_since,
            &mut self.stable_since,
            &mut self.warn_since,
            &mut self.crit_since,
            &mut self.emerg_since,
        ] {
            crate::clock::not_after(s, t);
        }
    }

    /// No battery seen yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            v_filt: f32::NAN,
            last_t: None,
            present_since: None,
            stable_since: None,
            cells: 0,
            warn_since: None,
            crit_since: None,
            emerg_since: None,
            warned: false,
            critical: false,
            emergency: false,
            current_a: None,
            armed_once: false,
            implausible: false,
            id: SensorId(0),
        }
    }

    /// Takes this step's samples at step time `t`; `armed` is whether the
    /// vehicle is armed in this step (the count is fixed from then on).
    pub fn update(
        &mut self,
        t: Timestamp,
        samples: &[BatterySample],
        th: Thresholds,
        armed: bool,
    ) -> Change {
        let mut change = Change::default();
        for s in samples {
            let v = s.voltage_v;
            if !v.is_finite() || v < 0.0 {
                // Not a reading: ignored, as if it had not come.
                continue;
            }
            if v < PRESENT_V {
                if armed {
                    // A pack cannot be pulled in flight: a zero is a
                    // glitch, not a reading (a silence that lasts is the
                    // timeout below, which keeps the count).
                    continue;
                }
                // No pack: everything starts again with the next one.
                *self = Self {
                    last_t: Some(s.t),
                    ..Self::new()
                };
                continue;
            }
            match (self.present_since, self.last_t) {
                (Some(_), Some(prev)) if self.v_filt.is_finite() => {
                    #[allow(clippy::cast_precision_loss, reason = "short intervals")]
                    let dt = if s.t > prev {
                        s.t.duration_since(prev).as_micros() as f32 * 1e-6
                    } else {
                        0.0
                    };
                    self.v_filt += dt / (dt + FILTER_TC_S) * (v - self.v_filt);
                }
                _ => {
                    self.present_since = Some(s.t);
                    self.v_filt = v;
                }
            }
            if (v - self.v_filt).abs() <= SETTLE_BAND * v {
                self.stable_since.get_or_insert(s.t);
            } else {
                self.stable_since = None;
            }
            self.last_t = Some(s.t);
            self.id = s.id;
            self.current_a = s.current_a.filter(|a| a.is_finite());
        }
        if self
            .last_t
            .is_some_and(|l| t > l && t.duration_since(l) >= TIMEOUT)
        {
            // The sensor went quiet: unknown, counted again when it is back
            // (disarmed: it may be another pack; armed it cannot be, and a
            // count taken from a loaded pack would be short, so it is kept).
            // The once-per-pack events stay raised.
            self.present_since = None;
            self.stable_since = None;
            if !armed {
                self.cells = 0;
                self.armed_once = false;
            }
            self.v_filt = f32::NAN;
            self.warn_since = None;
            self.crit_since = None;
            self.emerg_since = None;
        }
        if armed {
            self.armed_once = true;
        }
        if self.present_since.is_none() {
            return change;
        }
        let fixed = u8::try_from(th.cells).ok().filter(|n| *n > 0);
        let settled = self
            .stable_since
            .is_some_and(|since| t >= since && t.duration_since(since) >= SETTLE);
        // Counting from the voltage is a pre-flight act: disarmed, and
        // raising a count only before the first arming on this pack.
        // Before then a reading above the count is a count to raise once
        // it is steady; after, it is a fault.
        let pre_flight = !armed && !self.armed_once && fixed.is_none();
        if self.cells == 0 && settled && (fixed.is_some() || !armed) {
            self.cells = fixed.map_or_else(
                || count_cells(self.v_filt, th.detect_cell_v),
                |n| n.min(MAX_CELLS),
            );
            if self.cells > 0 {
                change.detected = Some((self.cells, self.v_filt));
            }
        } else if self.cells > 0
            && pre_flight
            && settled
            && count_cells(self.v_filt, th.detect_cell_v) > self.cells
        {
            // More volts than the counted cells can hold when full, steady,
            // and not flown yet: the count was too low (taken while the
            // reading still climbed). Counting up is towards the safe side:
            // the levels rise.
            self.cells = count_cells(self.v_filt, th.detect_cell_v);
            self.warn_since = None;
            self.crit_since = None;
            self.emerg_since = None;
            change.detected = Some((self.cells, self.v_filt));
        } else if self.cells > 0
            && !self.implausible
            && self.v_filt > f32::from(self.cells) * per_cell_v(th.detect_cell_v)
            && !pre_flight
        {
            // More volts than the fixed count can hold: the reading is
            // wrong (a spike, bus pumping, a divider fault), not the count.
            self.implausible = true;
            change.implausible = Some((self.id, self.v_filt));
        }
        if self.cells == 0 {
            return change;
        }
        let n = f32::from(self.cells);
        let warn_v = th.warn_cell_v * n;
        let crit_cell_v = th.crit_cell_v.min(th.warn_cell_v);
        let crit_v = crit_cell_v * n;
        // `min` takes the critical level for a NaN emergency level.
        let emerg_v = th.emerg_cell_v.min(crit_cell_v) * n;
        let confirmed = |since: &mut Option<Timestamp>, under: bool| {
            if !under {
                *since = None;
                return false;
            }
            let s = *since.get_or_insert(t);
            t >= s && t.duration_since(s) >= CONFIRM
        };
        if confirmed(&mut self.warn_since, self.v_filt < warn_v) && !self.warned {
            self.warned = true;
            change.warning = Some(self.v_filt);
        }
        if confirmed(&mut self.crit_since, self.v_filt < crit_v) && !self.critical {
            self.critical = true;
            // The critical level is under the warning level: both raised.
            if !self.warned {
                self.warned = true;
                change.warning = Some(self.v_filt);
            }
            change.critical = Some(self.v_filt);
        }
        if confirmed(&mut self.emerg_since, self.v_filt < emerg_v) && !self.emergency {
            self.emergency = true;
            // Under the critical level too: the levels above it are raised
            // with it, in order.
            if !self.warned {
                self.warned = true;
                change.warning = Some(self.v_filt);
            }
            if !self.critical {
                self.critical = true;
                change.critical = Some(self.v_filt);
            }
            change.emergency = Some(self.v_filt);
        }
        change
    }

    /// Filtered pack voltage, V; `None` without a pack.
    #[must_use]
    pub fn voltage_v(&self) -> Option<f32> {
        self.present_since.map(|_| self.v_filt)
    }

    /// Latest current, A (no filter); `None` without a current sensor.
    #[must_use]
    pub const fn current_a(&self) -> Option<f32> {
        if self.present_since.is_some() {
            self.current_a
        } else {
            None
        }
    }

    /// Cells in series; 0 when not known yet.
    #[must_use]
    pub const fn cells(&self) -> u8 {
        self.cells
    }

    /// The critical level was reached on this pack (latched).
    #[must_use]
    pub const fn is_critical(&self) -> bool {
        self.critical
    }

    /// The emergency level was reached on this pack (latched).
    #[must_use]
    pub const fn is_emergency(&self) -> bool {
        self.emergency
    }

    /// Whether the filtered voltage is under the warning level now, with
    /// no confirmation time (arming: on the ground there is no sag). False
    /// while the battery is unknown.
    #[must_use]
    pub fn below_warning(&self, th: Thresholds) -> bool {
        self.cells > 0
            && self.present_since.is_some()
            && self.v_filt < th.warn_cell_v * f32::from(self.cells)
    }

    /// The state for telemetry.
    #[must_use]
    pub const fn level(&self) -> Level {
        if self.cells == 0 || self.present_since.is_none() {
            Level::Unknown
        } else if self.emergency {
            Level::Emergency
        } else if self.critical {
            Level::Critical
        } else if self.warned {
            Level::Warning
        } else {
            Level::Ok
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core_types::SensorId;

    const TH: Thresholds = Thresholds {
        detect_cell_v: DETECT_CELL_MAX_V,
        cells: 0,
        warn_cell_v: 3.5,
        crit_cell_v: 3.3,
        emerg_cell_v: 3.1,
    };

    fn at(ms: u64) -> Timestamp {
        Timestamp::from_micros(ms * 1000)
    }

    fn sample(ms: u64, v: f32) -> BatterySample {
        BatterySample {
            t: at(ms),
            id: SensorId(0),
            voltage_v: v,
            current_a: None,
        }
    }

    /// What a run of updates raised.
    #[derive(Debug, Default)]
    struct Seen {
        detected: u32,
        cells: u8,
        warnings: u32,
        warning_v: Option<f32>,
        criticals: u32,
        critical_v: Option<f32>,
        together: bool,
        implausible: u32,
    }

    /// 10 Hz samples of `v(ms)` from `from` to `to` ms, disarmed.
    fn feed(m: &mut Monitor, from: u64, to: u64, v: impl Fn(u64) -> f32) -> Seen {
        feed_as(m, from, to, false, 100, v)
    }

    /// Samples of `v(ms)` every `step` ms from `from` to `to` ms.
    fn feed_as(
        m: &mut Monitor,
        from: u64,
        to: u64,
        armed: bool,
        step: usize,
        v: impl Fn(u64) -> f32,
    ) -> Seen {
        let mut seen = Seen::default();
        for ms in (from..to).step_by(step) {
            let c = m.update(at(ms), &[sample(ms, v(ms))], TH, armed);
            if c.implausible.is_some() {
                seen.implausible += 1;
            }
            if let Some((n, _)) = c.detected {
                seen.detected += 1;
                seen.cells = n;
            }
            if let Some(w) = c.warning {
                seen.warnings += 1;
                seen.warning_v = Some(w);
            }
            if let Some(w) = c.critical {
                seen.criticals += 1;
                seen.critical_v = Some(w);
                seen.together |= c.warning.is_some();
            }
        }
        seen
    }

    #[test]
    fn cells_are_counted_as_inav_counts_them() {
        assert_eq!(count_cells(4.2, DETECT_CELL_MAX_V), 1);
        assert_eq!(count_cells(12.6, DETECT_CELL_MAX_V), 3);
        assert_eq!(count_cells(16.8, DETECT_CELL_MAX_V), 4);
        assert_eq!(count_cells(4.0 * 3.4, DETECT_CELL_MAX_V), 4);
        assert_eq!(count_cells(25.2, DETECT_CELL_MAX_V), 6);
        // 7, 9 and 11 are taken for 8, 10 and 12.
        assert_eq!(count_cells(7.0 * 4.0, DETECT_CELL_MAX_V), 8);
        assert_eq!(count_cells(9.0 * 4.0, DETECT_CELL_MAX_V), 10);
        assert_eq!(count_cells(60.0, DETECT_CELL_MAX_V), MAX_CELLS);
        // The known weakness: a 4S at 3.1 V a cell reads as 3S.
        assert_eq!(count_cells(4.0 * 3.1, DETECT_CELL_MAX_V), 3);
        for bad in [0.0, 1.0, f32::NAN, -3.0, f32::INFINITY] {
            assert_eq!(count_cells(bad, DETECT_CELL_MAX_V), 0, "{bad}");
        }
    }

    #[test]
    fn no_sample_is_no_battery_and_never_low() {
        let mut m = Monitor::new();
        for ms in (0..10_000).step_by(100) {
            assert_eq!(m.update(at(ms), &[], TH, false), Change::default());
        }
        assert_eq!(m.level(), Level::Unknown);
        assert!(!m.below_warning(TH));
        assert_eq!(m.voltage_v(), None);
    }

    #[test]
    fn usb_power_reads_no_pack_and_never_low() {
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 10_000, |_| 0.3);
        assert_eq!(
            seen.detected + seen.warnings + seen.criticals,
            0,
            "{seen:?}"
        );
        assert_eq!(m.level(), Level::Unknown);
        assert!(!m.below_warning(TH));
    }

    #[test]
    fn a_pack_is_counted_after_it_settles_and_announced_once() {
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 3000, |_| 16.4);
        assert_eq!((seen.detected, seen.cells), (1, 4), "{seen:?}");
        assert_eq!(seen.warnings + seen.criticals, 0);
        assert!((m.voltage_v().unwrap() - 16.4).abs() < 1e-3);
        assert_eq!(m.level(), Level::Ok);
    }

    #[test]
    fn a_pack_whose_reading_still_climbs_is_not_counted_too_low() {
        // The bench case: a 6S pack plugged in, the reading rising to
        // 22.3 V over a second. It was counted 2S at 7.86 V.
        let rising = |ms: u64| {
            #[allow(clippy::cast_precision_loss, reason = "test ramp")]
            let x = (ms as f32 / 1000.0).min(1.0);
            3.0 + (22.3 - 3.0) * x
        };
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 5000, rising);
        assert_eq!(seen.cells, 6, "{seen:?}");
        assert_eq!(seen.warnings + seen.criticals, 0, "{seen:?}");
    }

    #[test]
    fn a_count_that_was_too_low_is_raised_never_lowered() {
        let mut m = Monitor::new();
        // Stands still at 7.9 V long enough to be counted 2S, then rises.
        let v = |ms: u64| if ms < 1500 { 7.9 } else { 22.3 };
        let seen = feed(&mut m, 0, 6000, v);
        // Announced again at each step up as the filter follows the rise.
        assert!(seen.detected >= 2, "{seen:?}");
        assert_eq!(seen.cells, 6, "{seen:?}");
        // A sagging pack does not lose cells.
        let seen = feed(&mut m, 6000, 12_000, |_| 19.0);
        assert_eq!(seen.detected, 0, "{seen:?}");
    }

    #[test]
    fn bat_cells_overrides_the_count() {
        let mut m = Monitor::new();
        let th = Thresholds { cells: 6, ..TH };
        let mut found = None;
        for ms in (0..1000).step_by(100) {
            found = found.or(m.update(at(ms), &[sample(ms, 16.4)], th, false).detected);
        }
        assert_eq!(found.map(|d| d.0), Some(6));
        // 16.4 V on six cells is 2.7 V a cell: under the warning level.
        assert!(m.below_warning(th));
    }

    #[test]
    fn a_throttle_punch_does_not_trigger_critical() {
        // A 4S at 3.6 V a cell sags to 3.0 V a cell for 0.6 s.
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 20_000, |ms| {
            if (5000..5600).contains(&ms) {
                12.0
            } else {
                14.4
            }
        });
        assert_eq!(seen.detected, 1);
        assert_eq!(seen.warnings + seen.criticals, 0, "{seen:?}");
        assert_eq!(m.level(), Level::Ok);
    }

    #[test]
    fn a_held_low_voltage_warns_then_goes_critical_once_each() {
        // 4S falling from 3.6 to 3.2 V a cell over 20 s, then held.
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 40_000, |ms| {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let k = (ms as f32 / 20_000.0).min(1.0);
            4.0 * (3.6 - 0.4 * k)
        });
        assert_eq!((seen.warnings, seen.criticals), (1, 1), "{seen:?}");
        assert!(!seen.together, "{seen:?}");
        assert!(seen.warning_v.unwrap() < 14.0, "{seen:?}");
        assert!(seen.critical_v.unwrap() < 13.2, "{seen:?}");
        assert_eq!(m.level(), Level::Critical);
        assert!(m.is_critical());
    }

    #[test]
    fn a_pack_plugged_in_empty_raises_both_levels_together() {
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 5000, |_| 3.1 * 4.0 + 0.5);
        // 12.9 V counts as 4S (3.03 > 12.9 / 4.25): critical at 3.3 V a cell.
        assert_eq!(seen.cells, 4);
        assert_eq!((seen.warnings, seen.criticals), (1, 1), "{seen:?}");
        assert!(seen.together, "{seen:?}");
    }

    #[test]
    fn a_sensor_that_goes_quiet_is_unknown_not_low() {
        let mut m = Monitor::new();
        let _ = feed(&mut m, 0, 3000, |_| 16.0);
        assert_eq!(m.level(), Level::Ok);
        for ms in (3000..5000).step_by(100) {
            let _ = m.update(at(ms), &[], TH, false);
        }
        assert_eq!(m.level(), Level::Unknown);
        assert!(!m.below_warning(TH));
    }

    #[test]
    fn nan_and_negative_readings_are_ignored() {
        let mut m = Monitor::new();
        let _ = feed(&mut m, 0, 3000, |_| 16.0);
        let seen = feed(&mut m, 3000, 10_000, |ms| {
            if ms % 200 == 0 { f32::NAN } else { -5.0 }
        });
        // Nothing usable for 7 s: unknown, but no level from the junk.
        assert_eq!(seen.warnings + seen.criticals, 0, "{seen:?}");
        assert_eq!(m.level(), Level::Unknown);
    }

    #[test]
    fn a_new_pack_starts_again() {
        let mut m = Monitor::new();
        let _ = feed(&mut m, 0, 10_000, |_| 12.8);
        assert!(m.is_critical());
        // Unplugged (the divider reads near 0), then a charged pack.
        let _ = feed(&mut m, 10_000, 11_000, |_| 0.1);
        assert_eq!(m.level(), Level::Unknown);
        let seen = feed(&mut m, 11_000, 14_000, |_| 16.7);
        assert_eq!((seen.detected, seen.warnings, seen.criticals), (1, 0, 0));
        assert_eq!(m.level(), Level::Ok);
        assert!(!m.is_critical());
    }

    /// The first flight's bus: a 6S pack at 24 V pumped by the motors'
    /// braking at 13.5 Hz up to 29 V (the filtered voltage passed 6 x 4.25 V).
    fn pumped(ms: u64) -> f32 {
        #[allow(clippy::cast_precision_loss, reason = "test")]
        let s = libm::sinf(2.0 * core::f32::consts::PI * 13.5 * ms as f32 / 1000.0);
        24.0 + 5.0 * s.max(0.0)
    }

    #[test]
    fn voltage_spikes_while_armed_never_change_the_count_or_raise_a_critical() {
        let mut m = Monitor::new();
        let seen = feed(&mut m, 0, 3000, |_| 24.0);
        assert_eq!((seen.detected, seen.cells), (1, 6), "{seen:?}");
        // Armed, five seconds of pumping, sampled at 100 Hz.
        let seen = feed_as(&mut m, 3000, 8000, true, 10, pumped);
        assert_eq!(seen.detected, 0, "{seen:?}");
        assert_eq!(seen.warnings + seen.criticals, 0, "{seen:?}");
        // Reported once as a sensor fault, not as a count.
        assert_eq!(seen.implausible, 1, "{seen:?}");
        assert_eq!(m.cells(), 6);
        // Landed and disarmed at rest: still 6S, nothing low, arming free.
        let seen = feed(&mut m, 8000, 40_000, |_| 24.0);
        assert_eq!(
            seen.detected + seen.warnings + seen.criticals,
            0,
            "{seen:?}"
        );
        assert_eq!(m.cells(), 6);
        assert_eq!(m.level(), Level::Ok);
        assert!(!m.below_warning(TH));
    }

    #[test]
    fn after_the_first_arming_a_steady_high_reading_is_a_fault_not_a_count() {
        let mut m = Monitor::new();
        let _ = feed(&mut m, 0, 3000, |_| 24.0);
        let _ = feed_as(&mut m, 3000, 4000, true, 100, |_| 24.0);
        // Disarmed, a reading steady above 6 x 4.25 V: no recount.
        let seen = feed(&mut m, 4000, 15_000, |_| 27.0);
        assert_eq!((seen.detected, seen.implausible), (0, 1), "{seen:?}");
        assert_eq!(m.cells(), 6);
    }

    #[test]
    fn a_pack_is_not_counted_while_armed() {
        let mut m = Monitor::new();
        // Armed before the sensor ever settled (a loaded pack reads low).
        let seen = feed_as(&mut m, 0, 5000, true, 100, |_| 22.0);
        assert_eq!(seen.detected, 0, "{seen:?}");
        assert_eq!(m.level(), Level::Unknown);
        // Disarmed: it is counted, and as a 6S.
        let seen = feed(&mut m, 5000, 8000, |_| 24.0);
        assert_eq!((seen.detected, seen.cells), (1, 6), "{seen:?}");
    }

    #[test]
    fn a_sensor_that_goes_quiet_in_the_air_keeps_the_count() {
        let mut m = Monitor::new();
        let _ = feed(&mut m, 0, 3000, |_| 24.0);
        for ms in (3000..5000).step_by(100) {
            let _ = m.update(at(ms), &[], TH, true);
        }
        assert_eq!(m.level(), Level::Unknown);
        // Back while still armed, sagging under load: no new count, 6S kept.
        let seen = feed_as(&mut m, 5000, 8000, true, 100, |_| 21.5);
        assert_eq!(seen.detected, 0, "{seen:?}");
        assert_eq!(m.cells(), 6);
        assert_eq!(m.level(), Level::Ok);
    }

    #[test]
    fn a_zero_reading_in_the_air_does_not_switch_the_low_battery_off() {
        let mut m = Monitor::new();
        let _ = feed(&mut m, 0, 3000, |_| 24.0);
        assert_eq!(m.cells(), 6);
        // Armed, one sample of 0 V (an ADC glitch), then the pack runs low.
        let _ = m.update(at(3000), &[sample(3000, 0.0)], TH, true);
        assert_eq!(m.cells(), 6);
        let seen = feed_as(&mut m, 3100, 20_000, true, 100, |_| 6.0 * 3.2);
        assert_eq!(seen.criticals, 1, "{seen:?}");
        assert!(m.is_critical());
        // Disarmed, a reading under 2.5 V is still "no pack".
        let _ = m.update(at(20_000), &[sample(20_000, 0.0)], TH, false);
        assert_eq!(m.cells(), 0);
    }

    #[test]
    fn bat_cells_is_applied_while_armed_too() {
        let mut m = Monitor::new();
        let th = Thresholds { cells: 6, ..TH };
        let mut found = None;
        for ms in (0..1000).step_by(100) {
            found = found.or(m.update(at(ms), &[sample(ms, 22.0)], th, true).detected);
        }
        assert_eq!(found.map(|d| d.0), Some(6));
    }

    #[test]
    fn the_emergency_level_comes_after_critical_once_and_stays_latched() {
        // 4S falling from 3.6 to 3.0 V a cell over 20 s, held, then the
        // load goes and the pack recovers to 3.4 V a cell.
        let mut m = Monitor::new();
        let mut emergencies = 0;
        let (mut critical_ms, mut emergency_ms) = (None, None);
        for ms in (0..50_000).step_by(100) {
            #[allow(clippy::cast_precision_loss, reason = "test")]
            let k = (ms as f32 / 20_000.0).min(1.0);
            let v = if ms < 40_000 {
                4.0 * (3.6 - 0.6 * k)
            } else {
                13.6
            };
            // Counted disarmed in the first 3 s, then flown.
            let c = m.update(at(ms), &[sample(ms, v)], TH, ms >= 3000);
            if c.critical.is_some() {
                critical_ms = Some(ms);
            }
            if let Some(e) = c.emergency {
                emergencies += 1;
                emergency_ms = Some(ms);
                assert!(e < 4.0 * 3.1, "{e}");
            }
        }
        assert_eq!(emergencies, 1);
        assert!(
            critical_ms < emergency_ms,
            "{critical_ms:?} {emergency_ms:?}"
        );
        assert!(m.is_emergency() && m.is_critical());
        assert_eq!(m.level(), Level::Emergency);
    }

    #[test]
    fn the_emergency_level_is_never_above_the_critical_level() {
        // BAT_EMERG_V set above BAT_CRIT_V, or not a number: the critical
        // level (3.3 V a cell) is used. 3.25 V a cell reaches it; 3.35 V
        // a cell, under the warning level only, does not.
        for emerg in [3.4, f32::NAN] {
            let th = Thresholds {
                cells: 4,
                emerg_cell_v: emerg,
                ..TH
            };
            let mut m = Monitor::new();
            let mut first = None;
            for ms in (0..20_000).step_by(100) {
                let v = if ms < 3000 { 16.0 } else { 4.0 * 3.25 };
                let c = m.update(at(ms), &[sample(ms, v)], th, true);
                if c.emergency.is_some() && first.is_none() {
                    first = Some(ms);
                }
            }
            assert_eq!(m.level(), Level::Emergency, "{emerg}");
            assert!(first.is_some(), "{emerg}");
            let mut m = Monitor::new();
            for ms in (0..20_000).step_by(100) {
                let v = if ms < 3000 { 16.0 } else { 4.0 * 3.35 };
                let _ = m.update(at(ms), &[sample(ms, v)], th, true);
            }
            assert_eq!(m.level(), Level::Warning, "{emerg}");
        }
    }
}
