// SPDX-License-Identifier: GPL-3.0-or-later
//! Battery monitor (roadmap B2, ADR-0023): the pack voltage filtered, the
//! cell count, and the warning and critical levels.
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
//! - **Levels** use the voltage through a first-order low-pass with
//!   [`FILTER_TC_S`] and must hold for [`CONFIRM`]: a throttle punch sags
//!   the pack for a fraction of a second, which neither the filter nor
//!   the confirmation lets through. Each level raises its event once per
//!   pack (a pack that goes away and comes back starts again).

use core_types::{BatterySample, Duration, Timestamp};

/// Time constant of the voltage low-pass, s.
pub const FILTER_TC_S: f32 = 1.0;
/// How long the filtered voltage must stay under a level before it counts.
pub const CONFIRM: Duration = Duration::from_millis(2000);
/// No sample for this long: the battery is unknown.
pub const TIMEOUT: Duration = Duration::from_millis(1000);
/// Below this pack voltage there is no battery (USB power, no pack on the
/// sensor), V.
pub const PRESENT_V: f32 = 2.5;
/// A pack is counted this long after it appears (the filter settles).
pub const SETTLE: Duration = Duration::from_millis(500);
/// Highest voltage of a charged cell for counting cells, V (INAV's
/// `vbat_cell_detect_voltage` default 4.25).
pub const DETECT_CELL_MAX_V: f32 = 4.25;
/// Most cells counted.
pub const MAX_CELLS: u8 = 12;

/// Levels from the parameters: `BAT_CELLS`, `BAT_WARN_V`, `BAT_CRIT_V`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Thresholds {
    /// Cells in series; 0 counts them from the voltage.
    pub cells: i32,
    /// Warning voltage per cell, V.
    pub warn_cell_v: f32,
    /// Critical voltage per cell, V (taken as at most the warning level).
    pub crit_cell_v: f32,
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
}

/// The monitor.
#[derive(Clone, Copy, Debug)]
pub struct Monitor {
    v_filt: f32,
    last_t: Option<Timestamp>,
    present_since: Option<Timestamp>,
    cells: u8,
    warn_since: Option<Timestamp>,
    crit_since: Option<Timestamp>,
    warned: bool,
    critical: bool,
    current_a: Option<f32>,
}

impl Default for Monitor {
    fn default() -> Self {
        Self::new()
    }
}

/// Cells counted from a charged-or-partly-used pack voltage.
#[must_use]
pub fn count_cells(v: f32) -> u8 {
    if !v.is_finite() || v < PRESENT_V {
        return 0;
    }
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "finite, positive, clamped below"
    )]
    let n = ((v / DETECT_CELL_MAX_V) as u32).saturating_add(1);
    let n = if matches!(n, 7 | 9 | 11) { n + 1 } else { n };
    u8::try_from(n.min(u32::from(MAX_CELLS))).unwrap_or(MAX_CELLS)
}

impl Monitor {
    /// No battery seen yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            v_filt: f32::NAN,
            last_t: None,
            present_since: None,
            cells: 0,
            warn_since: None,
            crit_since: None,
            warned: false,
            critical: false,
            current_a: None,
        }
    }

    /// Takes this step's samples at step time `t`.
    pub fn update(&mut self, t: Timestamp, samples: &[BatterySample], th: Thresholds) -> Change {
        let mut change = Change::default();
        for s in samples {
            let v = s.voltage_v;
            if !v.is_finite() || v < 0.0 {
                // Not a reading: ignored, as if it had not come.
                continue;
            }
            if v < PRESENT_V {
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
            self.last_t = Some(s.t);
            self.current_a = s.current_a.filter(|a| a.is_finite());
        }
        if self
            .last_t
            .is_some_and(|l| t > l && t.duration_since(l) >= TIMEOUT)
        {
            // The sensor went quiet: unknown, counted again when it is back.
            // The once-per-pack events stay raised.
            self.present_since = None;
            self.cells = 0;
            self.v_filt = f32::NAN;
            self.warn_since = None;
            self.crit_since = None;
        }
        let Some(since) = self.present_since else {
            return change;
        };
        if self.cells == 0 && t >= since && t.duration_since(since) >= SETTLE {
            self.cells = match u8::try_from(th.cells) {
                Ok(n) if n > 0 => n.min(MAX_CELLS),
                _ => count_cells(self.v_filt),
            };
            if self.cells > 0 {
                change.detected = Some((self.cells, self.v_filt));
            }
        }
        if self.cells == 0 {
            return change;
        }
        let n = f32::from(self.cells);
        let warn_v = th.warn_cell_v * n;
        let crit_v = th.crit_cell_v.min(th.warn_cell_v) * n;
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
        cells: 0,
        warn_cell_v: 3.5,
        crit_cell_v: 3.3,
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
    }

    /// 10 Hz samples of `v(ms)` from `from` to `to` ms.
    fn feed(m: &mut Monitor, from: u64, to: u64, v: impl Fn(u64) -> f32) -> Seen {
        let mut seen = Seen::default();
        for ms in (from..to).step_by(100) {
            let c = m.update(at(ms), &[sample(ms, v(ms))], TH);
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
        assert_eq!(count_cells(4.2), 1);
        assert_eq!(count_cells(12.6), 3);
        assert_eq!(count_cells(16.8), 4);
        assert_eq!(count_cells(4.0 * 3.4), 4);
        assert_eq!(count_cells(25.2), 6);
        // 7, 9 and 11 are taken for 8, 10 and 12.
        assert_eq!(count_cells(7.0 * 4.0), 8);
        assert_eq!(count_cells(9.0 * 4.0), 10);
        assert_eq!(count_cells(60.0), MAX_CELLS);
        // The known weakness: a 4S at 3.1 V a cell reads as 3S.
        assert_eq!(count_cells(4.0 * 3.1), 3);
        for bad in [0.0, 1.0, f32::NAN, -3.0, f32::INFINITY] {
            assert_eq!(count_cells(bad), 0, "{bad}");
        }
    }

    #[test]
    fn no_sample_is_no_battery_and_never_low() {
        let mut m = Monitor::new();
        for ms in (0..10_000).step_by(100) {
            assert_eq!(m.update(at(ms), &[], TH), Change::default());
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
    fn bat_cells_overrides_the_count() {
        let mut m = Monitor::new();
        let th = Thresholds { cells: 6, ..TH };
        let mut found = None;
        for ms in (0..1000).step_by(100) {
            found = found.or(m.update(at(ms), &[sample(ms, 16.4)], th).detected);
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
            let _ = m.update(at(ms), &[], TH);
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
}
