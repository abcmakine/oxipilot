// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the battery monitor.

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
