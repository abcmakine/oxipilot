// SPDX-License-Identifier: BSD-3-Clause
//! What the analysis reads: normal-mode copies, newer schemas, given windows.

use super::*;

#[test]
fn the_normal_mode_copy_keeps_the_firmware_rates() {
    let f = flights::hover();
    let d = decode(&thin::thin_to_normal(&f.log));
    assert_eq!(d.log_mode(), Some(1));
    let w = analysis::window(&d, None, None);
    let g = analysis::gyro(&d, &w);
    assert!((g.median_dt().unwrap() - 0.004).abs() < 1e-9);
    let (_, gaps) = gaps(
        &d.outputs
            .iter()
            .filter(|o| o.is_armed())
            .map(|o| o.state.t)
            .collect::<Vec<_>>(),
    );
    assert!(gaps.is_empty());
    let rc_dt: Vec<u64> =
        d.rc.windows(2)
            .map(|p| p[1].t.as_micros() - p[0].t.as_micros())
            .collect();
    // The 100-step pace, or a stick that moved, at least RC_CHANGE_GAP_MS
    // after the last frame (the take-off's stick change falls wherever the
    // climb to 3 m ends: HL2's ground-effect expectation moved it).
    let gap_us = u64::from(oxi_log::pace::RC_CHANGE_GAP_MS) * 1000;
    assert!(rc_dt.iter().all(|dt| *dt >= gap_us), "{rc_dt:?}");
    assert!(
        rc_dt.iter().filter(|dt| **dt < 100_000).count() <= 2,
        "{rc_dt:?}"
    );
    assert!(d.gnss.is_empty() && d.mag.is_empty());
    assert_eq!(d.counts.unknown, 0);
}

#[test]
fn a_record_kind_of_a_newer_schema_does_not_stop_the_analysis() {
    let mut log = bench_yaw_cycle();
    // A frame of an unknown kind (a battery sample, say) in the middle.
    let payload = [1u8, 2, 3, 4, 5, 6];
    let mut frame = vec![0xA5, 0x4C, 99, 6, 0];
    frame.extend_from_slice(&payload);
    let crc = oxi_log::crc32(&frame[2..]);
    frame.extend_from_slice(&crc.to_le_bytes());
    let at = log.len() / 2;
    // Insert between frames: after the frame that ends nearest `at`.
    let cut = oxi_log::Frames::new(&log)
        .map(|fr| fr.payload.as_ptr() as usize - log.as_ptr() as usize + fr.payload.len() + 4)
        .find(|end| *end >= at)
        .unwrap();
    log.splice(cut..cut, frame);
    let d = decode(&log);
    assert_eq!(d.counts.unknown, 1);
    assert_eq!(d.counts.corrupt_bytes, 0);
    let w = analysis::window(&d, None, None);
    let o = oscillation::detect(&d, &w, oscillation::Settings::default()).unwrap();
    assert_eq!(o.findings.len(), 1);
    // The normal-mode copy carries it along.
    assert_eq!(decode(&thin::thin_to_normal(&log)).counts.unknown, 1);
}

#[test]
fn a_given_window_overrides_the_armed_part() {
    let d = decode(&bench_yaw_cycle());
    let w = analysis::window(&d, None, None);
    assert!(
        (w.from_s - 5.0).abs() < 0.01 && (w.to_s - 11.5).abs() < 0.01,
        "{w:?}"
    );
    let g = analysis::window(&d, Some(7.0), Some(9.0));
    assert_eq!(
        g,
        Window {
            from_s: 7.0,
            to_s: 9.0,
            source: WindowSource::Given
        }
    );
}
