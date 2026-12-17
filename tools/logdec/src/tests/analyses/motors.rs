// SPDX-License-Identifier: BSD-3-Clause
//! Motor outputs: yaw split and saturation.

use super::*;

#[test]
fn a_yaw_split_is_read_as_yaw_and_a_motor_at_full_as_saturated() {
    let mut log = Vec::new();
    let mut b = vec![0u8; oxi_log::RECOMMENDED_BUF];
    write_header_frames(&replay_header(), &mut b, |f| log.extend_from_slice(f)).unwrap();
    // Quad X spin signs +, +, -, -: a yaw split of 0.05 per motor; every
    // motor at full for a quarter of the samples (a punch-out).
    for k in 0..400u64 {
        let mut o = Outputs::default();
        o.state.t = Timestamp::from_micros(k * 1000);
        o.mode = FlightMode::Stabilize;
        o.actuators.motor_count = 4;
        o.actuators.motors[..4].copy_from_slice(&[0.55, 0.55, 0.45, 0.45]);
        if k % 4 == 0 {
            o.actuators.motors[..4].copy_from_slice(&[1.0; 4]);
        }
        let n = write_outputs(&o, &mut b).unwrap();
        log.extend_from_slice(&b[..n]);
    }
    let d = decode(&log);
    let w = analysis::window(&d, None, None);
    let m = analysis::motors::analyse(&d, &w).unwrap();
    assert_eq!(m.samples, 400);
    for motor in &m.motors {
        assert!((motor.at_upper - 0.25).abs() < 1e-9, "{motor:?}");
        assert!(motor.at_lower.abs() < 1e-12);
    }
    assert!((m.motors[1].mean - (0.75 * 0.55 + 0.25)).abs() < 1e-6);
    // All of the difference is yaw: 0.05 per motor in three samples of four.
    assert!(
        (m.mean_split[2] - 0.75 * 0.05).abs() < 1e-6,
        "{:?}",
        m.mean_split
    );
    assert!(m.share[2] > 0.999, "{:?}", m.share);
    assert!(m.mean_split[0].abs() < 1e-9 && m.mean_split[1].abs() < 1e-9);
    let text = analysis::motors::report(&m);
    assert!(text.contains("yaw"), "{text}");
}

#[test]
fn the_bench_yaw_cycle_is_all_yaw_on_the_motors() {
    let log = bench_yaw_cycle();
    for (name, d) in both_logs(&log) {
        let m = analysis::motors::analyse(&d, &analysis::window(&d, None, None)).unwrap();
        assert!(m.share[2] > 0.95, "{name}: {:?}", m.share);
        assert_eq!(m.motors.len(), 4);
    }
}

// ------------------------------------------------- normal-mode copy, schema
