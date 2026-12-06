// SPDX-License-Identifier: BSD-3-Clause
//! The estimate as the step sees it: a GNSS position reset, the
//! barometer on the ground, the height before an estimate exists.

extern crate std;

use super::tests::{ap, idle_disarm_after_5_s, imu, rc8, run_still, t};
use super::*;
use core_types::{RcInput, SensorId, Vec3};

#[test]
fn a_gnss_position_reset_produces_one_event_and_no_restart() {
    let mut a = ap();
    let (divergences, o) = run_still(&mut a, 0, 3000, 0.0);
    assert_eq!(divergences, 0);
    assert!(o.state.flags.supports_position_control());
    // GNSS drifts 1 km and stays there: the gate rejects, after 7 s (PX4's
    // reset time, ADR-0037) the filter is reset to GNSS and this is
    // reported as a single `PositionReset` (no restart).
    let (divergences, o) = run_still(&mut a, 3000, 8000, 1000.0);
    assert_eq!(divergences, 1);
    assert_eq!(a.estimator.restarts(), 0);
    assert!((o.state.pos_ned_m.x - 1000.0).abs() < 5.0);
    assert!(o.state.is_finite());
}

/// A desk step as `desk_step`, with the barometer reading `pressure_pa`.
fn desk_step_at(a: &mut Autopilot, k: u64, r: RcInput, pressure_pa: f32) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::ZERO);
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa,
        temp_c: 25.0,
    }];
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            baro: if k.is_multiple_of(20) { &b } else { &[] },
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

#[test]
fn a_drifting_barometer_does_not_lift_a_disarmed_vehicle_off_the_ground() {
    // Bench 2026-11-18: the board on the desk read +1.5 m seven minutes
    // after power-up. Disarmed, the ground is the reference.
    let mut a = Autopilot::new(Config::sitl());
    let idle = rc8(1000, 1000, 1000);
    let mut o = Outputs::default();
    for k in 0..1500 {
        o = desk_step_at(&mut a, k, idle, 90_000.0);
    }
    assert!(o.height_m.abs() < 0.05, "{}", o.height_m);
    // 30 Pa lower over 15 s: about 3 m of apparent climb.
    for k in 1500..16_500 {
        let p = 90_000.0 - 30.0 * (k - 1500) as f32 / 15_000.0;
        o = desk_step_at(&mut a, k, idle, p);
    }
    assert!(o.state.altitude_m() > 2.0, "{}", o.state.altitude_m());
    assert!(o.height_m.abs() < 0.05, "{}", o.height_m);

    // Armed, the reference stays: a further change shows as height.
    let _ = desk_step_at(&mut a, 16_500, rc8(1000, 2000, 1000), 89_970.0);
    idle_disarm_after_5_s(&mut a);
    assert_eq!(a.mode(), FlightMode::Stabilize);
    for k in 16_501..21_500 {
        let p = 89_970.0 - 10.0 * (k - 16_500) as f32 / 5000.0;
        o = desk_step_at(&mut a, k, rc8(1000, 2000, 1000), p);
    }
    assert!(o.height_m > 0.5, "{}", o.height_m);
}

#[test]
fn the_height_is_zero_and_flagged_invalid_before_the_estimate_has_one() {
    let mut a = ap();
    let o = a.step(t(0), &Inputs::empty());
    assert!(!o.state.flags.vertical_valid);
    assert_eq!(o.height_m, 0.0);
}
