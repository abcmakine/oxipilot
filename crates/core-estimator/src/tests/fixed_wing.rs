// SPDX-License-Identifier: BSD-3-Clause
//! A fixed wing flying without GNSS (DL-new): the fixed position without
//! aiding does not hold a moving plane where it was.

use super::*;

/// Level, no GNSS: 3 s on the ground (the zero-speed hint), then off it,
/// 3 s at 5 m/s² north to 15 m/s and `cruise_ms` at that speed. The
/// estimated north speed and the tilt error, rad, at the end.
fn cruise(fixed_wing: bool, cruise_ms: u64) -> (f32, f32) {
    let mut est = Estimator::new(EstimatorConfig {
        fixed_wing,
        ..cfg()
    });
    let mut sc = Scenario::new(Quat::IDENTITY, Vec3::ZERO, Vec3::ZERO, true);
    sc.gnss_off = true;
    est.set_ground_hint(true);
    sc.run(&mut est, 3000);
    est.set_ground_hint(false);
    for _ in 0..3000 {
        sc.step(&mut est, Vec3::ZERO, Vec3::new(5.0, 0.0, 0.0));
    }
    sc.run(&mut est, cruise_ms);
    let st = est.state(sc.t());
    let z = Vec3::new(0.0, 0.0, 1.0);
    let c = st.att.rotate_inv(z).dot(sc.truth.q.rotate_inv(z));
    (st.vel_ned_mps.x, libm::acosf(c.clamp(-1.0, 1.0)))
}

#[test]
fn a_plane_without_gnss_keeps_its_speed_and_its_tilt() {
    let (v, tilt) = cruise(true, 30_000);
    assert!((v - 15.0).abs() < 1.0, "{v} m/s");
    assert!(tilt < 0.01, "{tilt} rad");
}

#[test]
fn a_multirotor_without_gnss_is_still_held_where_it_was() {
    // Unchanged for the multirotor: the loose fixed position takes the
    // speed it cannot see off it (a hover without GNSS is near still).
    let (v, _) = cruise(false, 30_000);
    assert!(v < 12.0, "{v} m/s");
}
