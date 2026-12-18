// SPDX-License-Identifier: BSD-3-Clause
//! E3 resets: a heading reset turns the velocity, an origin set keeps the
//! estimate in place, the velocity reset after 7 s, every state set starts
//! GNSS.

use super::*;

#[test]
fn a_heading_reset_turns_the_velocity_and_the_output_follows_it() {
    let mut r = Rig::started();
    r.vel = Vec3::new(2.0, 0.0, 0.0);
    r.run(3.0);
    r.gnss_off = true;
    let yaw0 = r.f.output().q.to_euler().z;
    r.f.align_yaw(0.5, 0.01);
    // Taken at the next period, reported with its correction.
    r.run(0.03);
    let st = r.f.status();
    assert!(
        (st.resets.yaw_last_rad - 0.5).abs() < 0.05,
        "{:?}",
        st.resets
    );
    let yaw = r.f.output().q.to_euler().z;
    assert!((wrap_pi(yaw - yaw0) - 0.5).abs() < 0.05, "{yaw} {yaw0}");
    // The velocity turned by the same angle.
    let v = r.f.output().vel_ned_mps;
    let ang = libm::atan2f(v.y, v.x);
    assert!((ang - 0.5).abs() < 0.1, "{v:?}");
}

#[test]
fn an_origin_set_while_the_position_is_valid_keeps_the_estimate_in_place() {
    let p = Vec3::new(12.0, -7.0, -3.0);
    let o = origin_at(LAT0, LON0, ALT0_MM, p);
    let back = o.to_ned(LAT0, LON0, ALT0_MM);
    assert!((back - p).max_abs() < 0.02, "{back:?}");
    // Longitude wrap.
    let o = origin_at(0, 1_799_999_999, 0, Vec3::new(0.0, -30.0, 0.0));
    let back = o.to_ned(0, 1_799_999_999, 0);
    assert!((back.y + 30.0).abs() < 0.05, "{back:?}");
}

#[test]
fn the_velocity_reset_after_seven_seconds_is_reported() {
    let mut r = Rig::started();
    let c0 = r.f.status().resets.vel_ne_count;
    r.gnss_vel_offset = Vec3::new(4.0, 0.0, 0.0);
    r.run(6.5);
    assert_eq!(r.f.status().resets.vel_ne_count, c0);
    r.run(1.0);
    let st = r.f.status().resets;
    assert!(st.vel_ne_count > c0, "{st:?}");
    assert!((st.vel_ne_last_mps[0] - 4.0).abs() < 0.5, "{st:?}");
    let _ = VEL;
}

#[test]
fn every_state_set_starts_gnss() {
    fn one<const N: usize>() {
        let mut f: Ekf<N> = Ekf::new(Config::EKF2);
        let mut t = 0u64;
        let mut given = false;
        for k in 1..=13_000u64 {
            t += IMU_US;
            f.on_imu(&crate::ekf::imu::ImuInput {
                t_us: t,
                dt_s: 1e-3,
                gyro_rps: Vec3::ZERO,
                accel_mps2: Vec3::new(0.0, 0.0, -GRAVITY_MPS2),
                accel_clip: [false; 3],
            });
            if k.is_multiple_of(20) {
                f.push_baro(t, isa_pa(0.0));
            }
            if k.is_multiple_of(100) {
                let _ = f.push_gnss(&good(t), GROUND);
            }
            if !given && f.correction.status.initialised {
                f.align_yaw(0.0, 0.01);
                given = true;
            }
            let _ = f.run_delayed_unit();
        }
        let s = f.status().delayed;
        assert!(
            s.gnss_pos && s.gnss_vel && s.horizontal_position_valid,
            "N={N}: {s:?}"
        );
    }
    one::<24>();
    one::<22>();
    one::<18>();
    one::<16>();
}
