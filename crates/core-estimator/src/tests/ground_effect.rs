// SPDX-License-Identifier: BSD-3-Clause
//! Rotor wash on the barometer near the ground is not followed while
//! ground effect is expected.

use super::*;

/// Still and level, IMU at 1 kHz, a barometer at 50 Hz; on the ground (the
/// zero-speed hint) for 3 s, then off it with the barometer reading `low_m`
/// below the start for `n` ms, ground effect `expected` meanwhile. The
/// height estimate at the end, m above the start.
fn baro_low(expected: bool, low_m: f32, n: u64) -> f32 {
    let mut est = Estimator::new(cfg());
    let p = |h: f32| 101_325.0 * libm::powf(1.0 - 2.255_77e-5 * h, 5.255_88);
    let mut start = 0.0;
    let mut height = 0.0;
    for k in 0..(3000 + n) {
        let t = Timestamp::from_micros(k * DT_US);
        let imu = [ImuSample {
            t,
            id: SensorId(0),
            gyro_rps: Vec3::ZERO,
            accel_mps2: Vec3::new(0.0, 0.0, -G),
            temp_c: 25.0,
            gyro_clipped: false,
            accel_clipped: false,
        }];
        let h = if k < 3000 { 0.0 } else { -low_m };
        let baro = [BaroSample {
            t,
            id: SensorId(0),
            pressure_pa: p(100.0 + h),
            temp_c: 25.0,
        }];
        est.set_ground_hint(k < 3000);
        est.set_ground_effect(expected && k >= 3000);
        let input = Inputs {
            imu: &imu,
            baro: if k % 20 == 0 { &baro } else { &[] },
            ..Inputs::empty()
        };
        let _ = est.update(t, &input);
        height = est.state(t).altitude_m();
        if k == 2999 {
            start = height;
        }
    }
    height - start
}

#[test]
fn rotor_wash_on_the_barometer_is_not_followed_while_ground_effect_is_expected() {
    // 2 m low for 3 s (the bench's prop wash): followed without the hint...
    let free = baro_low(false, 2.0, 3000);
    assert!(free < -1.0, "free {free}");
    // ...held inside the 4 m dead zone with it.
    let held = baro_low(true, 2.0, 3000);
    assert!(held.abs() < 0.2, "held {held}");
    // Beyond the dead zone it is believed again (only the part beyond it
    // drives the estimate; the speed that builds keeps it going inside
    // the zone, where nothing corrects it).
    let beyond = baro_low(true, 6.0, 3000);
    assert!(beyond < -1.0 && beyond > -5.5, "beyond {beyond}");
    // Reading high is always believed.
    let high = baro_low(true, -1.0, 3000);
    assert!(high > 0.5, "high {high}");
}
