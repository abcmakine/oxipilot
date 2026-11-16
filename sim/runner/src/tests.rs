// SPDX-License-Identifier: GPL-3.0-or-later
//! End-to-end SITL tests: physics + sensors + core.
//!
//! Since the core has not armed yet, the meaningful end-to-end scenario is free
//! fall: the motors do not spin, the vehicle falls and lands. This test checks
//! that physics, the sensor model, the type conversion and the `step()` chain work correctly together
//! against an analytic result.

use super::*;

fn fall(alt: f32, duration: f32, seed: u64) -> SimConfig {
    SimConfig {
        duration_s: duration,
        initial_alt_m: alt,
        seed,
        ..SimConfig::default()
    }
}

#[test]
fn free_fall_lands_at_the_analytic_time() {
    let s = Sim::new(fall(10.0, 3.0, 1)).run();
    let (t, v) = s.touchdown.expect("did not land");
    // Without drag: √(2h/g) = 1.428 s, √(2gh) = 14.0 m/s. Linear drag
    // (0.1 N/(m/s), 2 kg) delays the landing slightly and slows it down.
    assert!((1.42..1.50).contains(&t), "landing time {t}");
    assert!((13.0..14.05).contains(&v), "impact speed {v}");
    assert!((s.max_alt_m - 10.0).abs() < 1e-3);
}

#[test]
fn imu_measures_weightlessness_in_fall_and_gravity_on_the_ground() {
    let mut sim = Sim::new(fall(10.0, 3.0, 2));
    let (mut fall_max, mut ground) = (0.0f32, Vec::new());
    sim.run_with(|r| {
        let Some(imu) = r.imu else { return };
        let t = r.t_us as f32 * 1e-6;
        let a = imu.accel_mps2;
        let n = (a.x * a.x + a.y * a.y + a.z * a.z).sqrt();
        if (0.2..1.2).contains(&t) {
            fall_max = fall_max.max(n);
        }
        if t > 2.0 {
            ground.push(a.z);
        }
    });
    // In the fall: drag (≤0.7 m/s²) + bias (~0.1) + noise.
    assert!(fall_max < 1.0, "acceleration norm in free fall {fall_max}");
    let mean = ground.iter().sum::<f32>() / ground.len() as f32;
    assert!(
        (mean + 9.81).abs() < 0.2,
        "z acceleration on the ground {mean}"
    );
}

#[test]
fn motors_do_not_spin_and_no_events_while_disarmed() {
    let mut sim = Sim::new(fall(5.0, 2.0, 3));
    let s = sim.run();
    assert_eq!(s.max_motor_cmd, 0.0);
    assert!(sim.vehicle().motor_speeds().iter().all(|v| *v == 0.0));
    // Plausible sensor samples must not be rejected; no command was given either.
    assert_eq!(s.events, [0, 0, 0], "unexpected event: {:?}", s.events);
    assert_eq!(s.dropped_events, 0);
}

#[test]
fn the_core_receives_the_right_number_of_samples() {
    let s = Sim::new(fall(0.0, 2.0, 4)).run();
    assert_eq!(s.samples, [2000, 100, 20, 200]);
    assert_eq!(s.steps, 2000);
}

#[test]
fn same_seed_same_run_different_seed_different_noise() {
    let trace = |seed| {
        let mut sim = Sim::new(fall(10.0, 0.5, seed));
        let mut v = Vec::new();
        sim.run_with(|r| v.push((r.imu, r.outputs, r.truth)));
        v
    };
    let (a, b) = (trace(21), trace(21));
    assert_eq!(a.len(), b.len());
    for (i, (x, y)) in a.iter().zip(&b).enumerate() {
        assert_eq!(x, y, "step {i}");
    }
    let c = trace(22);
    assert_ne!(
        a[10].0, c[10].0,
        "a different seed must give different IMU noise"
    );
    // The true state is independent of the seed (the motors do not spin).
    assert_eq!(a.last().map(|r| r.2), c.last().map(|r| r.2));
}

#[test]
fn imu_fault_delivers_no_samples_to_the_core() {
    let mut sim = Sim::new(fall(0.0, 1.0, 5));
    sim.sensors_mut().imu.cfg.common.enabled = false;
    let s = sim.run();
    assert_eq!(s.samples[0], 0);
    assert_eq!(s.samples[1], 50, "other sensors must be unaffected");
}
