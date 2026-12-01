// SPDX-License-Identifier: BSD-3-Clause
//! The plane's mixing (ADR-0052 section 3 item 4): roll, pitch and yaw
//! demands and a throttle to actuator commands through the allocation's
//! inverse of the airframe table's effectiveness, with no code per
//! airframe. Saturation gives in a fixed order: thrust first, then roll,
//! then pitch, then yaw each take what room the ones before left.

use core_allocation::Mixer;
use core_types::{ActuatorSet, SaturationFlags};
use core_vehicle::{Airframe, Axis, MAX_ALLOC_ACTUATORS};

/// The demands: roll, pitch, yaw in `[-1, 1]` (1: the airframe's full
/// authority about that axis) and the throttle in `[0, 1]`.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub(crate) struct Demand {
    /// Roll, right wing down positive.
    pub roll: f32,
    /// Pitch, nose up positive.
    pub pitch: f32,
    /// Yaw, nose right positive.
    pub yaw: f32,
    /// Throttle.
    pub throttle: f32,
}

/// A finite value inside `lo..=hi`; a non-finite one is 0.
fn finite(v: f32, lo: f32, hi: f32) -> f32 {
    if v.is_finite() { v.clamp(lo, hi) } else { 0.0 }
}

/// The actuator commands of `d` on `airframe` with its `mixer` (built from
/// the airframe's effectiveness): motors in `0..=1`, surfaces in `-1..=1`,
/// every actuator of the airframe written.
pub(crate) fn mix(mixer: &Mixer, airframe: &Airframe, d: Demand) -> ActuatorSet {
    let n = airframe.actuators.len().min(MAX_ALLOC_ACTUATORS);
    let mut lo = [0.0f32; MAX_ALLOC_ACTUATORS];
    let hi = [1.0f32; MAX_ALLOC_ACTUATORS];
    for (j, l) in lo.iter_mut().enumerate().take(n) {
        if airframe.slot(j).is_some_and(|(motor, _)| !motor) {
            *l = -1.0;
        }
    }
    let mut v = [0.0f32; MAX_ALLOC_ACTUATORS];
    let mut sat = SaturationFlags::default();
    let axes = [
        (Axis::ForceX, finite(d.throttle, 0.0, 1.0)),
        (Axis::Roll, finite(d.roll, -1.0, 1.0)),
        (Axis::Pitch, finite(d.pitch, -1.0, 1.0)),
        (Axis::Yaw, finite(d.yaw, -1.0, 1.0)),
    ];
    for (axis, demand) in axes {
        // The share of this axis each actuator still has room for.
        let mut k = 1.0f32;
        for j in 0..n {
            let c = mixer.mix(j, axis) * demand;
            let room = if c > 0.0 {
                (hi[j] - v[j]) / c
            } else if c < 0.0 {
                (lo[j] - v[j]) / c
            } else {
                continue;
            };
            k = k.min(room.max(0.0));
        }
        if k < 1.0 {
            match axis {
                Axis::Roll => sat.roll = true,
                Axis::Pitch => sat.pitch = true,
                Axis::Yaw => sat.yaw = true,
                Axis::ForceX | Axis::ForceY | Axis::ForceZ => sat.thrust_upper = true,
            }
        }
        for (j, x) in v.iter_mut().enumerate().take(n) {
            *x = (*x + k * mixer.mix(j, axis) * demand).clamp(lo[j], hi[j]);
        }
    }
    let mut out = ActuatorSet::disarmed();
    for (j, &value) in v.iter().enumerate().take(n) {
        match airframe.slot(j) {
            Some((true, k)) => out.set_motor(k, value),
            Some((false, k)) => out.set_servo(k, value),
            None => {}
        }
    }
    out.saturation = sat;
    out
}

#[cfg(test)]
mod tests {
    use core_vehicle::airframe::{AIRFRAMES, CONVENTIONAL, FLYING_WING, V_TAIL};

    use super::*;

    fn run(a: &Airframe, d: Demand) -> ActuatorSet {
        mix(&Mixer::new(&a.effectiveness()).unwrap(), a, d)
    }

    /// Roll, pitch, yaw and thrust the commands `s` produce on `a`.
    fn effect(a: &Airframe, s: &ActuatorSet) -> [f32; 4] {
        let mut t = [0.0f32; MAX_ALLOC_ACTUATORS];
        for (j, x) in t.iter_mut().enumerate().take(a.actuators.len()) {
            *x = match a.slot(j) {
                Some((true, k)) => s.motors[k],
                Some((false, k)) => s.servos[k],
                None => 0.0,
            };
        }
        let r = a.effectiveness().apply(&t);
        [
            r[Axis::Roll.row()],
            r[Axis::Pitch.row()],
            r[Axis::Yaw.row()],
            r[Axis::ForceX.row()],
        ]
    }

    #[test]
    fn every_airframe_of_the_table_builds_a_mixer() {
        for a in &AIRFRAMES {
            assert!(Mixer::new(&a.effectiveness()).is_ok(), "{}", a.name);
        }
    }

    #[test]
    fn a_pure_demand_moves_only_its_axis_on_every_airframe() {
        for a in &AIRFRAMES {
            let axes: &[usize] = if a.has_yaw() { &[0, 1, 2] } else { &[0, 1] };
            for &i in axes {
                for sign in [1.0, -1.0] {
                    let mut d = Demand::default();
                    match i {
                        0 => d.roll = 0.3 * sign,
                        1 => d.pitch = 0.3 * sign,
                        _ => d.yaw = 0.3 * sign,
                    }
                    let e = effect(a, &run(a, d));
                    for (k, &x) in e.iter().enumerate() {
                        if k == i {
                            assert!(x * sign > 0.0, "{} axis {i}: {e:?}", a.name);
                        } else {
                            assert!(x.abs() < 1e-5, "{} axis {i} moved {k}: {e:?}", a.name);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn full_roll_is_full_aileron_and_the_throttle_drives_the_motor() {
        let s = run(
            &CONVENTIONAL,
            Demand {
                roll: 1.0,
                throttle: 0.6,
                ..Demand::default()
            },
        );
        assert_eq!(s.motors[0], 0.6);
        assert!((s.servos[0] - 1.0).abs() < 1e-6 && (s.servos[1] + 1.0).abs() < 1e-6);
        assert_eq!((s.servos[2], s.servos[3]), (0.0, 0.0));
        assert_eq!((s.motor_count, s.servo_count), (1, 4));
    }

    #[test]
    fn roll_keeps_its_room_when_an_elevon_saturates() {
        // Full roll and full pitch ask an elevon for 2: roll is served,
        // pitch gets what is left, and the pitch saturation is reported.
        let d = Demand {
            roll: 1.0,
            pitch: 1.0,
            ..Demand::default()
        };
        let s = run(&FLYING_WING, d);
        assert!(s.servos[..2].iter().all(|v| v.abs() <= 1.0));
        let [roll, ..] = effect(&FLYING_WING, &s);
        assert!((roll - 1.0).abs() < 1e-5, "{roll}");
        assert!(s.saturation.pitch && !s.saturation.roll);
    }

    #[test]
    fn a_non_finite_demand_is_no_demand() {
        let s = run(
            &V_TAIL,
            Demand {
                roll: f32::NAN,
                pitch: f32::INFINITY,
                yaw: 0.0,
                throttle: f32::NAN,
            },
        );
        assert!(s.servos.iter().chain(&s.motors).all(|v| *v == 0.0));
    }
}
