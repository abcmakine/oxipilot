// SPDX-License-Identifier: BSD-3-Clause
use super::airframes::{AIRFRAMES, FLYING_WING, V_TAIL};
use super::*;
use sim_physics::{Quat, step};

const DT: f32 = 1e-3;

/// Level, nose north, flying north at `speed` m/s.
fn flying(speed: f32, alt: f32) -> BodyState {
    BodyState {
        vel_ned_mps: V3::new(speed, 0.0, 0.0),
        ..BodyState::at_altitude(alt)
    }
}

/// The torque the deflections `servos` add to the neutral surfaces' at
/// 12 m/s, level.
fn surface_torque(p: PlaneParams, servos: &[f32]) -> V3 {
    let env = Environment::default();
    let s = flying(12.0, 50.0);
    let neutral = Plane::new(p).update(&[0.0], &[], &s, &env, DT);
    let moved = Plane::new(p).update(&[0.0], servos, &s, &env, DT);
    moved.torque_body_nm - neutral.torque_body_nm
}

fn params_of(a: &'static PlaneAirframe) -> PlaneParams {
    if a.code == FLYING_WING.code {
        PlaneParams::flying_wing_800g()
    } else {
        PlaneParams::trainer_1kg().on(a)
    }
}

#[test]
fn each_surface_moves_the_plane_the_way_its_table_entry_says() {
    for a in &AIRFRAMES {
        let p = params_of(a);
        for (k, def) in a.surfaces.iter().enumerate() {
            let mut servos = [0.0f32; 4];
            servos[k] = 1.0;
            let t = surface_torque(p, &servos);
            for (axis, (want, got)) in [(def.roll, t.x), (def.pitch, t.y), (def.yaw, t.z)]
                .into_iter()
                .enumerate()
            {
                if want == 0.0 {
                    assert!(got.abs() < 1e-6, "{} servo {k} axis {axis}: {got}", a.name);
                } else {
                    assert!(got * want > 0.0, "{} servo {k} axis {axis}: {got}", a.name);
                }
            }
        }
    }
}

#[test]
fn the_left_aileron_down_rolls_right_and_the_elevator_down_pitches_down() {
    let p = PlaneParams::trainer_1kg();
    // Ailerons as a roll-right pair: left down, right up.
    let roll = surface_torque(p, &[1.0, -1.0, 0.0, 0.0]);
    assert!(roll.x > 0.0 && roll.y.abs() < 1e-6 && roll.z.abs() < 1e-6);
    let pitch = surface_torque(p, &[0.0, 0.0, 1.0, 0.0]);
    assert!(pitch.y < 0.0 && pitch.x.abs() < 1e-6);
    let yaw = surface_torque(p, &[0.0, 0.0, 0.0, 1.0]);
    assert!(yaw.z > 0.0 && yaw.x.abs() < 1e-6);
}

#[test]
fn elevons_together_pitch_and_apart_roll() {
    let p = PlaneParams::flying_wing_800g();
    let both_up = surface_torque(p, &[-1.0, -1.0]);
    assert!(both_up.y > 0.0 && both_up.x.abs() < 1e-6, "{both_up:?}");
    let roll_right = surface_torque(p, &[1.0, -1.0]);
    assert!(
        roll_right.x > 0.0 && roll_right.y.abs() < 1e-6,
        "{roll_right:?}"
    );
    assert_eq!(roll_right.z, 0.0, "a flying wing has no yaw control");
}

#[test]
fn a_v_tail_pair_pitches_together_and_yaws_apart() {
    let p = PlaneParams::trainer_1kg().on(&V_TAIL);
    let up = surface_torque(p, &[0.0, 0.0, -1.0, -1.0]);
    assert!(up.y > 0.0 && up.z.abs() < 1e-6, "{up:?}");
    let right = surface_torque(p, &[0.0, 0.0, -1.0, 1.0]);
    assert!(right.z > 0.0 && right.y.abs() < 1e-6, "{right:?}");
}

#[test]
fn surface_moments_grow_with_the_dynamic_pressure() {
    let p = PlaneParams::trainer_1kg();
    let env = Environment::default();
    let at = |speed: f32| {
        let s = flying(speed, 50.0);
        let n = Plane::new(p).update(&[0.0], &[], &s, &env, DT);
        let m = Plane::new(p).update(&[0.0], &[0.0, 0.0, 1.0], &s, &env, DT);
        m.torque_body_nm.y - n.torque_body_nm.y
    };
    let (slow, fast) = (at(10.0), at(20.0));
    assert!((fast / slow - 4.0).abs() < 1e-3, "{slow} {fast}");
    assert_eq!(at(0.0), 0.0, "no air, no control moment");
}

#[test]
fn lift_rises_to_the_stall_angle_and_falls_beyond_it() {
    for p in [PlaneParams::trainer_1kg(), PlaneParams::flying_wing_800g()] {
        let s = p.alpha_stall_rad;
        let below = p.lift_coefficient(s - 0.05);
        let peak = p.lift_coefficient(s);
        let past = p.lift_coefficient(s + 0.05);
        let deep = p.lift_coefficient(s + p.stall_drop_rad);
        assert!(below < peak, "linear up to the stall");
        assert!(past < peak && deep < past, "{peak} {past} {deep}");
        // The negative side stalls too.
        assert!(p.lift_coefficient(-s - 0.1) > p.lift_coefficient(-s));
        // And the drag rises past it while the lift falls.
        assert!(p.drag_coefficient(s + 0.1) > p.drag_coefficient(s));
    }
}

#[test]
fn thrust_falls_with_airspeed_to_nothing_at_the_pitch_speed() {
    let mut plane = Plane::new(PlaneParams::trainer_1kg());
    let env = Environment::default();
    let s = flying(0.0, 50.0);
    for _ in 0..2000 {
        plane.update(&[1.0], &[], &s, &env, DT);
    }
    let still = plane.thrust_n(0.0);
    let cruise = plane.thrust_n(12.0);
    let pitch = plane.thrust_n(plane.params.prop_pitch_speed_mps);
    assert!((still - 8.0).abs() < 0.01, "{still}");
    assert!(cruise < still && cruise > 0.0);
    assert_eq!(pitch, 0.0);
    assert_eq!(plane.thrust_n(40.0), 0.0, "never negative");
}

#[test]
fn nan_and_out_of_range_commands_do_not_reach_the_air() {
    let p = PlaneParams::trainer_1kg();
    let env = Environment::default();
    let s = flying(12.0, 50.0);
    let clipped = Plane::new(p).update(&[f32::NAN], &[5.0, f32::NAN], &s, &env, DT);
    let plain = Plane::new(p).update(&[0.0], &[1.0, 0.0], &s, &env, DT);
    assert_eq!(clipped, plain);
}

/// Glides with the surfaces neutral and the motor off from `speed` for
/// `secs`; returns the state.
fn glide(p: PlaneParams, speed: f32, secs: f32) -> BodyState {
    let env = Environment::default();
    let mut plane = Plane::new(p);
    let mut s = flying(speed, 500.0);
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a few seconds"
    )]
    let steps = (secs / DT) as usize;
    for _ in 0..steps {
        let w = plane.update(&[0.0], &[], &s, &env, DT);
        step(&mut s, &plane.body_params(), &env, &w, DT);
    }
    s
}

fn euler(q: Quat) -> (f32, f32) {
    let roll = libm::atan2f(
        2.0 * (q.w * q.x + q.y * q.z),
        1.0 - 2.0 * (q.x * q.x + q.y * q.y),
    );
    let pitch = libm::asinf((2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0));
    (roll, pitch)
}

#[test]
fn neutral_surfaces_settle_into_a_steady_glide() {
    for p in [PlaneParams::trainer_1kg(), PlaneParams::flying_wing_800g()] {
        let s = glide(p, 12.0, 60.0);
        let air = air_data(&s, &Environment::default());
        let (roll, _) = euler(s.att);
        // Settled: the angle of attack below the stall, wings level, a
        // sink of a glider, not a dive.
        assert!(
            air.alpha_rad > 0.0 && air.alpha_rad < p.alpha_stall_rad,
            "{air:?}"
        );
        assert!(roll.abs() < 0.05, "roll {roll}");
        let sink = s.vel_ned_mps.z;
        let ground = s.vel_ned_mps.x.hypot(s.vel_ned_mps.y);
        assert!(sink > 0.3 && sink < 2.5, "sink {sink}");
        assert!(ground / sink > 5.0, "glide ratio {}", ground / sink);
        assert!(s.omega_body_rps.norm() < 0.01, "{:?}", s.omega_body_rps);
    }
}
