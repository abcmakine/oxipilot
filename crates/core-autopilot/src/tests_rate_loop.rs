// SPDX-License-Identifier: BSD-3-Clause
//! The rate loop on the desk at the `step()` contract: the mixer from the
//! frame, airmode and launch control, the yaw stick and a turned airframe,
//! the heading modes.

extern crate std;

use super::tests::{
    cmd, desk_step, flying_in, flying_with_position, imu, on_the_desk, rc_gnss_step, rc_step, rc8,
    set_param, t,
};
use super::*;
use core_types::{ParamId, ParamValue, RcInput, SensorId, Vec3};

#[test]
fn the_mixer_comes_from_the_frame_alone_not_the_model_numbers() {
    // Zero arm length in the vehicle model: the control path takes only the
    // frame and the spin (ADR-0030), so the mixer is the frame's.
    let mut cfg = Config::sitl();
    let mut p = MultirotorParams::quad_x_2kg();
    p.arm_m = 0.0;
    cfg.vehicle = Vehicle::Multirotor(p);
    let a = Autopilot::new(cfg);
    assert!(a.mixer.is_ok());
    assert!((a.authority.x - 2.0).abs() < 1e-4, "{:?}", a.authority);
    assert!((a.authority.z - 4.0).abs() < 1e-4, "{:?}", a.authority);
}

/// Motor spread (highest minus lowest command) after a full roll stick at
/// a low throttle in Manual, with `AIRMODE` = `mode`.
fn roll_spread_with_airmode(mode: i32) -> f32 {
    let mut a = flying_in(FlightMode::Manual);
    assert!(
        a.params
            .set(&ParamId::from_name("AIRMODE"), ParamValue::I32(mode), false)
            .is_ok()
    );
    let mut r = rc8(1030, 2000, 1000);
    r.channels[0] = 2000;
    let mut o = Outputs::default();
    for k in 503..520 {
        o = rc_step(&mut a, k, r);
    }
    let m = o.actuators.active_motors();
    let hi = m.iter().fold(0.0f32, |h, v| h.max(*v));
    let lo = m.iter().fold(1.0f32, |l, v| l.min(*v));
    hi - lo
}

#[test]
fn the_airmode_parameter_decides_whether_thrust_rises_for_roll() {
    // Near idle the default (1) raises the thrust to give the roll; 0
    // keeps the thrust and gives less roll.
    let on = roll_spread_with_airmode(1);
    let off = roll_spread_with_airmode(0);
    assert!(on > 0.1, "{on}");
    assert!(off < 0.5 * on, "{off} vs {on}");
}

/// Full right roll at `throttle_us` for `ms` steps: the command difference
/// between the left (rear left 1, front left 2) and right (front right 0,
/// rear right 3) motors after the first step and after the last.
fn desk_roll(a: &mut Autopilot, throttle_us: u16, ms: u64) -> (f32, f32) {
    let mut r = rc8(throttle_us, 2000, 1000);
    r.channels[0] = 2000;
    let side = |o: &Outputs| {
        let m = o.actuators.motors;
        0.5 * (m[1] + m[2]) - 0.5 * (m[0] + m[3])
    };
    let first = side(&desk_step(a, 1502, r));
    let mut last = first;
    for k in 1503..1502 + ms {
        last = side(&desk_step(a, k, r));
    }
    (first, last)
}

#[test]
fn on_the_bench_a_roll_stick_moves_the_motors_at_low_throttle() {
    for thr in [1050, 1300] {
        let mut a = on_the_desk(true);
        // At the bottom of the throttle only airmode leaves room for a
        // roll difference (PX4 MC_AIRMODE 0 lowers the thrust only).
        set_param(&mut a, "AIRMODE", ParamValue::I32(1));
        let (first, last) = desk_roll(&mut a, thr, 1000);
        assert!(a.landed, "{thr}: still on the ground");
        assert!(first > 0.05 && last > 0.05, "{thr}: {first} {last}");
        assert!(
            a.last_actuators
                .active_motors()
                .iter()
                .all(|m| *m <= BENCH_MOTOR_MAX),
            "{thr}: the bench cap stays"
        );
    }
}

#[test]
fn on_the_bench_the_roll_difference_does_not_shrink_and_the_gain_stays() {
    let mut a = on_the_desk(true);
    let (first, last) = desk_roll(&mut a, 1400, 3000);
    assert!(first > 0.05, "{first}");
    assert!(last >= 0.9 * first, "{first} -> {last}");
    assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT);
}

#[test]
fn off_the_bench_the_hover_thrust_is_not_learned_on_the_ground() {
    // Above take-off thrust the vehicle counts as flying, but the hover
    // estimate waits until it is 1 m above where it stood (PX4's rule):
    // on the desk the accelerometer reads 1 g for any thrust.
    let mut a = on_the_desk(false);
    let _ = desk_roll(&mut a, 1500, 2000);
    assert!(!a.landed);
    assert_eq!(a.hover_thrust(), params::THR_HOVER_DEFAULT);
}

/// Every active motor at the idle command.
fn all_at_idle(a: &Autopilot) -> bool {
    let idle = motor_idle(&a.params);
    a.last_actuators
        .active_motors()
        .iter()
        .all(|m| (*m - idle).abs() < 1e-4)
}

#[test]
fn with_launch_control_0_airmode_raises_no_motor_while_landed_with_a_held_stick_error() {
    let mut a = on_the_desk(false);
    set_param(&mut a, "LAUNCH_CTL", ParamValue::Bool(false));
    let (first, last) = desk_roll(&mut a, 1000, 1000);
    assert!(a.landed);
    assert!(first.abs() < 1e-4 && last.abs() < 1e-4, "{first} {last}");
    assert!(all_at_idle(&a), "{:?}", a.last_actuators.active_motors());
}

#[test]
fn with_launch_control_1_a_held_stick_leans_through_p_and_d_and_centring_returns_to_idle() {
    let mut a = on_the_desk(false);
    let (first, last) = desk_roll(&mut a, 1000, 1000);
    assert!(a.landed, "still on the ground");
    // One side rises at zero throttle, and it does not grow with time:
    // nothing integrates against the feet.
    assert!(first > 0.05, "{first}");
    assert!((last - first).abs() < 0.1 * first, "{first} -> {last}");
    assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO);
    let mut back_at_idle = None;
    for k in 2502..2602 {
        let _ = desk_step(&mut a, k, rc8(1000, 2000, 1000));
        if back_at_idle.is_none() && all_at_idle(&a) {
            back_at_idle = Some(k - 2502);
        }
    }
    assert!(back_at_idle.is_some_and(|n| n < 50), "{back_at_idle:?}");
    assert!(all_at_idle(&a), "{:?}", a.last_actuators.active_motors());
}

#[test]
fn with_launch_control_1_the_integrator_is_zero_while_landed_also_above_the_bottom() {
    // The bench GP6 case: a stick held on the ground with the throttle
    // above the bottom wound the integrator up against the feet.
    let mut a = on_the_desk(false);
    let mut r = rc8(1300, 2000, 1000);
    r.channels[0] = 2000;
    for k in 1502..3502 {
        let _ = desk_step(&mut a, k, r);
        assert!(a.landed, "{k}");
        assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO, "{k}");
    }
}

#[test]
fn a_zero_throttle_dive_in_the_air_keeps_airmode_whatever_the_ground_setting() {
    for ground in [true, false] {
        let mut a = flying_in(FlightMode::Manual);
        set_param(&mut a, "LAUNCH_CTL", ParamValue::Bool(ground));
        let mut r = rc8(1000, 2000, 1000);
        r.channels[0] = 2000;
        let mut o = Outputs::default();
        for k in 503..520 {
            o = rc_step(&mut a, k, r);
        }
        assert!(!a.landed, "{ground}");
        let m = o.actuators.active_motors();
        let hi = m.iter().fold(0.0f32, |h, v| h.max(*v));
        let lo = m.iter().fold(1.0f32, |l, v| l.min(*v));
        assert!(hi - lo > 0.1, "{ground}: {}", hi - lo);
    }
}

#[test]
fn without_a_vertical_estimate_8_s_at_the_bottom_of_the_stick_latches_landed_and_clears_the_integrator()
 {
    // No barometer: nothing tells the ground from the air.
    let mut a = flying_in(FlightMode::Stabilize);
    let mut r = rc8(1600, 2000, 1000);
    r.channels[0] = 2000;
    for k in 503..1503 {
        let _ = rc_step(&mut a, k, r);
    }
    assert!(!a.landed);
    assert!(
        a.att_ctrl.integrator().x.abs() > 0.003,
        "{:?}",
        a.att_ctrl.integrator()
    );
    // The stick at the bottom: the integrator is frozen, not reset, in
    // the air (DL343), until 8 s say "on the ground".
    let low = rc8(1000, 2000, 1000);
    for k in 1503..9450 {
        let _ = rc_step(&mut a, k, low);
    }
    assert!(!a.landed, "not before 8 s");
    assert!(a.att_ctrl.integrator().x.abs() > 0.003);
    for k in 9450..9600 {
        let _ = rc_step(&mut a, k, low);
    }
    assert!(a.landed, "landed after 8 s");
    assert_eq!(a.att_ctrl.integrator(), Vec3::ZERO);
    assert_eq!(a.mode(), FlightMode::Stabilize);
}

/// One desk step (as [`desk_step`]) with the body turning at `yaw_rps`
/// about z: the airframe turned by hand.
fn desk_turn_step(a: &mut Autopilot, k: u64, r: RcInput, yaw_rps: f32) -> Outputs {
    let ts = t(k * 1000);
    let mut s = imu(Vec3::new(0.0, 0.0, yaw_rps));
    s.t = ts;
    s.accel_mps2 = Vec3::new(0.0, 0.0, -9.806_65);
    let b = [core_types::BaroSample {
        t: ts,
        id: SensorId(0),
        pressure_pa: 90_000.0,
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

/// On the bench desk (Stabilize, throttle raised): 300 ms of full right
/// yaw stick on an airframe that cannot turn, then 1.5 s centred (the
/// rotor-acceleration term spreads the last increments over up to
/// 0.25 s). The yaw torque demand during the pulse and at the end.
fn desk_yaw_pulse() -> (f32, f32) {
    let mut a = on_the_desk(true);
    let mut r = rc8(1300, 2000, 1000);
    r.channels[3] = 2000;
    let mut during = 0.0;
    for k in 1502..1802 {
        during = desk_step(&mut a, k, r).demanded_wrench.torque_nm.z;
    }
    r.channels[3] = 1500;
    let mut end = 0.0;
    for k in 1802..3302 {
        end = desk_step(&mut a, k, r).demanded_wrench.torque_nm.z;
    }
    (during, end)
}

#[test]
fn a_yaw_stick_pulse_leaves_no_yaw_torque_when_the_vehicle_did_not_turn() {
    // Stabilize holds no heading (DL70): the stick is a yaw rate only.
    let (during, end) = desk_yaw_pulse();
    assert!(during > 1e-3, "the stick asks for a yaw rate: {during}");
    assert!(end.abs() < 0.01 * during, "{during} -> {end}");
}

/// Bench desk, Stabilize: the airframe is turned by hand at 1 rad/s for
/// 0.5 s, then held still for 1 s. The yaw torque demand at the end, and
/// the heading change.
fn desk_hand_turn() -> (f32, f32) {
    let mut a = on_the_desk(true);
    let r = rc8(1300, 2000, 1000);
    let yaw0 = a.estimator.state(t(1_501_000)).att.to_euler().z;
    for k in 1502..2002 {
        let _ = desk_turn_step(&mut a, k, r, 1.0);
    }
    let mut end = 0.0;
    for k in 2002..3002 {
        end = desk_step(&mut a, k, r).demanded_wrench.torque_nm.z;
    }
    let turned = wrap_pi(a.estimator.state(t(3_001_000)).att.to_euler().z - yaw0);
    (end, turned)
}

#[test]
fn a_hand_turned_airframe_gets_no_sustained_yaw_torque() {
    let (end, turned) = desk_hand_turn();
    assert!(turned > 0.3, "the estimate saw the turn: {turned}");
    // Nothing pulls back towards the old heading. What is left is the rate
    // integrator of the turn (it ran: the throttle is above idle), small
    // against what full yaw stick asks for.
    let (full_stick, _) = desk_yaw_pulse();
    assert!(end.abs() < 0.05 * full_stick, "{end} vs {full_stick}");
}

#[test]
fn position_hold_keeps_its_heading_and_stabilize_does_not() {
    // A yaw stick pulse moves the heading target ahead of the (still)
    // airframe; PositionHold keeps that target, Stabilize does not.
    for (mode, held) in [
        (FlightMode::PositionHold, true),
        (FlightMode::Stabilize, false),
    ] {
        let mut a = flying_with_position(1000);
        let _ = rc_gnss_step(
            &mut a,
            3003,
            rc8(1500, 2000, 1000),
            &[cmd(CommandSource::GroundStation, Command::SetMode(mode))],
        );
        assert_eq!(a.mode(), mode);
        let mut r = rc8(1500, 2000, 1000);
        r.channels[3] = 2000;
        for k in 3004..3304 {
            let _ = rc_gnss_step(&mut a, k, r, &[]);
        }
        r.channels[3] = 1500;
        for k in 3304..3404 {
            let _ = rc_gnss_step(&mut a, k, r, &[]);
        }
        let ahead = wrap_pi(a.yaw_sp - a.estimator.state(t(3_403_000)).att.to_euler().z);
        if held {
            assert!(ahead > 0.3, "{mode:?}: {ahead}");
        } else {
            assert!(ahead.abs() < 0.01, "{mode:?}: {ahead}");
        }
    }
}

#[test]
fn a_heading_mode_entered_from_rate_only_stabilize_starts_at_the_current_heading() {
    let mut a = flying_with_position(1000);
    let _ = rc_gnss_step(
        &mut a,
        3003,
        rc8(1500, 2000, 1000),
        &[cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::Stabilize),
        )],
    );
    let mut r = rc8(1500, 2000, 1000);
    r.channels[3] = 2000;
    for k in 3004..3304 {
        let _ = rc_gnss_step(&mut a, k, r, &[]);
    }
    let _ = rc_gnss_step(
        &mut a,
        3304,
        rc8(1500, 2000, 1000),
        &[cmd(
            CommandSource::GroundStation,
            Command::SetMode(FlightMode::PositionHold),
        )],
    );
    assert_eq!(a.mode(), FlightMode::PositionHold);
    let ahead = wrap_pi(a.yaw_sp - a.estimator.state(t(3_304_000)).att.to_euler().z);
    assert!(ahead.abs() < 0.01, "{ahead}");
}
