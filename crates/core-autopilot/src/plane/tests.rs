// SPDX-License-Identifier: BSD-3-Clause
//! The plane through `Autopilot::step` (ADR-0052 FW2, FW5): Manual on the
//! airframe table, the safe state with the trims, the kill switch, the
//! output check, Stabilize's direction of each surface and the failsafe's
//! motor. How well it flies is the SITL's (`scenarios/plane/`).

use core_types::{
    Event, FlightMode, ImuSample, Inputs, ParamId, ParamValue, RcInput, RejectReason, SensorId,
    Timestamp, Vec3,
};
use core_vehicle::airframe::{CONVENTIONAL, FLYING_WING};
use core_vehicle::{Airframe, PlaneParams, Vehicle};

use crate::params::Table as _;
use crate::{Autopilot, Config};

fn plane_on(a: &'static Airframe) -> Autopilot {
    let mut c = Config::sitl();
    c.vehicle = Vehicle::from_plane(PlaneParams::reference_on(a)).unwrap();
    let mut ap = Autopilot::new(c);
    set(&mut ap, "RC_KILL_CH", ParamValue::I32(8));
    ap
}

fn set(a: &mut Autopilot, name: &str, v: ParamValue) {
    assert!(
        a.params.set(&ParamId::from_name(name), v, false).is_ok(),
        "{name}"
    );
}

/// RC: roll, pitch, throttle, yaw, arm, mode (1000: the first mode
/// position), kill on channel 8.
fn rc(roll: u16, pitch: u16, thr: u16, yaw: u16, arm: u16, kill: u16) -> RcInput {
    let mut r = RcInput::default();
    r.channels[..8].copy_from_slice(&[roll, pitch, thr, yaw, arm, 1000, 1000, kill]);
    r.channel_count = 8;
    r
}

fn step(a: &mut Autopilot, k: u64, r: RcInput) -> core_types::Outputs {
    let ts = Timestamp::from_micros(k * 1000);
    let s = ImuSample {
        t: ts,
        id: SensorId(0),
        gyro_rps: Vec3::ZERO,
        accel_mps2: Vec3::new(0.0, 0.0, -9.806_65),
        temp_c: 25.0,
        gyro_clipped: false,
        accel_clipped: false,
    };
    a.step(
        ts,
        &Inputs {
            imu: &[s],
            rc: Some(r),
            ..Inputs::empty()
        },
    )
}

/// A plane on `a`, converged and armed by the switch at step 501.
fn armed(a: &'static Airframe) -> Autopilot {
    let mut ap = plane_on(a);
    for k in 0..500 {
        let _ = step(&mut ap, k, rc(1500, 1500, 1000, 1500, 1000, 1000));
    }
    let _ = step(&mut ap, 500, rc(1500, 1500, 1000, 1500, 2000, 1000));
    assert!(ap.mode().allows_armed(), "{}", a.name);
    ap
}

/// As [`armed`], in `mode`.
fn armed_in(a: &'static Airframe, mode: FlightMode) -> Autopilot {
    let mut ap = armed(a);
    ap.mode = mode;
    ap
}

#[test]
fn disarmed_the_motor_is_stopped_and_the_surfaces_rest_at_their_trim() {
    let mut a = plane_on(&CONVENTIONAL);
    let o = step(&mut a, 0, rc(1500, 1500, 1000, 1500, 1000, 1000));
    assert_eq!((o.actuators.motor_count, o.actuators.servo_count), (1, 4));
    assert!(o.actuators.motors[0] == 0.0 && o.actuators.servos[..4].iter().all(|v| *v == 0.0));
    // A pitch trim moves the elevator, disarmed too; the motor stays off.
    set(&mut a, "FW_TRIM_PITCH", ParamValue::F32(0.1));
    let o = step(&mut a, 1, rc(1500, 1500, 1000, 1500, 1000, 1000));
    assert!(
        (o.actuators.servos[2] + 0.1).abs() < 1e-5,
        "{:?}",
        o.actuators.servos
    );
    assert_eq!(o.actuators.motors[0], 0.0);
}

#[test]
fn manual_sticks_drive_the_surfaces_and_the_throttle_the_motor() {
    let mut a = armed_in(&CONVENTIONAL, FlightMode::Manual);
    // Right roll, full throttle.
    let o = step(&mut a, 501, rc(2000, 1500, 2000, 1500, 2000, 1000));
    let s = o.actuators.servos;
    assert!(o.actuators.motors[0] > 0.99);
    assert!(s[0] > 0.99 && s[1] < -0.99, "{s:?}");
    assert!(s[2].abs() < 1e-6 && s[3].abs() < 1e-6);
    // Stick back is pitch up: elevator trailing edge up; right yaw: rudder right.
    let o = step(&mut a, 502, rc(1500, 1000, 1500, 2000, 2000, 1000));
    let s = o.actuators.servos;
    assert!(s[2] < -0.99 && s[3] > 0.99, "{s:?}");
}

#[test]
fn a_second_airframe_flies_from_its_table_entry_alone() {
    // The flying wing: no code of its own, the same Manual mixes elevons.
    let mut a = armed_in(&FLYING_WING, FlightMode::Manual);
    let o = step(&mut a, 501, rc(2000, 1500, 1500, 1500, 2000, 1000));
    assert_eq!((o.actuators.motor_count, o.actuators.servo_count), (1, 2));
    let s = o.actuators.servos;
    assert!(s[0] > 0.99 && s[1] < -0.99, "{s:?}");
    // Stick back is pitch up: both elevons trailing edge up.
    let o = step(&mut a, 502, rc(1500, 1000, 1500, 1500, 2000, 1000));
    let s = o.actuators.servos;
    assert!(s[0] < -0.99 && s[1] < -0.99, "{s:?}");
}

#[test]
fn the_kill_switch_stops_the_motor_and_keeps_the_surfaces_flying() {
    let mut a = armed_in(&CONVENTIONAL, FlightMode::Manual);
    let o = step(&mut a, 501, rc(2000, 1500, 2000, 1500, 2000, 2000));
    assert!(
        a.mode().allows_armed(),
        "a plane stays armed on the kill switch"
    );
    assert_eq!(o.actuators.motors[0], 0.0);
    assert!(o.actuators.servos[0] > 0.99);
    // Off again: the throttle is back.
    let o = step(&mut a, 502, rc(1500, 1500, 1800, 1500, 2000, 1000));
    assert!(o.actuators.motors[0] > 0.7);
}

#[test]
fn a_critical_battery_glides_with_the_motor_off_whatever_the_throttle_stick() {
    // Land without a height estimate becomes the failsafe's descent; the
    // battery that forced it keeps the motor off.
    let mut a = armed_in(&CONVENTIONAL, FlightMode::Land);
    a.bat_forced = true;
    for k in 501..600 {
        let o = step(&mut a, k, rc(1500, 1500, 2000, 1500, 2000, 1000));
        assert_eq!(o.actuators.motors[0], 0.0);
    }
}

#[test]
fn stabilize_level_and_centred_holds_the_surfaces_still() {
    for af in [&CONVENTIONAL, &FLYING_WING] {
        let mut a = armed_in(af, FlightMode::Stabilize);
        let o = step(&mut a, 501, rc(1500, 1500, 1600, 1500, 2000, 1000));
        let s = o.actuators.servos;
        assert!(s.iter().all(|v| v.abs() < 0.02), "{}: {s:?}", af.name);
        // The throttle is the stick's: 1600 is 60 %.
        assert!((o.actuators.motors[0] - 0.6).abs() < 1e-3, "{}", af.name);
    }
}

#[test]
fn stabilize_sticks_ask_for_a_bank_and_a_pitch_the_right_way() {
    let mut a = armed_in(&CONVENTIONAL, FlightMode::Stabilize);
    // Right stick: right aileron up, left down (as Manual's right roll).
    let o = step(&mut a, 501, rc(1750, 1500, 1500, 1500, 2000, 1000));
    let s = o.actuators.servos;
    assert!(s[0] > 0.3 && s[1] < -0.3, "{s:?}");
    // Back stick: nose up, the elevator's trailing edge up.
    let o = step(&mut a, 502, rc(1500, 1250, 1500, 1500, 2000, 1000));
    let s = o.actuators.servos;
    assert!(s[2] < -0.1, "{s:?}");
    // Forward stick: nose down.
    let o = step(&mut a, 503, rc(1500, 1750, 1500, 1500, 2000, 1000));
    let s = o.actuators.servos;
    assert!(s[2] > 0.1, "{s:?}");
    // The flying wing: right stick moves the elevons opposite ways.
    let mut w = armed_in(&FLYING_WING, FlightMode::Stabilize);
    let o = step(&mut w, 501, rc(1750, 1500, 1500, 1500, 2000, 1000));
    let s = o.actuators.servos;
    assert!(s[0] > 0.3 && s[1] < -0.3, "{s:?}");
}

#[test]
fn the_bank_limit_and_the_feed_forward_are_parameters() {
    // Half right stick asks for half of FW_R_LIM; with only the
    // feed-forward, the aileron is FW_RR_FF times the rate asked for.
    let mut a = armed_in(&CONVENTIONAL, FlightMode::Stabilize);
    set(&mut a, "FW_RR_P", ParamValue::F32(0.0));
    set(&mut a, "FW_RR_I", ParamValue::F32(0.0));
    set(&mut a, "FW_RR_FF", ParamValue::F32(0.1));
    set(&mut a, "FW_R_LIM", ParamValue::F32(40.0));
    let o = step(&mut a, 501, rc(1750, 1500, 1500, 1500, 2000, 1000));
    // 20 degrees over FW_R_TC 0.4 s, times 0.1: the roll demand, which
    // is the left aileron's command (the right one's is opposite).
    let want = 0.1 * 20f32.to_radians() / 0.4;
    let roll = o.actuators.servos[0];
    assert!((roll - want).abs() < 0.03, "{roll} against {want}");
    set(&mut a, "FW_RR_FF", ParamValue::F32(0.0));
    let o = step(&mut a, 502, rc(1750, 1500, 1500, 1500, 2000, 1000));
    assert!(o.actuators.servos[0].abs() < 1e-3);
}

#[test]
fn the_kill_switch_in_stabilize_stops_the_motor_and_keeps_stabilizing() {
    let mut a = armed_in(&CONVENTIONAL, FlightMode::Stabilize);
    let o = step(&mut a, 501, rc(1750, 1500, 2000, 1500, 2000, 2000));
    assert!(a.mode().allows_armed());
    assert_eq!(o.actuators.motors[0], 0.0);
    assert!(o.actuators.servos[0] > 0.3, "{:?}", o.actuators.servos);
}

#[test]
fn the_failsafe_holds_at_trim_throttle_then_banks_right() {
    let mut a = armed_in(&CONVENTIONAL, FlightMode::SafetyOverride);
    a.fs_hold = true;
    let o = step(&mut a, 501, rc(1500, 1500, 1000, 1500, 2000, 1000));
    // The throttle stick is down; the failsafe flies FW_THR_TRIM, level.
    assert!((o.actuators.motors[0] - 0.6).abs() < 1e-3);
    assert!(o.actuators.servos[0].abs() < 0.02);
    a.fs_hold = false;
    let o = step(&mut a, 502, rc(1500, 1500, 1000, 1500, 2000, 1000));
    assert!((o.actuators.motors[0] - 0.6).abs() < 1e-3);
    assert!(o.actuators.servos[0] > 0.1, "{:?}", o.actuators.servos);
    // The same failsafe forced by a critical battery: the motor stops.
    a.bat_forced = true;
    let o = step(&mut a, 503, rc(1500, 1500, 1000, 1500, 2000, 1000));
    assert_eq!(o.actuators.motors[0], 0.0);
}

#[test]
fn a_navigating_mode_without_a_position_flies_the_failsafe_circle() {
    // No GNSS in these steps: Return and Hold cannot navigate, and fly
    // ADR-0052's circle at FW_THR_TRIM (ADR-0060). PositionHold without
    // a position is left for Stabilize by the shared mode rules.
    for mode in [FlightMode::ReturnToLaunch, FlightMode::Hold] {
        let mut a = armed_in(&CONVENTIONAL, mode);
        let o = step(&mut a, 501, rc(1500, 1500, 1000, 1500, 2000, 1000));
        assert!((o.actuators.motors[0] - 0.6).abs() < 1e-3, "{mode:?}");
        assert!(
            o.actuators.servos[0] > 0.1,
            "{mode:?} {:?}",
            o.actuators.servos
        );
    }
}

#[test]
fn arming_is_refused_when_a_surface_has_no_output() {
    let mut a = plane_on(&CONVENTIONAL);
    // The rudder's output (5) given to nothing.
    set(&mut a, "OUT5_FUNC", ParamValue::I32(0));
    for k in 0..500 {
        let _ = step(&mut a, k, rc(1500, 1500, 1000, 1500, 1000, 1000));
    }
    let _ = step(&mut a, 500, rc(1500, 1500, 1000, 1500, 1000, 1000));
    let o = step(&mut a, 501, rc(1500, 1500, 1000, 1500, 2000, 1000));
    assert_eq!(a.mode(), FlightMode::Disarmed);
    assert!(o.events.iter().any(|(_, e)| e
        == Event::ArmRejected {
            reason: RejectReason::MotorOutputs
        }));
}

#[test]
fn the_airframe_parameter_range_matches_the_table() {
    use oxi_params::Group;
    let d = &crate::plane::params::PlaneParams::DEFS[0];
    assert_eq!(d.param.name, "FW_AIRFRAME");
    assert_eq!(d.param.min, 0.0);
    #[allow(clippy::cast_precision_loss, reason = "a handful of entries")]
    let last = (core_vehicle::airframe::AIRFRAMES.len() - 1) as f32;
    assert_eq!(
        d.param.max, last,
        "a new airframe entry widens FW_AIRFRAME's range"
    );
    assert_eq!(
        crate::params::Params::DEFAULT.plane.airframe,
        0,
        "conventional"
    );
}

#[test]
fn a_plane_never_fuses_the_multirotor_drag_model() {
    // EKF_DRAG set, as the simulator sets it from its quad (DL-new): the
    // plane's estimator neither fuses it nor holds a moving plane where it
    // was; a multirotor's does both.
    for (plane, want) in [(true, 0.0), (false, 0.05)] {
        let mut c = Config::sitl();
        assert!(
            c.params
                .set(
                    &ParamId::from_name("EKF_DRAG"),
                    ParamValue::F32(0.05),
                    false
                )
                .is_ok()
        );
        if plane {
            c.vehicle = Vehicle::from_plane(PlaneParams::reference_on(&CONVENTIONAL)).unwrap();
        }
        let a = Autopilot::new(c);
        let e = a.estimator.config();
        assert!((e.drag_coeff_per_s - want).abs() < 1e-6, "{plane}");
        assert_eq!(e.fixed_wing, plane);
    }
}
