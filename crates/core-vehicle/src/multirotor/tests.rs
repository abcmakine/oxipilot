// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the multirotor parameters: the thrust curve, the moments of
//! each frame, the propeller-size law and the nano class.

use super::*;

fn p() -> MultirotorParams {
    MultirotorParams::quad_x_2kg()
}

#[test]
fn thrust_curve_can_be_inverted() {
    for c in [0.0, 0.1, 0.5, 0.639, 1.0] {
        assert!((p().thrust_to_cmd(p().cmd_to_thrust(c)) - c).abs() < 1e-5);
    }
    assert_eq!(p().thrust_to_cmd(-3.0), 0.0);
    assert_eq!(p().thrust_to_cmd(f32::NAN), 0.0);
    assert_eq!(p().thrust_to_cmd(1e6), 1.0);
    assert_eq!(p().cmd_to_thrust(f32::NAN), 0.0);
}

#[test]
fn left_motors_roll_right_front_motors_raise_the_nose() {
    let m = p().torque_from_thrusts(&[0.0, 1.0, 1.0, 0.0]);
    assert!(m.x > 0.0 && m.y.abs() < 1e-6, "{m:?}");
    let m = p().torque_from_thrusts(&[1.0, 0.0, 1.0, 0.0]);
    assert!(m.y > 0.0 && m.x.abs() < 1e-6, "{m:?}");
    let m = p().torque_from_thrusts(&[1.0, 1.0, 0.0, 0.0]);
    assert!(m.z > 0.0 && m.x.abs() < 1e-6 && m.y.abs() < 1e-6, "{m:?}");
}

#[test]
fn equal_thrust_produces_no_moment() {
    let m = p().torque_from_thrusts(&[3.0; 4]);
    assert!(m.x.abs() < 1e-6 && m.y.abs() < 1e-6 && m.z.abs() < 1e-6);
}

#[test]
fn every_frame_is_balanced_so_equal_thrust_makes_no_torque() {
    for f in Frame::ALL {
        let p = MultirotorParams::reference_on(f);
        let m = p.torque_from_thrusts(&[3.0; MAX_FRAME_MOTORS][..f.motors()]);
        assert!(m.max_abs() < 1e-5, "{f:?}: {m:?}");
        assert_eq!(Frame::from_code(f as i32), Some(f));
        // Unit arms.
        for &(x, y, _) in f.geometry() {
            assert!(((x * x + y * y) - 1.0).abs() < 1e-5, "{f:?}");
        }
    }
}

#[test]
fn the_propeller_size_gives_the_anchors_and_grows_in_between() {
    let f = Frame::HexX;
    let five = MultirotorParams::for_prop(f, 5.0);
    assert_eq!(
        five,
        MultirotorParams {
            frame: f,
            ..MultirotorParams::quad_x_5inch()
        }
    );
    let ten = MultirotorParams::for_prop(f, MultirotorParams::REFERENCE_PROP_IN);
    assert_eq!(ten, MultirotorParams::reference_on(f));
    let seven = MultirotorParams::for_prop(f, 7.0);
    for (s, m, b) in [
        (five.mass_kg, seven.mass_kg, ten.mass_kg),
        (
            five.inertia_kgm2.z,
            seven.inertia_kgm2.z,
            ten.inertia_kgm2.z,
        ),
        (five.arm_m, seven.arm_m, ten.arm_m),
    ] {
        assert!(s < m && m < b, "{s} {m} {b}");
    }
    // Out of range and nonsense are bounded, never NaN.
    assert_eq!(MultirotorParams::for_prop(f, f32::NAN), five);
    let tiny = MultirotorParams::for_prop(f, -3.0);
    assert!(tiny.inertia_kgm2.x > 0.0 && tiny.inertia_kgm2.x < five.inertia_kgm2.x);
    let huge = MultirotorParams::for_prop(f, 1e9);
    assert!(huge.mass_kg.is_finite() && huge.mass_kg > ten.mass_kg);
}

/// Roll effectiveness of one motor's thrust at the arm, rad/s².
fn roll_authority(p: &MultirotorParams) -> f32 {
    p.max_thrust_n * p.arm_m / p.inertia_kgm2.x
}

#[test]
fn a_nano_propeller_gives_the_nano_class_not_the_brushless_law() {
    let f = Frame::QuadX;
    let nano = MultirotorParams::for_prop(f, MultirotorParams::NANO_PROP_IN);
    assert_eq!(nano, MultirotorParams::quad_x_nano());
    // About 400 rad/s² (ADR-0024 section 9), against 5420 from the
    // brushless law at 2 inches: the class, not the extrapolation.
    let a = roll_authority(&nano);
    assert!((350.0..500.0).contains(&a), "{a}");
    let two = MultirotorParams::for_prop(f, 2.0);
    assert!(roll_authority(&two) > 10.0 * a, "{}", roll_authority(&two));
    // Inside the class it still grows with the size, never NaN.
    let small = MultirotorParams::for_prop(f, 1.5);
    let big = MultirotorParams::for_prop(f, 1.95);
    assert!(small.mass_kg < nano.mass_kg && nano.mass_kg < big.mass_kg);
    assert!(big.mass_kg < MultirotorParams::NANO_CLASS_MAX_KG);
    let tiny = MultirotorParams::for_prop(f, 0.1);
    assert_eq!(
        tiny,
        MultirotorParams::for_prop(f, MultirotorParams::MIN_PROP_IN)
    );
    assert!(tiny.inertia_kgm2.x > 0.0 && tiny.mass_kg.is_finite());
}

#[test]
fn the_brushless_law_from_2_inches_up_is_unchanged_by_the_nano_class() {
    // The values before the class existed (the 5 -> 10 inch law).
    for d in [2.0f32, 2.5, 3.0, 4.0, 5.0, 7.0, 10.0, 14.0] {
        let p = MultirotorParams::for_prop(Frame::QuadX, d);
        let x = libm::log2f(d / 5.0);
        let want = 0.65 * libm::powf(2.0 / 0.65, x);
        assert!(
            (p.mass_kg - want).abs() <= 1e-5 * want,
            "{d}: {}",
            p.mass_kg
        );
        assert!(p.mass_kg > MultirotorParams::NANO_CLASS_MAX_KG, "{d}");
    }
}

#[test]
fn the_nano_rotor_momentum_is_its_own_and_the_others_keep_theirs() {
    let nano = MultirotorParams::quad_x_nano();
    assert!((nano.rotor_momentum_nms() - 6.0e-8 * 2600.0).abs() < 1e-9);
    let five = MultirotorParams::quad_x_5inch();
    assert!((five.rotor_momentum_nms() - 6.0e-6 * 3300.0).abs() < 1e-7);
    let two = MultirotorParams::for_prop(Frame::QuadX, 2.0);
    assert!(two.rotor_momentum_nms() > 10.0 * nano.rotor_momentum_nms());
    let mut bad = nano;
    bad.arm_m = f32::NAN;
    assert!(bad.rotor_momentum_nms().is_finite());
}
