// SPDX-License-Identifier: BSD-3-Clause
//! Tests of the output functions: which output drives which motor.

use super::*;
use crate::params::tests::set_i32;

#[test]
fn the_default_outputs_give_each_motor_position_one_output() {
    let p = Params::DEFAULT;
    assert!(motor_outputs_valid(
        &p,
        Frame::QuadX,
        0,
        &NO_BOARD_FUNCTIONS
    ));
    // M1 rear right, M2 front right, M3 rear left, M4 front left.
    assert_eq!(
        motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[..8],
        [Some(3), Some(0), Some(1), Some(2), None, None, None, None]
    );
}

#[test]
fn a_motor_position_without_an_output_or_with_two_is_not_valid() {
    let mut p = Params::DEFAULT;
    set_i32(&mut p, "OUT1_FUNC", 1);
    assert!(
        !motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_FUNCTIONS),
        "front right twice, rear right none"
    );
    set_i32(&mut p, "OUT2_FUNC", 4);
    assert!(
        motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_FUNCTIONS),
        "swapped is fine"
    );
    set_i32(&mut p, "OUT3_FUNC", 0);
    assert!(
        !motor_outputs_valid(&p, Frame::QuadX, 0, &NO_BOARD_FUNCTIONS),
        "rear left has no output"
    );
}

#[test]
fn other_frames_default_to_output_n_drives_motor_n_and_check_the_board() {
    let p = Params::DEFAULT;
    assert!(motor_outputs_valid(&p, Frame::HexX, 0, &NO_BOARD_FUNCTIONS));
    assert_eq!(
        motor_outputs(&p, Frame::HexX, &NO_BOARD_FUNCTIONS)[..8],
        [
            Some(0),
            Some(1),
            Some(2),
            Some(3),
            Some(4),
            Some(5),
            None,
            None
        ]
    );
    // A hexa on a board with four motor outputs cannot arm.
    assert!(!motor_outputs_valid(
        &p,
        Frame::HexX,
        4,
        &NO_BOARD_FUNCTIONS
    ));
    assert!(motor_outputs_valid(
        &p,
        Frame::QuadX,
        4,
        &NO_BOARD_FUNCTIONS
    ));
    assert!(motor_outputs_valid(
        &p,
        Frame::OctoPlus,
        8,
        &NO_BOARD_FUNCTIONS
    ));
}

#[test]
fn the_vehicle_is_the_frame_and_the_spin_of_the_board() {
    let mut p = Params::DEFAULT;
    assert_eq!(
        vehicle(&p, false),
        core_vehicle::MultirotorParams::quad_x_5inch()
    );
    set_i32(&mut p, "FRAME_TYPE", 2);
    let v = vehicle(&p, true);
    assert_eq!(v.frame, Frame::HexX);
    assert!(v.yaw_moment_per_thrust_m < 0.0);
}

#[test]
fn a_board_file_position_is_the_default_and_a_set_output_overrides_it() {
    // The Crazyflie's order (its board file: M1 front right, M2 rear
    // right, M3 rear left, M4 front left).
    let mut board = NO_BOARD_FUNCTIONS;
    board[..4].copy_from_slice(&[1, 4, 2, 3]);
    let mut p = Params::DEFAULT;
    assert_eq!(
        motor_outputs(&p, Frame::QuadX, &board)[..4],
        [Some(0), Some(3), Some(1), Some(2)]
    );
    assert!(motor_outputs_valid(&p, Frame::QuadX, 4, &board));
    // Without the board's order: the frame's default (Betaflight's).
    assert_eq!(
        motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[..4],
        [Some(3), Some(0), Some(1), Some(2)]
    );
    // OUT2_FUNC set overrides the board.
    set_i32(&mut p, "OUT2_FUNC", 3);
    set_i32(&mut p, "OUT4_FUNC", 4);
    assert_eq!(
        motor_outputs(&p, Frame::QuadX, &board)[..4],
        [Some(0), Some(2), Some(1), Some(3)]
    );
}

#[test]
fn sixteen_outputs_and_motor_codes_up_to_twelve() {
    let mut p = Params::DEFAULT;
    // OUT9..OUT16 exist and default to the board's function.
    assert_eq!(p.outputs.out_func(), [-1; OUTPUTS]);
    // Motor 4 moved from OUT1 to OUT16: valid where the board has 16.
    set_i32(&mut p, "OUT1_FUNC", 0);
    set_i32(&mut p, "OUT16_FUNC", 4);
    assert_eq!(
        motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[15],
        Some(3)
    );
    assert!(motor_outputs_valid(
        &p,
        Frame::QuadX,
        16,
        &NO_BOARD_FUNCTIONS
    ));
    // ... and not on a board with four outputs: an output past the board.
    assert!(!motor_outputs_valid(
        &p,
        Frame::QuadX,
        4,
        &NO_BOARD_FUNCTIONS
    ));
    // Code 12 is a motor code, but a quad has no position 12.
    set_i32(&mut p, "OUT16_FUNC", 12);
    assert!(!motor_outputs_valid(
        &p,
        Frame::QuadX,
        0,
        &NO_BOARD_FUNCTIONS
    ));
    assert_eq!(
        motor_outputs(&p, Frame::QuadX, &NO_BOARD_FUNCTIONS)[15],
        None
    );
    assert!(
        p.set(&ParamId::from_name("OUT1_FUNC"), ParamValue::I32(13), false)
            .is_err()
    );
}

#[test]
fn a_servo_output_of_the_board_is_not_a_motor() {
    // Four motors, then a servo pin: the servo's default (code 33)
    // drives no motor and does not refuse arming.
    let mut board = NO_BOARD_FUNCTIONS;
    board[4] = board_function_of_servo(0);
    assert_eq!(board[4], 33);
    let p = Params::DEFAULT;
    assert_eq!(motor_outputs(&p, Frame::QuadX, &board)[4], None);
    assert!(motor_outputs_valid(&p, Frame::QuadX, 5, &board));
    // A duplicate stays a refusal with the servo there.
    let mut p = Params::DEFAULT;
    set_i32(&mut p, "OUT5_FUNC", 1);
    assert!(!motor_outputs_valid(&p, Frame::QuadX, 5, &board));
}
