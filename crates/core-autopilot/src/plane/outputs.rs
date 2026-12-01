// SPDX-License-Identifier: BSD-3-Clause
//! The plane's arming check of its outputs (ADR-0052 section 3 item 3):
//! every motor and every surface of the airframe has exactly one output,
//! as `params::motor_outputs_valid` asks of a multirotor frame's motors.

use core_vehicle::Airframe;

use crate::params::{MOTOR_CODES, OUTPUTS, Params, SERVO_CODE_BASE};

/// `OUTn_FUNC` -1 of output `k` (0-based) on a plane whose board file
/// gives no function: output 1 is motor 1, the next ones servo 1, 2, ...
/// (the usual wing board's order), anything past them none.
fn default_out(airframe: &Airframe, k: usize) -> i32 {
    let motors = airframe.motors();
    let servos = airframe.servos();
    if k < motors {
        i32::try_from(k + 1).unwrap_or(0)
    } else if k < motors + servos {
        i32::try_from(k - motors).map_or(0, |s| i32::from(SERVO_CODE_BASE) + s)
    } else {
        0
    }
}

/// The resolved `OUTn_FUNC` of output `k` on a plane: set, itself; -1, the
/// board file's function, else [`default_out`].
fn out_code(p: &Params, airframe: &Airframe, k: usize, board: &[u16; OUTPUTS]) -> i32 {
    match p.outputs.out_func().get(k).copied().unwrap_or(0) {
        -1 => match board.get(k).copied().unwrap_or(0) {
            0 => default_out(airframe, k),
            b => i32::from(b),
        },
        v => v,
    }
}

/// Every motor and surface of `airframe` is driven by exactly one output,
/// no output names a motor or servo the airframe does not have, and none
/// is past the board's outputs (`board_outputs`; 0: not known, not
/// checked). Other functions (none, RC passthrough, ...) are not counted.
#[must_use]
pub fn plane_outputs_valid(
    p: &Params,
    airframe: &Airframe,
    board_outputs: u8,
    board: &[u16; OUTPUTS],
) -> bool {
    let (motors, servos) = (airframe.motors(), airframe.servos());
    let servo_base = i32::from(SERVO_CODE_BASE);
    let mut seen = [0u8; 2 * core_vehicle::MAX_ALLOC_ACTUATORS];
    for k in 0..OUTPUTS {
        let c = out_code(p, airframe, k, board);
        let slot = if (1..=MOTOR_CODES).contains(&c) {
            usize::try_from(c - 1).ok().filter(|&m| m < motors)
        } else if (servo_base..servo_base + 8).contains(&c) {
            usize::try_from(c - servo_base)
                .ok()
                .filter(|&s| s < servos)
                .map(|s| motors + s)
        } else {
            continue;
        };
        let Some(i) = slot.filter(|&i| i < seen.len()) else {
            return false;
        };
        if board_outputs != 0 && k >= usize::from(board_outputs) {
            return false;
        }
        seen[i] += 1;
    }
    seen[..motors + servos].iter().all(|&n| n == 1)
}

#[cfg(test)]
mod tests {
    use core_vehicle::airframe::{CONVENTIONAL, FLYING_WING};

    use super::*;
    use crate::params::NO_BOARD_FUNCTIONS;

    #[test]
    fn the_default_order_drives_the_motor_and_every_surface_once() {
        let p = Params::DEFAULT;
        for a in [&CONVENTIONAL, &FLYING_WING] {
            assert!(
                plane_outputs_valid(&p, a, 0, &NO_BOARD_FUNCTIONS),
                "{}",
                a.name
            );
        }
        // A conventional plane needs five outputs; a board with four cannot.
        assert!(!plane_outputs_valid(
            &p,
            &CONVENTIONAL,
            4,
            &NO_BOARD_FUNCTIONS
        ));
        assert!(plane_outputs_valid(
            &p,
            &FLYING_WING,
            4,
            &NO_BOARD_FUNCTIONS
        ));
    }

    #[test]
    fn a_surface_missing_twice_or_unknown_refuses() {
        let mut p = Params::DEFAULT;
        // The rudder (servo 4, output 5) given to nothing: missing.
        p.outputs.out5_func = 0;
        assert!(!plane_outputs_valid(
            &p,
            &CONVENTIONAL,
            0,
            &NO_BOARD_FUNCTIONS
        ));
        // Servo 1 on two outputs.
        p.outputs.out5_func = 33;
        assert!(!plane_outputs_valid(
            &p,
            &CONVENTIONAL,
            0,
            &NO_BOARD_FUNCTIONS
        ));
        // Servo 3 on a flying wing that has two.
        let mut p = Params::DEFAULT;
        p.outputs.out6_func = 35;
        assert!(!plane_outputs_valid(
            &p,
            &FLYING_WING,
            0,
            &NO_BOARD_FUNCTIONS
        ));
        // Motor 2 on a one-motor plane.
        let mut p = Params::DEFAULT;
        p.outputs.out6_func = 2;
        assert!(!plane_outputs_valid(
            &p,
            &FLYING_WING,
            0,
            &NO_BOARD_FUNCTIONS
        ));
    }

    #[test]
    fn the_board_file_functions_are_followed() {
        // A board that puts the motor last: servos 1..4 on outputs 1..4.
        let mut board = NO_BOARD_FUNCTIONS;
        for (k, b) in board.iter_mut().enumerate().take(4) {
            *b = SERVO_CODE_BASE + u16::try_from(k).unwrap();
        }
        board[4] = 1;
        assert!(plane_outputs_valid(
            &Params::DEFAULT,
            &CONVENTIONAL,
            5,
            &board
        ));
    }
}
