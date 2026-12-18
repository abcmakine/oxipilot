// SPDX-License-Identifier: BSD-3-Clause
//! Output functions (ADR-0048): the frame, the vehicle the platform
//! builds, and which output drives which motor.

use super::*;

/// The frame `FRAME_TYPE` names (quad X for an unknown value).
#[must_use]
pub fn frame(p: &Params) -> Frame {
    Frame::from_code(p.outputs.frame_type).unwrap_or(Frame::QuadX)
}

/// The vehicle the platform builds at boot (ADR-0030): the `FRAME_TYPE`
/// frame, its rotors turning the frame table's way or, with
/// `spin_reversed` (the board file says so, ADR-0024), every one the
/// other way. The control path uses the frame and that sign only; the
/// rest is the 5-inch class's numbers, which nothing in the core reads
/// (the estimator's drag comes from `EKF_DRAG`): the vehicle stays in the
/// log header for its layout.
#[must_use]
pub fn vehicle(p: &Params, spin_reversed: bool) -> core_vehicle::MultirotorParams {
    let mut v = core_vehicle::MultirotorParams::quad_x_5inch();
    v.frame = frame(p);
    if spin_reversed {
        v.yaw_moment_per_thrust_m = -v.yaw_moment_per_thrust_m;
    }
    v
}

/// `OUTn_FUNC = -1` for output `k` (0-based) on `frame`. Quad X: the
/// numbering most boards are printed and wired for (Betaflight's: M1 rear
/// right, M2 front right, M3 rear left, M4 front left) as core positions
/// (1 front right, 2 rear left, 3 front left, 4 rear right). The other
/// frames list their motors in Betaflight's order already: output n drives
/// motor n.
fn default_out(frame: Frame, k: usize) -> i32 {
    const QUAD_X: [i32; 4] = [4, 1, 2, 3];
    match frame {
        Frame::QuadX => QUAD_X.get(k).copied().unwrap_or(0),
        f @ (Frame::QuadPlus | Frame::HexX | Frame::HexPlus | Frame::OctoX | Frame::OctoPlus) => {
            if k < f.motors() {
                i32::try_from(k + 1).unwrap_or(0)
            } else {
                0
            }
        }
    }
}

/// No board functions: every `OUTn_FUNC` -1 is the frame's default.
pub const NO_BOARD_FUNCTIONS: [u16; OUTPUTS] = [0; OUTPUTS];

/// Highest motor code of `OUTn_FUNC` (ADR-0048 2.2): motor at frame
/// position 1..=this (`MAX_MOTORS`). Higher codes (servo 33.., the later
/// functions) never drive a motor.
pub const MOTOR_CODES: i32 = 12;

/// The board file's default function of each output, in output order
/// (`Config::board_functions`, ADR-0048 3.1): a `[out.motor]` pin its
/// `positions` entry (1..8) or 0 when the board gives none (the frame's
/// default), a `[out.servo]` pin servo *k* (`SERVO_CODE_BASE + k`).
#[must_use]
pub fn board_function_of_servo(k: usize) -> u16 {
    u16::try_from(k).map_or(0, |k| SERVO_CODE_BASE.saturating_add(k))
}

/// Servo 1's function code (MAVLink's `ACTUATOR_OUTPUT_FUNCTION_SERVO1`).
pub const SERVO_CODE_BASE: u16 = 33;

/// The resolved `OUTn_FUNC` of output `k` (0-based): set, it is itself;
/// -1, the board file's function for that output (`board`, 0: none
/// given), else the frame's default.
fn out_code(p: &Params, frame: Frame, k: usize, board: &[u16; OUTPUTS]) -> i32 {
    match p.outputs.out_func().get(k).copied().unwrap_or(0) {
        -1 => match board.get(k).copied().unwrap_or(0) {
            0 => default_out(frame, k),
            b => i32::from(b),
        },
        v => v,
    }
}

/// The core motor index (0-based) each output drives on `frame`, `None`
/// for none, a function that is not a motor, or a position the frame does
/// not have.
#[must_use]
pub fn motor_outputs(p: &Params, frame: Frame, board: &[u16; OUTPUTS]) -> [Option<usize>; OUTPUTS] {
    let mut out = [None; OUTPUTS];
    for (k, slot) in out.iter_mut().enumerate() {
        let c = out_code(p, frame, k, board);
        *slot = usize::try_from(c - 1)
            .ok()
            .filter(|&m| c <= MOTOR_CODES && m < frame.motors());
    }
    out
}

/// Every motor position of `frame` is driven by exactly one output, no
/// output names a motor position the frame does not have, and none drives
/// a motor from an output the board does not have (`board_outputs`; 0: not
/// known, not checked). Functions that are not motors are not counted.
#[must_use]
pub fn motor_outputs_valid(
    p: &Params,
    frame: Frame,
    board_outputs: u8,
    board: &[u16; OUTPUTS],
) -> bool {
    let mut seen = [0u8; MAX_FRAME_MOTORS];
    for k in 0..OUTPUTS {
        let c = out_code(p, frame, k, board);
        if !(1..=MOTOR_CODES).contains(&c) {
            continue;
        }
        match usize::try_from(c - 1) {
            Ok(m) if m < frame.motors() => {
                if board_outputs != 0 && k >= usize::from(board_outputs) {
                    return false;
                }
                seen[m] += 1;
            }
            _ => return false,
        }
    }
    seen[..frame.motors()].iter().all(|&n| n == 1)
}

#[cfg(test)]
mod tests;
