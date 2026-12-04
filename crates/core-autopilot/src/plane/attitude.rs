// SPDX-License-Identifier: BSD-3-Clause
//! The plane's attitude loop (ADR-0052 section 4 item 2, stage FW5): a
//! roll and pitch angle asked for become the body rates the rate loop
//! follows.
//!
//! - Roll and pitch: the error over the time constant (`FW_R_TC`,
//!   `FW_P_TC`), as Euler-angle rates, a P loop as PX4's fixed-wing
//!   attitude controller.
//! - Turn coordination: a banked plane at `FW_AIRSPD_TRIM` turns at
//!   `g·tan(roll) / V` (a level, coordinated turn). That heading rate is
//!   added to the Euler rates before they become body rates, so the
//!   pitch loop pulls the nose round the turn (it would otherwise read
//!   the turn's pitch rate as an error) and the yaw loop, where a rudder
//!   exists, yaws with the turn instead of against it.
//!
//! The angles and rates follow the body frame FRD: roll right wing down,
//! pitch nose up, yaw nose right positive.

use core_types::Vec3;

/// Gravity, m/s².
const G_MPS2: f32 = 9.806_65;

/// Largest bank the turn coordination takes as it is, rad: past it the
/// tangent grows without bound and the turn is no longer level anyway.
const TURN_BANK_MAX_RAD: f32 = 1.05;

/// The roll, pitch and yaw rates (body, rad/s) that bring the attitude
/// `roll_rad`, `pitch_rad` to `roll_sp_rad`, `pitch_sp_rad` with the time
/// constants `tc_roll_s`, `tc_pitch_s`, turning as a coordinated turn at
/// `airspeed_mps`. A non-finite input gives zero rates.
#[must_use]
#[allow(
    clippy::too_many_arguments,
    reason = "the loop's inputs, each a plain number"
)]
pub(crate) fn body_rates(
    roll_rad: f32,
    pitch_rad: f32,
    roll_sp_rad: f32,
    pitch_sp_rad: f32,
    tc_roll_s: f32,
    tc_pitch_s: f32,
    airspeed_mps: f32,
) -> Vec3 {
    let inputs = [
        roll_rad,
        pitch_rad,
        roll_sp_rad,
        pitch_sp_rad,
        tc_roll_s,
        tc_pitch_s,
        airspeed_mps,
    ];
    if inputs.iter().any(|v| !v.is_finite()) || tc_roll_s <= 0.0 || tc_pitch_s <= 0.0 {
        return Vec3::ZERO;
    }
    let roll_dot = (roll_sp_rad - roll_rad) / tc_roll_s;
    let pitch_dot = (pitch_sp_rad - pitch_rad) / tc_pitch_s;
    let yaw_dot = turn_rate(roll_rad, airspeed_mps);
    let (sr, cr) = (libm::sinf(roll_rad), libm::cosf(roll_rad));
    let (sp, cp) = (libm::sinf(pitch_rad), libm::cosf(pitch_rad));
    // Euler-angle rates to body rates.
    Vec3::new(
        roll_dot - sp * yaw_dot,
        cr * pitch_dot + sr * cp * yaw_dot,
        -sr * pitch_dot + cr * cp * yaw_dot,
    )
}

/// The heading rate of a level coordinated turn at `roll_rad` and
/// `airspeed_mps`, rad/s; no turn below 1 m/s.
fn turn_rate(roll_rad: f32, airspeed_mps: f32) -> f32 {
    if airspeed_mps < 1.0 {
        return 0.0;
    }
    let bank = roll_rad.clamp(-TURN_BANK_MAX_RAD, TURN_BANK_MAX_RAD);
    G_MPS2 * libm::tanf(bank) / airspeed_mps
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn level_on_target_asks_for_no_rate() {
        let w = body_rates(0.0, 0.0, 0.0, 0.0, 0.4, 0.4, 12.0);
        assert_eq!(w, Vec3::ZERO);
    }

    #[test]
    fn a_roll_error_asks_for_the_error_over_the_time_constant() {
        let w = body_rates(0.0, 0.0, 0.4, 0.0, 0.4, 0.4, 12.0);
        assert!(
            (w.x - 1.0).abs() < 1e-6 && w.y == 0.0 && w.z == 0.0,
            "{w:?}"
        );
        let w = body_rates(0.0, 0.0, 0.0, -0.2, 0.4, 0.4, 12.0);
        assert!((w.y + 0.5).abs() < 1e-6, "{w:?}");
    }

    #[test]
    fn a_held_bank_turns_with_nose_up_and_yaw_right() {
        // 30 degrees right at 12 m/s: a coordinated turn's 0.47 rad/s.
        let roll = 30f32.to_radians();
        let w = body_rates(roll, 0.0, roll, 0.0, 0.4, 0.4, 12.0);
        let psi = G_MPS2 * libm::tanf(roll) / 12.0;
        assert!((w.y - psi * 0.5).abs() < 1e-5, "{w:?}");
        assert!((w.z - psi * libm::cosf(roll)).abs() < 1e-5, "{w:?}");
        // Mirrored for a left bank: the pitch rate stays nose up.
        let w = body_rates(-roll, 0.0, -roll, 0.0, 0.4, 0.4, 12.0);
        assert!(w.y > 0.0 && w.z < 0.0, "{w:?}");
    }

    #[test]
    fn a_nan_or_a_zero_time_constant_asks_for_nothing() {
        assert_eq!(
            body_rates(f32::NAN, 0.0, 0.1, 0.0, 0.4, 0.4, 12.0),
            Vec3::ZERO
        );
        assert_eq!(body_rates(0.0, 0.0, 0.1, 0.0, 0.0, 0.4, 12.0), Vec3::ZERO);
        // At a standstill there is no turn to coordinate.
        let w = body_rates(0.5, 0.0, 0.5, 0.0, 0.4, 0.4, 0.0);
        assert_eq!(w, Vec3::ZERO);
    }
}
