// SPDX-License-Identifier: BSD-3-Clause
//! The plane's parameters (ADR-0052 sections 2 and 3), only in a build
//! with the `plane` feature.

oxi_params::group! {
    /// Plane: airframe and trims.
    pub struct PlaneParams in "Plane", class PLANE {
        /// Plane airframe from the next boot, an entry of the airframe table: 0 conventional (ailerons, elevator, rudder, one motor), 1 flying wing (elevons), 2 V-tail (ailerons, V-tail)
        pub airframe: i32 = 0 as "FW_AIRFRAME", range 0..=2, flags [DISARMED_ONLY, REBOOT_REQUIRED];
        /// Roll trim, added to the roll demand before the mixer (PX4 TRIM_ROLL)
        pub trim_roll: f32 = 0.0 as "FW_TRIM_ROLL", range -0.25..=0.25;
        /// Pitch trim, added to the pitch demand before the mixer (PX4 TRIM_PITCH)
        pub trim_pitch: f32 = 0.0 as "FW_TRIM_PITCH", range -0.25..=0.25;
        /// Yaw trim, added to the yaw demand before the mixer (PX4 TRIM_YAW)
        pub trim_yaw: f32 = 0.0 as "FW_TRIM_YAW", range -0.25..=0.25;
    }
}

oxi_params::group! {
    /// Plane: Stabilize, the stick's angles and the attitude loop (ADR-0052 FW5).
    pub struct FwAttParams in "Plane stabilize", class PLANE {
        /// Stabilize: bank angle at full roll stick, also the largest bank the attitude loop is asked for (PX4 FW_R_LIM)
        pub r_lim_deg: f32 = 45.0 as "FW_R_LIM", range 20.0..=65.0, unit "deg";
        /// Stabilize: pitch angle at full back stick, nose up (PX4 FW_P_LIM_MAX)
        pub p_lim_max_deg: f32 = 25.0 as "FW_P_LIM_MAX", range 0.0..=60.0, unit "deg";
        /// Stabilize: pitch angle at full forward stick, nose down, negative (PX4 FW_P_LIM_MIN)
        pub p_lim_min_deg: f32 = -25.0 as "FW_P_LIM_MIN", range -60.0..=0.0, unit "deg";
        /// Roll attitude time constant: the roll rate asked for is the roll error over it (PX4 FW_R_TC)
        pub r_tc_s: f32 = 0.4 as "FW_R_TC", range 0.2..=1.0, unit "s";
        /// Pitch attitude time constant: the pitch rate asked for is the pitch error over it (PX4 FW_P_TC)
        pub p_tc_s: f32 = 0.4 as "FW_P_TC", range 0.2..=1.0, unit "s";
        /// Airspeed the rate gains are tuned at and the turn coordination assumes, no airspeed sensor (PX4 FW_AIRSPD_TRIM)
        pub airspd_trim_mps: f32 = 12.0 as "FW_AIRSPD_TRIM", range 5.0..=40.0, unit "m/s";
        /// Throttle of level flight, the failsafe circle's (PX4 FW_THR_TRIM)
        pub thr_trim: f32 = 0.6 as "FW_THR_TRIM", range 0.0..=1.0;
    }
}

oxi_params::group! {
    /// Plane: the body-rate loop of Stabilize and the failsafe, a PI with
    /// feed-forward per axis; output 1 is the airframe's full authority
    /// (ADR-0052 FW5).
    pub struct FwRateParams in "Plane rate controller", class PLANE {
        /// Roll rate proportional gain, per rad/s (PX4 FW_RR_P)
        pub rr_p: f32 = 0.05 as "FW_RR_P", range 0.0..=1.0;
        /// Roll rate integral gain, per rad (PX4 FW_RR_I)
        pub rr_i: f32 = 0.1 as "FW_RR_I", range 0.0..=1.0;
        /// Roll rate feed-forward, per rad/s (PX4 FW_RR_FF)
        pub rr_ff: f32 = 0.5 as "FW_RR_FF", range 0.0..=2.0;
        /// Roll rate integrator limit (PX4 FW_RR_IMAX)
        pub rr_imax: f32 = 0.2 as "FW_RR_IMAX", range 0.0..=1.0;
        /// Pitch rate proportional gain, per rad/s (PX4 FW_PR_P)
        pub pr_p: f32 = 0.08 as "FW_PR_P", range 0.0..=1.0;
        /// Pitch rate integral gain, per rad (PX4 FW_PR_I)
        pub pr_i: f32 = 0.1 as "FW_PR_I", range 0.0..=1.0;
        /// Pitch rate feed-forward, per rad/s (PX4 FW_PR_FF)
        pub pr_ff: f32 = 0.5 as "FW_PR_FF", range 0.0..=2.0;
        /// Pitch rate integrator limit (PX4 FW_PR_IMAX)
        pub pr_imax: f32 = 0.4 as "FW_PR_IMAX", range 0.0..=1.0;
        /// Yaw rate proportional gain, per rad/s; an airframe with no yaw surface has no yaw loop (PX4 FW_YR_P)
        pub yr_p: f32 = 0.05 as "FW_YR_P", range 0.0..=1.0;
        /// Yaw rate integral gain, per rad (PX4 FW_YR_I)
        pub yr_i: f32 = 0.1 as "FW_YR_I", range 0.0..=1.0;
        /// Yaw rate feed-forward, per rad/s (PX4 FW_YR_FF)
        pub yr_ff: f32 = 0.3 as "FW_YR_FF", range 0.0..=2.0;
        /// Yaw rate integrator limit (PX4 FW_YR_IMAX)
        pub yr_imax: f32 = 0.2 as "FW_YR_IMAX", range 0.0..=1.0;
    }
}

oxi_params::group! {
    /// Plane: the failsafe circle without navigation (ADR-0052 section 6).
    pub struct FwFailsafeParams in "Plane failsafe", class PLANE {
        /// Failsafe: bank of the circle flown after the hold, right wing down (ADR-0052 FW_FS_BANK)
        pub fs_bank_deg: f32 = 15.0 as "FW_FS_BANK", range 5.0..=45.0, unit "deg";
        /// Failsafe: time the circle is flown at FW_THR_TRIM before the motor stops and it glides down circling
        pub fs_loit_s: f32 = 120.0 as "FW_FS_LOIT_T", range 0.0..=3600.0, unit "s";
        /// Failsafe: pitch held in the gliding circle, motor off, negative nose down
        pub fs_pitch_deg: f32 = -4.0 as "FW_FS_PITCH", range -20.0..=10.0, unit "deg";
    }
}

oxi_params::group! {
    /// The vehicle class, in a build that carries more than one (DL71,
    /// ADR-0052 section 2 item 6).
    pub struct ClassParams in "Vehicle class" {
        /// Vehicle class from the next boot: -1 the board's default class (the first of its board file's classes), 0 multirotor, 1 plane; a class this firmware was not built with is not taken
        pub frame_class: i32 = -1 as "FRAME_CLASS", range -1..=1, flags [DISARMED_ONLY, REBOOT_REQUIRED];
    }
}

/// Whether the vehicle built at boot is a plane: `FRAME_CLASS` 1, or -1 on
/// a board whose default class is the plane, and a plane always when the
/// firmware carries no multirotor class (ADR-0052 section 2 item 6). The
/// caller builds a plane only in a firmware with the plane class.
#[must_use]
pub const fn plane_selected(
    frame_class: i32,
    board_default_plane: bool,
    multirotor_built: bool,
) -> bool {
    if !multirotor_built {
        return true;
    }
    match frame_class {
        1 => true,
        -1 => board_default_plane,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::plane_selected;

    #[test]
    fn the_class_follows_the_parameter_then_the_board_then_what_is_built() {
        // -1: the board's default.
        assert!(plane_selected(-1, true, true));
        assert!(!plane_selected(-1, false, true));
        // Set: the parameter.
        assert!(plane_selected(1, false, true));
        assert!(!plane_selected(0, true, true));
        // A plane-only firmware flies a plane whatever is stored.
        assert!(plane_selected(0, false, false));
    }
}
