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
    /// Plane: AltHold, an energy controller without airspeed (ADR-0052
    /// sections 4 and 5, FW8): pitch holds the barometric height, the
    /// throttle adds the energy a climb needs.
    pub struct FwAltParams in "Plane altitude hold", class PLANE {
        /// AltHold: height error over it is the climb rate asked for (PX4 FW_T_ALT_TC)
        pub alt_tc_s: f32 = 3.0 as "FW_T_ALT_TC", range 1.0..=10.0, unit "s";
        /// AltHold: largest climb rate asked for, also the rate at full back pitch stick (PX4 FW_T_CLMB_MAX)
        pub clmb_max_mps: f32 = 2.0 as "FW_T_CLMB_MAX", range 0.5..=15.0, unit "m/s";
        /// AltHold: largest sink rate asked for, also the rate at full forward pitch stick (PX4 FW_T_SINK_MAX)
        pub sink_max_mps: f32 = 2.0 as "FW_T_SINK_MAX", range 0.5..=15.0, unit "m/s";
        /// AltHold: pitch integrator gain on the climb-rate error, rad per m/s of error and second over FW_AIRSPD_TRIM; it finds the pitch of level flight (PX4 FW_T_I_GAIN_PIT)
        pub i_gain_pit: f32 = 0.4 as "FW_T_I_GAIN_PIT", range 0.0..=2.0;
        /// AltHold: pitch from the climb-rate error, rad per rad of flight-path error (PX4 FW_T_PTCH_DAMP)
        pub ptch_damp: f32 = 0.5 as "FW_T_PTCH_DAMP", range 0.0..=2.0;
        /// AltHold: throttle added per m/s of climb asked for, negative in a descent: the energy a climb costs without an airspeed sensor
        pub thr_clmb: f32 = 0.1 as "FW_T_THR_CLMB", range 0.0..=0.5, unit "s/m";
        /// AltHold: lowest throttle; at it the pitch is capped at FW_FS_PITCH, at FW_THR_TRIM and above at FW_P_LIM_MAX (PX4 FW_THR_MIN)
        pub thr_min: f32 = 0.2 as "FW_THR_MIN", range 0.0..=1.0;
        /// AltHold: highest throttle (PX4 FW_THR_MAX)
        pub thr_max: f32 = 1.0 as "FW_THR_MAX", range 0.0..=1.0;
    }
}

oxi_params::group! {
    /// Plane: launch detection, off by default (ADR-0052 section 6 item 1,
    /// FW8): armed, the motor waits for a throw.
    pub struct FwLaunchParams in "Plane launch detection", class PLANE {
        /// Launch detection: 1 the motor stays stopped after arming until a throw is detected, 0 off (PX4 FW_LAUN_DETCN_ON)
        pub detcn_on: i32 = 0 as "FW_LAUN_DETCN_ON", range 0..=1;
        /// Launch detection: forward acceleration of a throw (PX4 FW_LAUN_AC_THLD)
        pub ac_thld_mps2: f32 = 30.0 as "FW_LAUN_AC_THLD", range 5.0..=100.0, unit "m/s^2";
        /// Launch detection: time the acceleration stays above the threshold (PX4 FW_LAUN_AC_T)
        pub ac_t_s: f32 = 0.05 as "FW_LAUN_AC_T", range 0.0..=1.0, unit "s";
        /// Launch detection: delay from the detection to the motor (PX4 FW_LAUN_MOT_DEL)
        pub mot_del_s: f32 = 0.0 as "FW_LAUN_MOT_DEL", range 0.0..=10.0, unit "s";
    }
}

oxi_params::group! {
    /// Plane: navigation, the guidance and the acceptance of its targets
    /// (ADR-0060): PX4's names and defaults.
    pub struct FwNavParams in "Plane navigation", class PLANE {
        /// Plane navigation: horizontal acceptance radius of a waypoint; the guidance's switch distance is used when larger (PX4 NAV_ACC_RAD)
        pub acc_rad_m: f32 = 10.0 as "NAV_ACC_RAD", range 0.05..=200.0, unit "m";
        /// Plane navigation: loiter radius of Hold, PositionHold, Return over home and a waypoint with a hold time; negative counter-clockwise (PX4 NAV_LOITER_RAD)
        pub loiter_rad_m: f32 = 80.0 as "NAV_LOITER_RAD", range -1000.0..=1000.0, unit "m";
        /// Plane navigation: vertical acceptance radius of a waypoint and of Return's climb (PX4 NAV_FW_ALT_RAD)
        pub fw_alt_rad_m: f32 = 10.0 as "NAV_FW_ALT_RAD", range 0.05..=200.0, unit "m";
        /// Plane guidance: period of the path-following law; longer is gentler (PX4 NPFG_PERIOD)
        pub npfg_period_s: f32 = 10.0 as "NPFG_PERIOD", range 1.0..=100.0, unit "s";
        /// Plane guidance: damping ratio of the path-following law (PX4 NPFG_DAMPING)
        pub npfg_damping: f32 = 0.7 as "NPFG_DAMPING", range 0.1..=1.0;
    }
}

oxi_params::group! {
    /// Plane: take-off, landing, the landed detection and Return's
    /// descent (ADR-0060 PN2, PN3): PX4's names and defaults.
    pub struct FwLandParams in "Plane take-off and landing", class PLANE {
        /// Plane: height above home of the Takeoff mode (PX4 MIS_TAKEOFF_ALT, its fixed-wing default)
        pub tko_alt_m: f32 = 25.0 as "MIS_TAKEOFF_ALT", range 1.0..=200.0, unit "m";
        /// Plane take-off: lowest pitch of the climb-out, and the pitch held in the hand before the throw (PX4 FW_TKO_PITCH_MIN)
        pub tko_pitch_min_deg: f32 = 10.0 as "FW_TKO_PITCH_MIN", range -5.0..=45.0, unit "deg";
        /// Plane landing: glide slope of the approach; its sink rate at FW_AIRSPD_TRIM in the descending circle (PX4 FW_LND_ANG)
        pub lnd_ang_deg: f32 = 5.0 as "FW_LND_ANG", range 1.0..=15.0, unit "deg";
        /// Plane landing: height above the ground the flare starts at, at least (PX4 FW_LND_FLALT)
        pub flalt_m: f32 = 0.5 as "FW_LND_FLALT", range 0.0..=25.0, unit "m";
        /// Plane landing: lowest pitch in the flare (PX4 FW_LND_FL_PMIN)
        pub fl_pmin_deg: f32 = 2.5 as "FW_LND_FL_PMIN", range -5.0..=15.0, unit "deg";
        /// Plane landing: highest pitch in the flare (PX4 FW_LND_FL_PMAX)
        pub fl_pmax_deg: f32 = 15.0 as "FW_LND_FL_PMAX", range 0.0..=45.0, unit "deg";
        /// Plane landing: sink rate the flare aims for at the ground; more sink raises the nose, a climb lowers it (PX4 FW_LND_FL_SINK)
        pub fl_sink_mps: f32 = 0.25 as "FW_LND_FL_SINK", range 0.0..=2.0, unit "m/s";
        /// Plane landing: height of home above the ground, where the plane was armed (in the hand for a hand launch, 0 armed on the ground); the landing's ground is home less this when no range sensor sees it (no PX4 equivalent: PX4's home is on the ground)
        pub home_agl_m: f32 = 1.5 as "FW_LND_HOME_AGL", range 0.0..=10.0, unit "m";
        /// Plane Return: height above home of its circle over home, when the return height is higher (PX4 RTL_DESCEND_ALT)
        pub rtl_descend_alt_m: f32 = 30.0 as "RTL_DESCEND_ALT", range 2.0..=500.0, unit "m";
        /// Plane landed detection: highest ground speed of a landed plane, 0.7 of it without an airspeed sensor (PX4 LNDFW_VEL_XY_MAX)
        pub vel_xy_max_mps: f32 = 5.0 as "LNDFW_VEL_XY_MAX", range 0.5..=10.0, unit "m/s";
        /// Plane landed detection: highest climb or sink rate of a landed plane (PX4 LNDFW_VEL_Z_MAX)
        pub vel_z_max_mps: f32 = 1.0 as "LNDFW_VEL_Z_MAX", range 0.1..=20.0, unit "m/s";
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
