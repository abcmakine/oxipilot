// SPDX-License-Identifier: BSD-3-Clause
//! The controllers' parameters (ADR-0043): groups declared beside the code that reads them and
//! composed into the core's table, `core_autopilot::params::Params`.

oxi_params::group! {
    /// Rate controller.
    pub struct RateParams in "Rate controller", class MULTIROTOR {
        /// Roll and pitch rate P: normalised torque per rad/s of rate error (PX4 MC_ROLLRATE_P and
        /// MC_PITCHRATE_P, one value for both; PX4's default). Depends on the vehicle class: PX4's
        /// Crazyflie airframe flies 0.07
        pub rp_p: f32 = 0.15 as "RATE_RP_P", range 0.01..=0.6;
        /// Roll and pitch rate I: normalised torque per rad of integrated rate error (PX4 MC_ROLLRATE_I
        /// and MC_PITCHRATE_I; PX4's default). The integrator is limited to 0.3 and frozen while the
        /// thrust says maybe landed
        pub rp_i: f32 = 0.2 as "RATE_RP_I", range 0.0..=2.0;
        /// Roll and pitch rate D: normalised torque per rad/s2, on the filtered gyro (PX4 MC_ROLLRATE_D
        /// and MC_PITCHRATE_D; PX4's default). PX4's Crazyflie airframe flies 0.002
        pub rp_d: f32 = 0.003 as "RATE_RP_D", range 0.0..=0.03;
        /// Yaw rate P (PX4 MC_YAWRATE_P; PX4's default)
        pub y_p: f32 = 0.2 as "RATE_Y_P", range 0.0..=3.0;
        /// Yaw rate I (PX4 MC_YAWRATE_I; PX4's default)
        pub y_i: f32 = 0.1 as "RATE_Y_I", range 0.0..=1.0;
        /// Main gyro low-pass cutoff from the next boot (second order). The rate loop's P and D act on
        /// the filtered gyro. Lower is smoother and slower (PX4 IMU_GYRO_CUTOFF and its default);
        /// small, stiff frames fly higher
        pub gyro_lpf_hz: f32 = 40.0 as "GYRO_LPF_HZ", range 10.0..=200.0, unit "Hz", flags [DISARMED_ONLY];
        /// Low-pass cutoff on the rate loop's D term (the derivative of the filtered gyro), from the
        /// next boot (PX4 IMU_DGYRO_CUTOFF and its default). Lower is quieter motors and less phase
        /// margin; PX4's Crazyflie airframe flies 70
        pub gyro_dlpf_hz: f32 = 20.0 as "GYRO_DLPF_HZ", range 10.0..=200.0, unit "Hz", flags [DISARMED_ONLY];
        /// RPM notch on the gyro: 0 (default) off; 1 notches that follow each motor's speed, which
        /// needs bidirectional DShot (MOT_BIDIR 1) and MOT_POLES right. A motor without a fresh reply
        /// is not notched (PX4 IMU_GYRO_DNF_EN bit 0)
        pub rpm_en: i32 = 0 as "GYRO_RPM_EN", range 0..=1, flags [DISARMED_ONLY];
        /// RPM notch: harmonics notched per motor, the rotor frequency and its multiples (PX4
        /// IMU_GYRO_DNF_HMC and its default; ours stops at 3)
        pub rpm_hmc: i32 = 3 as "GYRO_RPM_HMC", range 1..=3, flags [DISARMED_ONLY];
        /// RPM notch: lowest notch frequency; a harmonic below it (a stopped or idling motor) is not
        /// notched (PX4 IMU_GYRO_DNF_MIN and its default)
        pub rpm_min_hz: f32 = 25.0 as "GYRO_RPM_MIN", range 10.0..=200.0, unit "Hz";
    }
}

oxi_params::group! {
    /// Manual (rate) mode.
    pub struct ManualParams in "Manual (rate) mode", class MULTIROTOR {
        /// Manual (rate) mode: roll and pitch rate at full stick; nothing levels the vehicle (PX4
        /// MC_ACRO_R_MAX)
        pub rate_dps: f32 = 100.0 as "ACRO_RATE", range 30.0..=1000.0, unit "deg/s";
        /// Manual (rate) mode: yaw rate at full stick (PX4 MC_ACRO_Y_MAX)
        pub yaw_rate_dps: f32 = 100.0 as "ACRO_YAW_RATE", range 30.0..=1000.0, unit "deg/s";
        /// Manual (rate) mode: roll and pitch stick expo, 0 linear, 1 cubic: softer around centre, same
        /// rate at full stick (PX4 MC_ACRO_EXPO)
        pub expo: f32 = 0.0 as "ACRO_EXPO", range 0.0..=1.0;
        /// Manual (rate) mode: yaw stick expo (PX4 MC_ACRO_EXPO_Y)
        pub expo_y: f32 = 0.0 as "ACRO_EXPO_Y", range 0.0..=1.0;
    }
}

oxi_params::group! {
    /// Stabilize.
    pub struct StabilizeParams in "Stabilize", class MULTIROTOR {
        /// Stabilize: tilt at full roll/pitch stick
        pub tilt_max_deg: f32 = 35.0 as "STAB_TILT_MAX", range 5.0..=60.0, unit "deg";
        /// Yaw rate at full yaw stick
        pub yaw_rate_dps: f32 = 150.0 as "STAB_YAW_RATE", range 10.0..=360.0, unit "deg/s";
    }
}

oxi_params::group! {
    /// AltHold.
    pub struct AltitudeParams in "AltHold", class MULTIROTOR {
        /// AltHold: climb rate at full stick (PX4 MPC_Z_VEL_MAX_UP)
        pub vel_up_mps: f32 = 3.0 as "ALT_VEL_UP", range 0.5..=8.0, unit "m/s";
        /// AltHold: descent rate at full stick; also an automatic landing's descent above LAND_SLOW_ALT
        /// (PX4 MPC_Z_VEL_MAX_DN, which PX4's landing uses the same way)
        pub vel_down_mps: f32 = 1.5 as "ALT_VEL_DOWN", range 0.3..=5.0, unit "m/s";
    }
}

oxi_params::group! {
    /// PositionHold.
    pub struct PositionParams in "PositionHold", class MULTIROTOR {
        /// PositionHold: speed at full stick
        pub vel_max_mps: f32 = 10.0 as "POS_VEL_MAX", range 0.5..=15.0, unit "m/s";
        /// PositionHold/Return: maximum tilt (PX4 MPC_TILTMAX_AIR)
        pub tilt_max_deg: f32 = 45.0 as "POS_TILT_MAX", range 5.0..=45.0, unit "deg";
        /// PositionHold: horizontal braking acceleration; the outward speed near the geofence radius is
        /// the one that stops at this rate in the distance left (PX4 MPC_ACC_HOR)
        pub acc_hor_mps2: f32 = 3.0 as "POS_ACC_HOR", range 2.0..=15.0, unit "m/s^2";
        /// PositionHold: horizontal jerk; the braking acceleration near the geofence is taken as
        /// reached 2 POS_ACC_HOR / POS_JERK_MAX late (PX4 MPC_JERK_MAX)
        pub jerk_max_mps3: f32 = 8.0 as "POS_JERK_MAX", range 0.5..=500.0, unit "m/s^3";
        /// Mission: horizontal cruise speed between waypoints, until a DO_CHANGE_SPEED changes it;
        /// capped by POS_VEL_MAX, reached and shed at POS_ACC_HOR (PX4 MPC_XY_CRUISE)
        pub cruise_mps: f32 = 5.0 as "MIS_VEL_CRUISE", range 0.5..=15.0, unit "m/s";
    }
}
