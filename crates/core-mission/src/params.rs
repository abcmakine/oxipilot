// SPDX-License-Identifier: BSD-3-Clause
//! Return, take-off and landing parameters (ADR-0043): groups declared beside the code that reads them and
//! composed into the core's table, `core_autopilot::params::Params`.

oxi_params::group! {
    /// Return.
    pub struct ReturnParams in "Return", class MULTIROTOR {
        /// Return: height above home (PX4 RTL_RETURN_ALT)
        pub return_alt_m: f32 = 60.0 as "RTL_RETURN_ALT", range 2.0..=120.0, unit "m";
        /// Return: loiter over home before landing
        pub loiter_s: f32 = 0.0 as "RTL_LOITER_T", range 0.0..=60.0, unit "s";
        /// Return: climb rate
        pub climb_vel_mps: f32 = 3.0 as "RTL_CLIMB_VEL", range 0.5..=8.0, unit "m/s";
    }
}

oxi_params::group! {
    /// Take-off and landing.
    pub struct LandingParams in "Take-off and landing", class MULTIROTOR {
        /// Take-off height: a take-off command (MAVLink NAV_TAKEOFF) that gives no height (NaN) climbs
        /// to this height above the ground reference; one that gives a height climbs to that, below the
        /// fence ceiling (PX4 MIS_TAKEOFF_ALT)
        pub takeoff_alt_max_m: f32 = 2.5 as "TKO_ALT_MAX", range 0.1..=50.0, unit "m";
        /// Automatic landing: height above home below which the descent slows from ALT_VEL_DOWN,
        /// reaching FS_DESCENT_VEL at LAND_FINAL_ALT (PX4 MPC_LAND_ALT1); read as at least
        /// LAND_FINAL_ALT
        pub slow_alt_m: f32 = 10.0 as "LAND_SLOW_ALT", range 0.0..=122.0, unit "m";
        /// Automatic landing: height above home below which the descent is FS_DESCENT_VEL (PX4
        /// MPC_LAND_ALT2)
        pub final_alt_m: f32 = 5.0 as "LAND_FINAL_ALT", range 0.0..=122.0, unit "m";
        /// Automatic landing: height above the ground, measured by a downward range sensor, below
        /// which the descent crawls at LAND_CRAWL_VEL (PX4 MPC_LAND_ALT3); without a valid range
        /// sample not used
        pub crawl_alt_m: f32 = 1.0 as "LAND_CRAWL_ALT", range 0.0..=122.0, unit "m";
        /// Automatic landing: descent rate below LAND_CRAWL_ALT with a valid range sample (PX4
        /// MPC_LAND_CRWL)
        pub crawl_vel_mps: f32 = 0.3 as "LAND_CRAWL_VEL", range 0.1..=10.0, unit "m/s";
    }
}
