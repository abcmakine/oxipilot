// SPDX-License-Identifier: BSD-3-Clause
//! The crash guards' parameters (ADR-0043), a group of the core's table
//! ([`crate::params::Params`]). The runaway take-off guard has none: it is
//! always on.

oxi_params::group! {
    /// Crash protection.
    pub struct CrashParams in "Crash protection", class MULTIROTOR {
        /// The tilt cut-off in the air (a tilt beyond 60 degrees, or STAB_TILT_MAX + 20, for 0.3 s
        /// disarms). 0 (default, as Betaflight): off. 1: from arming until 4 s after the take-off,
        /// in the self-levelling modes (PX4's attitude failure disarm in its first seconds). 2: the
        /// whole flight in the self-levelling modes. 3: as 2, and in Manual (rate) too from arming
        /// until 4 s after the take-off
        pub crash_air: i32 = 0 as "CRASH_AIR", range 0..=3, flags [DISARMED_ONLY];
        /// Guards on the ground. 0 (default, as Betaflight): none. 1: disarm when no take-off follows
        /// within 10 s of arming (PX4 COM_DISARM_PRFLT). 2: as 1, and an impact (a sharp accelerometer
        /// jerk with the throttle stick at the bottom and the other sticks centred, after the
        /// take-off) latches landed at once and clears the rate integrator; lying upside down (tilt
        /// beyond 90 degrees, still, at 1 g, throttle stick at the bottom) for 1 s disarms, in every
        /// mode. 3: as 2, but an impact disarms instead of latching landed
        pub crash_gnd: i32 = 0 as "CRASH_GND", range 0..=3, flags [DISARMED_ONLY];
    }
}
