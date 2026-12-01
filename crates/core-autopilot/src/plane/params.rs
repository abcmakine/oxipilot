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
