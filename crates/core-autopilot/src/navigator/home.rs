// SPDX-License-Identifier: BSD-3-Clause
//! Home: where it is recorded (at arming, at the first valid position).
//! While disarmed its altitude follows the estimate (`Autopilot::step`).

use super::*;

impl Navigator {
    /// At arming: home is here when the position is valid (else none
    /// until the first valid position), and its altitude is the ground's.
    pub(crate) fn home_at_arming(&mut self, st: &core_types::State) {
        self.home_ne = st
            .flags
            .supports_position_control()
            .then_some([st.pos_ned_m.x, st.pos_ned_m.y]);
        self.home_alt_m = st.altitude_m();
    }

    /// There was no position at arming: the first valid position becomes
    /// home. On the ground it is the take-off point; in the air it is
    /// where the vehicle is now, and the vertical reference stays the
    /// arming point, so the ceiling does not move up with it (ADR-0035
    /// amendment).
    pub(crate) fn home_at_first_position(&mut self, st: &core_types::State, landed: bool) {
        self.home_ne = Some([st.pos_ned_m.x, st.pos_ned_m.y]);
        if landed {
            self.home_alt_m = st.altitude_m();
        }
    }
}
