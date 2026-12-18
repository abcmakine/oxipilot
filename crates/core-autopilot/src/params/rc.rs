// SPDX-License-Identifier: BSD-3-Clause
//! Radio-control parameters read as a whole: the stick map, the mode
//! positions, and whether the channels and switch bands are valid.

use super::*;

impl RcParams {
    /// `RC_MAP_ROLL`, `RC_MAP_PITCH`, `RC_MAP_THR`, `RC_MAP_YAW`: 1-based
    /// receiver channels in AETR order.
    #[must_use]
    pub const fn map(&self) -> [i32; 4] {
        [self.map_roll, self.map_pitch, self.map_thr, self.map_yaw]
    }

    /// `RC_MODE1` .. `RC_MODE6`: the mode of each switch position.
    #[must_use]
    pub const fn modes(&self) -> [i32; MODE_POSITIONS] {
        [
            self.mode1, self.mode2, self.mode3, self.mode4, self.mode5, self.mode6,
        ]
    }
}

/// The four sticks and the switches each have their own channel (a switch
/// set to 0 is unused), and an assigned arm, kill or return switch has a
/// band that can be on (`LO < HI`).
#[must_use]
pub fn rc_channels_valid(p: &Params) -> bool {
    let mut used = 0u32;
    let rc = &p.rc;
    let bands = [
        (rc.arm_ch, rc.arm_lo_us, rc.arm_hi_us),
        (rc.kill_ch, rc.kill_lo_us, rc.kill_hi_us),
        (rc.rtl_ch, rc.rtl_lo_us, rc.rtl_hi_us),
    ];
    if bands.iter().any(|&(ch, lo, hi)| ch != 0 && lo >= hi) {
        return false;
    }
    let chans = rc
        .map()
        .into_iter()
        .chain([rc.arm_ch, rc.mode_ch, rc.rtl_ch, rc.kill_ch]);
    for c in chans {
        if c == 0 {
            continue;
        }
        let Some(bit) = u32::try_from(c).ok().filter(|c| *c < 32).map(|c| 1 << c) else {
            return false;
        };
        if used & bit != 0 {
            return false;
        }
        used |= bit;
    }
    true
}

/// The flight mode of an `RC_MODEn` value (the heartbeat's mode numbers,
/// [`FlightMode::from_selected_code`]).
#[must_use]
pub const fn mode_from_code(c: i32) -> Option<FlightMode> {
    FlightMode::from_selected_code(c)
}

#[cfg(test)]
mod tests;
