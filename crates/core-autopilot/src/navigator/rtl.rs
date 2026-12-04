// SPDX-License-Identifier: BSD-3-Clause
//! Return: its phases (climb in place, go home, wait over home, descend),
//! their targets, and the measurement of its progress check (D7c). What
//! a stalled Return becomes (Land, the fence's forced landing) is the
//! failsafe's (`failsafe.rs`).

use super::*;

impl Navigator {
    /// Starts Return: climbs in place to the return altitude,
    /// `return_alt_m` above home or the present height if higher, never
    /// above the fence ceiling (`ceiling_m` above home).
    pub(crate) fn begin_return(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        return_alt_m: f32,
        ceiling_m: Option<f32>,
        pos_sp_ne: &mut [f32; 2],
        alt_sp: &mut f32,
    ) {
        *pos_sp_ne = [st.pos_ned_m.x, st.pos_ned_m.y];
        self.rtl_alt_m = st.altitude_m().max(self.home_alt_m + return_alt_m);
        if let Some(ceiling) = ceiling_m {
            // Never return above the fence ceiling.
            self.rtl_alt_m = self.rtl_alt_m.min(self.home_alt_m + ceiling);
        }
        *alt_sp = self.rtl_alt_m;
        self.rtl_phase = RtlPhase::Climb;
        self.rtl_phase_since = t;
        self.restart_return_check(t);
    }

    /// Return's phase transitions; `loiter` the wait over home. Whether
    /// the phase changed.
    pub(crate) fn advance_return(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        loiter: Duration,
        pos_sp_ne: &mut [f32; 2],
    ) -> bool {
        let Some(home) = self.home_ne else {
            return false;
        };
        let next = match self.rtl_phase {
            RtlPhase::Climb if st.altitude_m() >= self.rtl_alt_m - 0.5 => {
                *pos_sp_ne = home;
                Some(RtlPhase::Return)
            }
            RtlPhase::Return => {
                let d = libm::sqrtf(
                    (st.pos_ned_m.x - home[0]) * (st.pos_ned_m.x - home[0])
                        + (st.pos_ned_m.y - home[1]) * (st.pos_ned_m.y - home[1]),
                );
                let v = libm::sqrtf(st.ground_speed_squared());
                (d < RTL_ARRIVE_RADIUS_M && v < RTL_ARRIVE_SPEED_MPS).then_some(RtlPhase::Loiter)
            }
            RtlPhase::Loiter if t.duration_since(self.rtl_phase_since) >= loiter => {
                Some(RtlPhase::Descend)
            }
            RtlPhase::Climb | RtlPhase::Loiter | RtlPhase::Descend => None,
        };
        if let Some(n) = next {
            self.rtl_phase = n;
            self.rtl_phase_since = t;
            self.restart_return_check(t);
        }
        next.is_some()
    }

    /// Whether Return's progress check is due now: in the climb or the
    /// cruise, with a home, once every [`RTL_CHECK_PERIOD`]. `Some(true)`
    /// when climbing.
    pub(crate) fn return_check_due(&self, t: Timestamp) -> Option<bool> {
        let climbing = self.rtl_phase == RtlPhase::Climb;
        if !(climbing || self.rtl_phase == RtlPhase::Return) || self.home_ne.is_none() {
            return None;
        }
        if t < self.rtl_check_t || t.duration_since(self.rtl_check_t) < RTL_CHECK_PERIOD {
            return None;
        }
        Some(climbing)
    }

    /// The progress check's measurement: the height (climbing) or the
    /// distance to home (cruise).
    pub(crate) fn return_progress(&self, st: &core_types::State, climbing: bool) -> f32 {
        if climbing {
            st.altitude_m()
        } else {
            let home = self.home_ne.unwrap_or([f32::NAN; 2]);
            let (n, e) = (st.pos_ned_m.x - home[0], st.pos_ned_m.y - home[1]);
            libm::sqrtf(n * n + e * e)
        }
    }

    /// One second of Return's progress check: `now` the height (climbing)
    /// or the distance to home (cruise). Whether the count of bad seconds
    /// has reached its limit.
    pub(crate) fn return_stalled(&mut self, t: Timestamp, now: f32, climbing: bool) -> bool {
        let before = self.rtl_check_ref;
        self.rtl_check_t = t;
        self.rtl_check_ref = now;
        if !(before.is_finite() && now.is_finite()) {
            return false;
        }
        let (gained, min, limit) = if climbing {
            (now - before, RTL_CLIMB_MIN_M, RTL_CLIMB_STALL_S)
        } else {
            (before - now, RTL_PROGRESS_MIN_M, RTL_PROGRESS_STALL_S)
        };
        self.rtl_bad_s = if gained < min {
            self.rtl_bad_s.saturating_add(1)
        } else {
            self.rtl_bad_s.saturating_sub(1)
        };
        self.rtl_bad_s >= limit
    }

    /// Starts Return's progress check afresh (a new Return or phase).
    pub(crate) const fn restart_return_check(&mut self, t: Timestamp) {
        self.rtl_check_t = t;
        self.rtl_check_ref = f32::NAN;
        self.rtl_bad_s = 0;
    }
}
