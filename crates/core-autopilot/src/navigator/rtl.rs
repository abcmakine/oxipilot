// SPDX-License-Identifier: BSD-3-Clause
//! Return: its phases (climb in place, go home, wait over home, descend),
//! their targets, and the measurement of its progress check (D7c). What
//! a stalled Return becomes (Land, the fence's forced landing) is the
//! failsafe's (`failsafe.rs`).

use super::*;

impl Navigator {
    /// Starts Return: climbs in place to the return altitude,
    /// `return_alt_m` above home or the present height if higher, never
    /// above the fence ceiling (`ceiling_m` above home). `current` is the
    /// climb's point, `next` home at that height.
    pub(crate) fn begin_return(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        return_alt_m: f32,
        ceiling_m: Option<f32>,
    ) {
        self.rtl_alt_m = st.altitude_m().max(self.home_alt_m + return_alt_m);
        if let Some(ceiling) = ceiling_m {
            // Never return above the fence ceiling.
            self.rtl_alt_m = self.rtl_alt_m.min(self.home_alt_m + ceiling);
        }
        let climb = Vec3::new(st.pos_ned_m.x, st.pos_ned_m.y, -self.rtl_alt_m);
        let sp = self.point(SetpointKind::Position, climb, st);
        self.set_current(sp);
        self.triplet.next = self.home_point(SetpointKind::Position, st);
        self.rtl_phase = RtlPhase::Climb;
        self.rtl_phase_since = t;
        self.restart_return_check(t);
    }

    /// Return's phase transitions; `loiter` the wait over home. The new
    /// phase, if it changed: at the end of the climb `current` is home
    /// at the return height (a new point), over home it becomes a Loiter
    /// and then a Land there (the same point).
    pub(crate) fn advance_return(
        &mut self,
        t: Timestamp,
        st: &core_types::State,
        loiter: Duration,
    ) -> Option<RtlPhase> {
        let home = self.home_ne?;
        let next = match self.rtl_phase {
            RtlPhase::Climb if st.altitude_m() >= self.rtl_alt_m - 0.5 => Some(RtlPhase::Return),
            RtlPhase::Return => {
                let d = libm::sqrtf(
                    (st.pos_ned_m.x - home[0]) * (st.pos_ned_m.x - home[0])
                        + (st.pos_ned_m.y - home[1]) * (st.pos_ned_m.y - home[1]),
                );
                let v = libm::sqrtf(st.ground_speed_squared());
                (d < self.profile.return_arrive_radius_m
                    && v < self.profile.return_arrive_speed_mps)
                    .then_some(RtlPhase::Loiter)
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
            let (now, after) = match n {
                RtlPhase::Return => (SetpointKind::Position, SetpointKind::Loiter),
                RtlPhase::Loiter => (SetpointKind::Loiter, SetpointKind::Land),
                RtlPhase::Climb | RtlPhase::Descend => (SetpointKind::Land, SetpointKind::Idle),
            };
            let sp = self.home_point(now, st);
            self.set_current(sp);
            if after != SetpointKind::Idle {
                self.triplet.next = self.home_point(after, st);
            }
        }
        next
    }

    /// Home at the return height as a set point of `kind` (invalid
    /// without a home).
    fn home_point(&self, kind: SetpointKind, st: &core_types::State) -> Setpoint {
        self.home_ne.map_or(Setpoint::INVALID, |h| {
            self.point(kind, Vec3::new(h[0], h[1], -self.rtl_alt_m), st)
        })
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
