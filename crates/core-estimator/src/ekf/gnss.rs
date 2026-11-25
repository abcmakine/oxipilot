// SPDX-License-Identifier: BSD-3-Clause
//! GNSS position and velocity fusion at the delayed horizon (ADR-0041
//! part 2, "GNSS position and velocity", and part 8; package E3), as EKF2
//! does it (`controlGpsFusion`, read 2026-11-25).
//!
//! **Queue.** A receiver sample is first checked (`checks.rs`, PX4's GNSS
//! checks, in the current half); it enters the queue with the result, its
//! time less the receiver delay (`SENS_GNSS0_DELAY`, 110 ms, which PX4
//! applies before EKF2) and half the average filter period, when it is at
//! least the minimum observation interval after the newest entry. At each
//! period the newest entry at or before the horizon is taken.
//!
//! **Each sample taken.** It is *accepted* if the checks passed and every
//! velocity component is within `VEL_LIM`; while GNSS is used and nothing
//! has been accepted for 7 s (`reset_timeout_max`) all GNSS fusion stops,
//! as it does when no sample has been pushed for 7 s.
//!
//! - *Velocity:* observation the receiver's velocity, variance
//!   `max(sacc, GPS_V_NOISE, 0.01)^2`, the down axis `1.5^2` times that;
//!   innovation the state less the observation, its variance the state's
//!   plus the observation's, gate `max(GPS_V_GATE, 1)` SD, rejected if any
//!   axis fails. With bad vertical acceleration, a rejected down axis whose
//!   horizontal axes pass is accepted (its innovation clipped to the gate
//!   in the status) if the speed accuracy passes its strict check; the
//!   fusion recomputes every innovation from the state, as EKF2's does.
//! - *Position:* the receiver's position in the local frame; variance
//!   `max(hacc, GPS_P_NOISE)^2` (at least `0.01^2`), its noise capped at
//!   `NOAID_NOISE` when no other horizontal aiding fuses; gate
//!   `max(GPS_P_GATE, 1)` SD.
//!
//! **Control** (velocity first, then position; each needs its `GPS_CTRL`
//! bit, tilt and yaw aligned, and no GNSS fault):
//!
//! - *Running:* a sample that passes is fused, one scalar per axis, the
//!   innovation recomputed from the state before each axis. After 7 s
//!   without a fusion the source is reset to the measurement if the mode
//!   allows it, otherwise stopped; a position that may not be reset also
//!   marks the receiver faulty.
//! - *Starting:* fused if both horizontal test ratios pass (and the yaw
//!   was aligned in the previous period), otherwise reset to the
//!   measurement if the mode allows; without a local origin the position
//!   is always reset, which fixes the origin (`reset.rs`). A position
//!   start clears the fault.
//! - *`GPS_MODE` 0 (automatic):* a reset is allowed unless another source
//!   of the same kind (position, or velocity) fuses. *1 (dead
//!   reckoning):* a reset is allowed only if no other horizontal source
//!   fuses at all, so while the velocity still fuses a refused position
//!   is not reset but stopped and the receiver marked faulty; the faulty
//!   receiver's velocity stops too, and the position starts again only
//!   with an innovation that passes.
//!
//! **Schedule** (E3 notes in ADR-0041): the control decides in one unit
//! and queues its scalar fusions and resets as operations in EKF2's
//! order; they run in that order at the same horizon, at most
//! `Config::fusions_per_unit` scalars per unit (`filter.rs`).
//!
//! **GNSS height** is `gnss_hgt.rs` (package E3b): it takes the sample
//! this control accepted, in the height unit.
//!
//! **Not carried over** (DL142): the antenna lever arm (`SENS_GNSS0_OFF*`
//! and `IMU_POS_*`, zero by default), a second receiver, GNSS yaw, and the
//! EKF-GSF yaw estimator with its emergency reset (ADR-0041 part 9).

use super::buffer::Stamped;
use super::filter::{Config, DelayedHalf, Queues};
use super::fuse::{Fusion, SparseRow};
use super::imu::ImuEntry;
use super::state::{POS, VEL};
use core_types::Vec3;

/// `GPS_CTRL` bit: horizontal position.
pub const GPS_CTRL_HPOS: u8 = 1;
/// `GPS_CTRL` bit: height (`gnss_hgt.rs`).
pub const GPS_CTRL_VPOS: u8 = 2;
/// `GPS_CTRL` bit: 3D velocity.
pub const GPS_CTRL_VEL: u8 = 4;
/// Horizontal dead reckoning allowed before a reset or a stop, us (EKF2's
/// `reset_timeout_max`).
pub const RESET_TIMEOUT_MAX_US: u64 = 7_000_000;
/// A source no longer counts as aiding this long after its last fusion,
/// us (EKF2's `no_aid_timeout_max`).
pub const NO_AID_TIMEOUT_MAX_US: u64 = 1_000_000;
/// Longest expected interval between GNSS samples, us (EKF2's
/// `GNSS_MAX_INTERVAL`).
pub const GNSS_MAX_INTERVAL_US: u64 = 500_000;

/// `GPS_MODE`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GnssMode {
    /// 0: reset on a fusion timeout when no other source of the same kind
    /// fuses.
    Auto,
    /// 1: reset only when no other horizontal source fuses; a drifting
    /// receiver is marked faulty instead.
    DeadReckoning,
}

/// One GNSS sample in the queue.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssEntry {
    /// Time (receiver delay and half a period removed), us.
    pub t_us: u64,
    /// Latitude, 1e-7 degree.
    pub lat_1e7: i32,
    /// Longitude, 1e-7 degree.
    pub lon_1e7: i32,
    /// Height above the ellipsoid, mm.
    pub alt_mm: i32,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: Vec3,
    /// Horizontal position accuracy, m.
    pub hacc_m: f32,
    /// Vertical position accuracy, m.
    pub vacc_m: f32,
    /// Speed accuracy, m/s.
    pub sacc_mps: f32,
    /// The quality checks passed.
    pub usable: bool,
    /// The speed accuracy passes its strict check (or the check is off).
    pub sacc_passes_strict: bool,
}

impl GnssEntry {
    /// Storage filler.
    pub const ZERO: Self = Self {
        t_us: 0,
        lat_1e7: 0,
        lon_1e7: 0,
        alt_mm: 0,
        vel_ned_mps: Vec3::ZERO,
        hacc_m: 0.0,
        vacc_m: 0.0,
        sacc_mps: 0.0,
        usable: false,
        sacc_passes_strict: false,
    };
}

impl Stamped for GnssEntry {
    fn t_us(&self) -> u64 {
        self.t_us
    }
}

/// The status of one aid source of `M` axes (EKF2's
/// `estimator_aid_source*d`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aid<const M: usize> {
    /// Observation.
    pub observation: [f32; M],
    /// Observation variance.
    pub obs_var: [f32; M],
    /// Innovation (predicted less observed).
    pub innovation: [f32; M],
    /// Innovation variance.
    pub innov_var: [f32; M],
    /// Test ratio per axis.
    pub test_ratio: [f32; M],
    /// Some axis failed its gate or is not finite.
    pub rejected: bool,
    /// Fused (or reset to) in the last period it was used.
    pub fused: bool,
    /// Horizon time of the last fusion or reset, us (0: never).
    pub time_last_fuse_us: u64,
}

impl<const M: usize> Default for Aid<M> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const M: usize> Aid<M> {
    /// Nothing seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            observation: [0.0; M],
            obs_var: [0.0; M],
            innovation: [0.0; M],
            innov_var: [0.0; M],
            test_ratio: [0.0; M],
            rejected: false,
            fused: false,
            time_last_fuse_us: 0,
        }
    }

    /// EKF2's `updateAidSourceStatus` (without the filtered values).
    pub fn update(
        &mut self,
        obs: [f32; M],
        obs_var: [f32; M],
        innov: [f32; M],
        innov_var: [f32; M],
        gate_sd: f32,
    ) {
        let mut rejected = false;
        for k in 0..M {
            let tr = innov[k] * innov[k] / (gate_sd * gate_sd * innov_var[k]);
            self.test_ratio[k] = tr;
            self.observation[k] = obs[k];
            self.obs_var[k] = obs_var[k];
            self.innovation[k] = innov[k];
            self.innov_var[k] = innov_var[k];
            if tr.is_nan() || tr > 1.0 || !innov[k].is_finite() || !innov_var[k].is_finite() {
                rejected = true;
            }
        }
        self.rejected = rejected;
    }

    /// The state was reset to the observation (EKF2's
    /// `resetAidSourceStatusZeroInnovation`).
    pub fn reset_zero_innovation(&mut self, t_us: u64) {
        self.time_last_fuse_us = t_us;
        self.innovation = [0.0; M];
        self.innov_var = self.obs_var;
        self.test_ratio = [0.0; M];
        self.rejected = false;
        self.fused = true;
    }

    /// Both horizontal test ratios below one.
    #[must_use]
    pub fn horizontal_passes(&self) -> bool {
        M >= 2 && self.test_ratio[0] < 1.0 && self.test_ratio[1] < 1.0
    }

    /// The norm of the first two innovations.
    #[must_use]
    pub fn horizontal_innovation(&self) -> f32 {
        if M < 2 {
            return 0.0;
        }
        libm::sqrtf(
            self.innovation[0] * self.innovation[0] + self.innovation[1] * self.innovation[1],
        )
    }
}

/// GNSS control state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssControl {
    /// Velocity aid status.
    pub vel: Aid<3>,
    /// Horizontal position aid status (local frame).
    pub pos: Aid<2>,
    /// EKF2's `gnss_vel`: velocity fused.
    pub fusing_vel: bool,
    /// EKF2's `gnss_pos`: horizontal position fused.
    pub fusing_pos: bool,
    /// EKF2's `gnss_fault`.
    pub fault: bool,
    /// The last sample taken passed the checks.
    pub usable: bool,
    /// Horizon time of the last accepted sample, us.
    pub time_last_accepted_us: u64,
    /// The last sample's global position, for a reset.
    pub meas_lat_1e7: i32,
    /// The last sample's longitude, 1e-7 degree.
    pub meas_lon_1e7: i32,
    /// The last sample's height, mm.
    pub meas_alt_mm: i32,
    /// The last sample's vertical accuracy, m.
    pub meas_vacc_m: f32,
    /// A sample was taken this period and accepted (EKF2's
    /// `_gps_data_ready`).
    pub data_ready: bool,
}

impl GnssControl {
    /// Nothing seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            vel: Aid::new(),
            pos: Aid::new(),
            fusing_vel: false,
            fusing_pos: false,
            fault: false,
            usable: false,
            time_last_accepted_us: 0,
            meas_lat_1e7: 0,
            meas_lon_1e7: 0,
            meas_alt_mm: 0,
            meas_vacc_m: 0.0,
            data_ready: false,
        }
    }
}

impl Default for GnssControl {
    fn default() -> Self {
        Self::new()
    }
}

/// One queued operation of the delayed half, run in order at the same
/// horizon (module documentation, "Schedule").
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// One axis of the GNSS velocity.
    FuseGnssVel(u8),
    /// One axis of the GNSS horizontal position.
    FuseGnssPos(u8),
    /// The velocity reset to the GNSS velocity.
    ResetGnssVel,
    /// The horizontal position reset to the GNSS position.
    ResetGnssPos,
    /// One axis of the fake position (`aiding.rs`).
    FuseFakePos(u8),
    /// The fake-position reset (`aiding.rs`).
    ResetFakePos,
    /// The GNSS height (`gnss_hgt.rs`).
    FuseGnssHgt,
    /// The height reset to the GNSS height (`gnss_hgt.rs`).
    ResetGnssHgt,
}

impl Op {
    /// The operation is a scalar fusion (counted against the unit's
    /// budget); a reset is not.
    #[must_use]
    pub const fn is_fusion(self) -> bool {
        matches!(
            self,
            Self::FuseGnssVel(_) | Self::FuseGnssPos(_) | Self::FuseFakePos(_) | Self::FuseGnssHgt
        )
    }
}

/// Most operations a period queues at once (GNSS: 3 + 2 fusions or two
/// resets; in the height unit GNSS height, a fusion and a reset, and fake
/// position, 2 fusions and a reset).
pub const OPS_MAX: usize = 8;

/// The queue of operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ops {
    ops: [Op; OPS_MAX],
    len: u8,
    next: u8,
}

impl Default for Ops {
    fn default() -> Self {
        Self::new()
    }
}

impl Ops {
    /// Empty.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            ops: [Op::ResetGnssVel; OPS_MAX],
            len: 0,
            next: 0,
        }
    }

    /// Appends an operation (dropped if full: never at `OPS_MAX`).
    pub fn push(&mut self, op: Op) {
        if let Some(slot) = self.ops.get_mut(usize::from(self.len)) {
            *slot = op;
            self.len += 1;
        }
    }

    /// The next operation without taking it.
    #[must_use]
    pub fn peek(&self) -> Option<Op> {
        if self.next < self.len {
            self.ops.get(usize::from(self.next)).copied()
        } else {
            None
        }
    }

    /// Takes the next operation; the queue empties after the last.
    pub fn pop(&mut self) -> Option<Op> {
        let op = self.peek()?;
        self.next += 1;
        if self.next >= self.len {
            self.next = 0;
            self.len = 0;
        }
        Some(op)
    }

    /// No operation is waiting.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Operations waiting.
    #[must_use]
    pub const fn pending(&self) -> u8 {
        self.len - self.next
    }

    /// Scalar fusions waiting.
    #[must_use]
    pub fn pending_fusions(&self) -> u8 {
        let mut n = 0;
        for k in self.next..self.len {
            if self.ops.get(usize::from(k)).is_some_and(|o| o.is_fusion()) {
                n += 1;
            }
        }
        n
    }
}

impl<const N: usize> DelayedHalf<N> {
    /// Number of horizontal position sources fusing (EKF2 counts GNSS,
    /// vision, auxiliary global position and beacons; only GNSS exists).
    fn hpos_sources(&self) -> u8 {
        u8::from(self.gnss.fusing_pos)
    }

    /// Number of horizontal velocity sources fusing (GNSS, flow, vision,
    /// air data; only GNSS exists).
    fn hvel_sources(&self) -> u8 {
        u8::from(self.gnss.fusing_vel)
    }

    /// EKF2's `isHorizontalAidingActive`.
    #[must_use]
    pub fn horizontal_aiding_active(&self) -> bool {
        self.hpos_sources() + self.hvel_sources() > 0
    }

    /// EKF2's `isOtherSourceOfHorizontalAidingThan`.
    fn other_horizontal_aiding_than(&self, flag: bool) -> bool {
        let n = self.hpos_sources() + self.hvel_sources();
        if flag { n > 1 } else { n > 0 }
    }

    fn other_hpos_aiding_than(&self, flag: bool) -> bool {
        let n = self.hpos_sources();
        if flag { n > 1 } else { n > 0 }
    }

    fn other_hvel_aiding_than(&self, flag: bool) -> bool {
        let n = self.hvel_sources();
        if flag { n > 1 } else { n > 0 }
    }

    /// EKF2's `isGnssVelResetAllowed`.
    #[must_use]
    pub fn gnss_vel_reset_allowed(&self, cfg: &Config) -> bool {
        if self.gnss.fault {
            return false;
        }
        match cfg.gps_mode {
            // No wind dead reckoning without air data.
            GnssMode::Auto => !self.other_hvel_aiding_than(self.gnss.fusing_vel),
            GnssMode::DeadReckoning => !self.other_horizontal_aiding_than(self.gnss.fusing_vel),
        }
    }

    /// EKF2's `isGnssPosResetAllowed`.
    #[must_use]
    pub fn gnss_pos_reset_allowed(&self, cfg: &Config) -> bool {
        if self.gnss.fault {
            return false;
        }
        match cfg.gps_mode {
            GnssMode::Auto => !self.other_hpos_aiding_than(self.gnss.fusing_pos),
            GnssMode::DeadReckoning => !self.other_horizontal_aiding_than(self.gnss.fusing_pos),
        }
    }

    /// EKF2's `stopGnssFusion`.
    fn stop_gnss(&mut self) {
        self.gnss.fusing_vel = false;
        self.gnss.fusing_pos = false;
        self.stop_gnss_hgt();
    }

    /// EKF2's `controlGpsFusion` (module documentation).
    pub fn control_gnss(&mut self, cfg: &Config, q: &mut Queues, e: &ImuEntry) {
        self.gnss.data_ready = false;
        if cfg.gps_ctrl == 0 {
            self.stop_gnss();
            return;
        }
        let now = self.time_delayed_us;
        let using = self.gnss.fusing_vel || self.gnss.fusing_pos || self.gnss_hgt.fusing;
        let Some(s) = q.gnss.pop_first_older_than(e.t_us) else {
            let recent = q.gnss_last_push_us != 0
                && q.gnss_last_push_us + RESET_TIMEOUT_MAX_US > q.time_latest_us;
            if (self.gnss.fusing_vel || self.gnss.fusing_pos) && !recent {
                self.stop_gnss();
            }
            return;
        };
        let mut ready = true;
        self.gnss.usable = s.usable;
        let v = s.vel_ned_mps;
        let vel_ok = v.is_finite() && v.max_abs() <= cfg.vel_lim_mps;
        if s.usable && vel_ok {
            self.gnss.time_last_accepted_us = now;
        } else {
            ready = false;
            if using && self.timed_out(self.gnss.time_last_accepted_us, RESET_TIMEOUT_MAX_US) {
                self.stop_gnss();
            }
        }
        self.update_gnss_pos(cfg, &s);
        self.update_gnss_vel(cfg, &s);
        self.gnss.meas_vacc_m = s.vacc_m;
        self.gnss.data_ready = ready;
        if ready {
            self.control_gnss_vel(cfg);
            self.control_gnss_pos(cfg);
        }
    }

    /// EKF2's `updateGnssVel`.
    fn update_gnss_vel(&mut self, cfg: &Config, s: &GnssEntry) {
        let sd = s.sacc_mps.max(cfg.gps_v_noise_mps).max(0.01);
        let var = sd * sd;
        let obs = [s.vel_ned_mps.x, s.vel_ned_mps.y, s.vel_ned_mps.z];
        let obs_var = [var, var, var * 2.25];
        let mut innov = [0.0; 3];
        let mut innov_var = [0.0; 3];
        for k in 0..3 {
            innov[k] = self.d.x.x[VEL + k] - obs[k];
            innov_var[k] = self.d.p[VEL + k][VEL + k] + obs_var[k];
        }
        let gate = cfg.gps_v_gate_sd.max(1.0);
        let a = &mut self.gnss.vel;
        a.update(obs, obs_var, innov, innov_var, gate);
        let vz_only = a.test_ratio[2] > 1.0 && a.test_ratio[0] < 1.0 && a.test_ratio[1] < 1.0;
        if self.health.bad_acc_vertical && vz_only && s.sacc_passes_strict {
            let lim = gate * libm::sqrtf(a.innov_var[2]);
            a.innovation[2] = a.innovation[2].clamp(-lim, lim);
            a.rejected = false;
        }
    }

    /// EKF2's `updateGnssPos` in the local frame.
    fn update_gnss_pos(&mut self, cfg: &Config, s: &GnssEntry) {
        self.gnss.meas_lat_1e7 = s.lat_1e7;
        self.gnss.meas_lon_1e7 = s.lon_1e7;
        self.gnss.meas_alt_mm = s.alt_mm;
        let m = self.origin.map_or(Vec3::splat(f32::NAN), |o| {
            o.to_ned(s.lat_1e7, s.lon_1e7, s.alt_mm)
        });
        let mut noise = s.hacc_m.max(cfg.gps_p_noise_m);
        if !self.other_horizontal_aiding_than(self.gnss.fusing_pos) {
            noise = noise.min(cfg.noaid_noise_m);
        }
        let var = (noise * noise).max(1e-4);
        let obs = [m.x, m.y];
        let obs_var = [var, var];
        let mut innov = [0.0; 2];
        let mut innov_var = [0.0; 2];
        for k in 0..2 {
            innov[k] = self.d.x.x[POS + k] - obs[k];
            innov_var[k] = self.d.p[POS + k][POS + k] + obs_var[k];
        }
        let gate = cfg.gps_p_gate_sd.max(1.0);
        self.gnss.pos.update(obs, obs_var, innov, innov_var, gate);
    }

    /// Queues the velocity fusion (EKF2's `fuseVelocity`); `false` if the
    /// innovation was rejected.
    fn queue_gnss_vel_fusion(&mut self) -> bool {
        if self.gnss.vel.rejected {
            self.gnss.vel.fused = false;
            return false;
        }
        for k in 0..3 {
            self.ops.push(Op::FuseGnssVel(k));
        }
        let now = self.time_delayed_us;
        self.gnss.vel.fused = true;
        self.gnss.vel.time_last_fuse_us = now;
        self.time_last_hor_vel_fuse_us = now;
        true
    }

    /// Queues the horizontal position fusion (EKF2's
    /// `fuseHorizontalPosition`); `false` if rejected.
    fn queue_gnss_pos_fusion(&mut self) -> bool {
        if self.gnss.pos.rejected {
            self.gnss.pos.fused = false;
            return false;
        }
        for k in 0..2 {
            self.ops.push(Op::FuseGnssPos(k));
        }
        let now = self.time_delayed_us;
        self.gnss.pos.fused = true;
        self.gnss.pos.time_last_fuse_us = now;
        self.time_last_hor_pos_fuse_us = now;
        true
    }

    fn queue_gnss_vel_reset(&mut self) {
        self.ops.push(Op::ResetGnssVel);
        self.gnss.vel.reset_zero_innovation(self.time_delayed_us);
        self.time_last_hor_vel_fuse_us = self.time_delayed_us;
    }

    fn queue_gnss_pos_reset(&mut self) {
        self.ops.push(Op::ResetGnssPos);
        self.gnss.pos.reset_zero_innovation(self.time_delayed_us);
        self.time_last_hor_pos_fuse_us = self.time_delayed_us;
    }

    /// EKF2's `controlGnssVelFusion` (no emergency yaw reset).
    fn control_gnss_vel(&mut self, cfg: &Config) {
        let passing = cfg.gps_ctrl & GPS_CTRL_VEL != 0
            && self.status.tilt_align
            && self.status.yaw_align
            && !self.gnss.fault;
        if self.gnss.fusing_vel {
            if !passing {
                self.gnss.fusing_vel = false;
                return;
            }
            let _ = self.queue_gnss_vel_fusion();
            if self.timed_out(self.gnss.vel.time_last_fuse_us, RESET_TIMEOUT_MAX_US) {
                if self.gnss_vel_reset_allowed(cfg) {
                    self.queue_gnss_vel_reset();
                } else {
                    self.gnss.fusing_vel = false;
                }
            }
        } else if passing {
            let do_reset = !self.yaw_align_prev;
            let fused =
                !do_reset && self.gnss.vel.horizontal_passes() && self.queue_gnss_vel_fusion();
            let mut reset = false;
            if !fused && self.gnss_vel_reset_allowed(cfg) {
                self.queue_gnss_vel_reset();
                reset = true;
            }
            if fused || reset {
                self.gnss.fusing_vel = true;
            }
        }
    }

    /// EKF2's `controlGnssPosFusion` (one receiver).
    fn control_gnss_pos(&mut self, cfg: &Config) {
        let enabled = cfg.gps_ctrl & GPS_CTRL_HPOS != 0;
        let passing = enabled && self.status.tilt_align && self.status.yaw_align;
        if self.gnss.fusing_pos {
            if !passing {
                self.gnss.fusing_pos = false;
                return;
            }
            let _ = self.queue_gnss_pos_fusion();
            if self.timed_out(self.gnss.pos.time_last_fuse_us, RESET_TIMEOUT_MAX_US) {
                if self.gnss_pos_reset_allowed(cfg) {
                    self.queue_gnss_pos_reset();
                } else {
                    self.gnss.fusing_pos = false;
                    self.gnss.fault = true;
                }
            }
        } else if passing {
            let do_reset = !self.yaw_align_prev;
            let fused = self.origin.is_some()
                && !do_reset
                && self.gnss.pos.horizontal_passes()
                && self.queue_gnss_pos_fusion();
            let mut reset = false;
            if (!fused && self.gnss_pos_reset_allowed(cfg)) || self.origin.is_none() {
                self.queue_gnss_pos_reset();
                reset = true;
            }
            if fused || reset {
                self.gnss.fusing_pos = true;
                self.gnss.fault = false;
            }
        } else if enabled && self.origin.is_none() {
            self.queue_gnss_pos_reset();
        }
    }

    /// Runs one GNSS operation.
    pub fn run_gnss_op(&mut self, cfg: &Config, op: Op) {
        match op {
            Op::FuseGnssVel(k) => {
                let k = usize::from(k).min(2);
                let i = VEL + k;
                let a = self.gnss.vel;
                // Recomputed from the state, as EKF2's `fuseVelocity` does
                // (the clipped down innovation only decided acceptance).
                let innov = self.d.x.x[i] - a.observation[k];
                self.gnss.vel.innovation[k] = innov;
                self.gnss.vel.innov_var[k] = self.d.p[i][i] + a.obs_var[k];
                let h = SparseRow::new(&[(i, 1.0)]);
                let _: Fusion<N> = self.fuse_checked(cfg, &h, innov, a.obs_var[k], f32::INFINITY);
            }
            Op::FuseGnssPos(k) => {
                let k = usize::from(k).min(1);
                let i = POS + k;
                let a = self.gnss.pos;
                let innov = self.d.x.x[i] - a.observation[k];
                self.gnss.pos.innovation[k] = innov;
                self.gnss.pos.innov_var[k] = self.d.p[i][i] + a.obs_var[k];
                let h = SparseRow::new(&[(i, 1.0)]);
                let _: Fusion<N> = self.fuse_checked(cfg, &h, innov, a.obs_var[k], f32::INFINITY);
            }
            Op::ResetGnssVel => {
                let a = self.gnss.vel;
                let v = Vec3::new(a.observation[0], a.observation[1], a.observation[2]);
                let var = Vec3::new(a.obs_var[0], a.obs_var[1], a.obs_var[2]);
                self.reset_velocity(v, var);
            }
            Op::ResetGnssPos => {
                let g = self.gnss;
                let var = g.pos.obs_var[0] + g.pos.obs_var[1];
                self.reset_pos_to_global(g.meas_lat_1e7, g.meas_lon_1e7, g.meas_alt_mm, var);
                // The observation in the (possibly new) local frame.
                if let Some(o) = self.origin {
                    let m = o.to_ned(g.meas_lat_1e7, g.meas_lon_1e7, g.meas_alt_mm);
                    self.gnss.pos.observation = [m.x, m.y];
                }
            }
            Op::FuseFakePos(_) | Op::ResetFakePos => self.run_fake_op(cfg, op),
            Op::FuseGnssHgt | Op::ResetGnssHgt => self.run_gnss_hgt_op(cfg, op),
        }
    }
}
