// SPDX-License-Identifier: BSD-3-Clause
//! GNSS height fusion and the height reference (ADR-0041 package E3b),
//! as EKF2 does it (`controlGnssHeightFusion`, `checkHeightSensorRefFallback`,
//! `initialiseAltitudeTo`, `resetAltitudeTo`; read 2026-11-25).
//!
//! **Height reference** (`Config::hgt_ref`, EKF2's `EKF2_HGT_REF`, default
//! GNSS). The source in use as the reference (`height_ref`) is held, its
//! bias not estimated, so the height follows it; every other source fuses
//! through its bias (`hgt_bias.rs`). A source that stops while it is the
//! reference leaves none; at the end of the height unit the first source
//! still fusing in the fallback order becomes the reference: GNSS then
//! barometer for a GNSS reference, barometer then GNSS for a barometer
//! reference. A configured reference that starts again (GNSS: fused, or
//! reset to) takes the reference back.
//!
//! **The height origin** (EKF2's `_local_origin_alt`, `hgt_origin_m`) is
//! the altitude, in the reference's scale, of the local height zero. It is
//! set once, by the configured reference's first start
//! (`initialise_altitude`): with the vertical position valid, so that the
//! height does not move; otherwise at the reading, the height reset to
//! zero. It is not the published origin's height (DL143, `reset.rs`).
//!
//! **Each accepted GNSS sample** (the one the GNSS control took this
//! period; `gnss.rs`):
//!
//! - observation in the down axis `-(h - b)`, with `h` the receiver's
//!   height and `b` its bias; variance `max(vacc, 1.5 GPS_P_NOISE)^2`,
//!   the noise capped at `NOAID_NOISE` when no other height source fuses,
//!   plus the bias's variance; gate `max(GPS_P_GATE, 1)` SD; with bad
//!   vertical acceleration a rejected innovation is clipped to the gate
//!   and fused, as the barometer's.
//! - *Conditions:* valid, the local origin set, the receiver not faulty
//!   (common); `GPS_CTRL` bit 1 (value 2) (continuing); a sample pushed within 1 s
//!   (`2 GNSS_MAX_INTERVAL`, starting).
//! - *Altitude initialisation* (no height origin, GNSS the configured
//!   reference): the origin and the height set from the reading, the bias
//!   zeroed; with the starting conditions GNSS starts as the reference.
//! - *Running:* the bias fused first (its innovation from the state before
//!   the height fusion), then the height fusion queued. With the height
//!   reset rule (`health.rs`) holding, GNSS the reference and a reset
//!   allowed, the height is reset to the reading (queued after the
//!   fusion), the bias zeroed. Otherwise after 5 s without a fusion GNSS
//!   height stops; if a reset is not allowed the receiver's height is
//!   marked faulty.
//! - *Starting:* with a height fault, only after 5 s without a rejected
//!   sample. GNSS the configured reference: fused if the test ratio
//!   passes, otherwise the height reset to the reading if allowed; either
//!   makes GNSS the reference. Otherwise its bias is set so that the
//!   innovation is zero, and it fuses.
//! - *A reset is allowed* unless `GPS_MODE` is dead reckoning and another
//!   height source fuses, or always while there is no height origin.
//! - No sample pushed for 1 s stops GNSS height; so does every stop of
//!   GNSS fusion (`stopGnssFusion`).
//!
//! **Height resets** (`resetAltitudeTo`): the down position set,
//! uncorrelated with the new variance, counted with its delta; the bias of
//! every height source fusing moves by the delta, so their innovations do
//! not change.
//!
//! **Schedule.** The decisions run in the height unit after the
//! barometer; the height scalar and a reset are queued (`gnss.rs`, `Op`),
//! first in the queue (the GNSS control's operations ran before the height
//! unit), so nothing changes the state between the decision and the
//! fusion: the queued innovation is fused as it was decided, as EKF2's
//! `fuseVerticalPosition` does.
//!
//! **Not carried over:** receiver changes (EKF2's `selection_count`: one
//! receiver here), the antenna lever arm (zero by default).

use super::baro::{AidStatus, HGT_FUSION_TIMEOUT_US};
use super::filter::{Config, DelayedHalf, HeightRef, Queues};
use super::fuse::{Fusion, SparseRow};
use super::gnss::{GPS_CTRL_VPOS, GnssMode, Op};
use super::health::uncorrelate;
use super::hgt_bias::HeightBias;
use super::state::POS;

/// Longest expected interval between GNSS samples, us (EKF2's
/// `GNSS_MAX_INTERVAL`).
pub const GNSS_MAX_INTERVAL_US: u64 = 500_000;
/// The ratio of a receiver's vertical to horizontal accuracy assumed for
/// the noise floor (EKF2's 1.5).
pub const VACC_TO_HACC: f32 = 1.5;

/// GNSS height control.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssHgtControl {
    /// The last innovation (EKF2's `_aid_src_gnss_hgt`).
    pub aid: AidStatus,
    /// The last reading, m.
    pub meas_m: f32,
    /// Its variance, m^2.
    pub meas_var_m2: f32,
    /// The observation variance (reading's plus the bias's), m^2.
    pub obs_var_m2: f32,
    /// Fused (EKF2's `gps_hgt`).
    pub fusing: bool,
    /// EKF2's `gnss_hgt_fault`.
    pub fault: bool,
    /// Horizon time of the last rejected sample while faulty, us.
    pub time_last_rejected_us: u64,
    /// The bias against the filter's height.
    pub bias: HeightBias,
    /// The queued reset sets the bias only (EKF2's `setBias` after the
    /// timeout) instead of zeroing it with its variance (`reset`).
    pub reset_sets_bias_only: bool,
}

impl Default for GnssHgtControl {
    fn default() -> Self {
        Self::new()
    }
}

impl GnssHgtControl {
    /// Nothing seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            aid: AidStatus {
                innovation: 0.0,
                innov_var: 0.0,
                test_ratio: 0.0,
                rejected: false,
                time_last_fuse_us: 0,
            },
            meas_m: 0.0,
            meas_var_m2: 0.0,
            obs_var_m2: 0.0,
            fusing: false,
            fault: false,
            time_last_rejected_us: 0,
            bias: HeightBias::new(),
            reset_sets_bias_only: false,
        }
    }
}

impl<const N: usize> DelayedHalf<N> {
    /// The local height (up), m.
    #[must_use]
    pub fn local_height_m(&self) -> f32 {
        -self.d.x.x[POS + 2]
    }

    /// Number of height sources fusing (EKF2 also counts the range finder
    /// and vision).
    #[must_use]
    pub fn vpos_sources(&self) -> u8 {
        u8::from(self.baro.fusing) + u8::from(self.gnss_hgt.fusing)
    }

    /// EKF2's `isOtherSourceOfVerticalPositionAidingThan`.
    #[must_use]
    pub fn other_vpos_aiding_than(&self, flag: bool) -> bool {
        let n = self.vpos_sources();
        if flag { n > 1 } else { n > 0 }
    }

    /// EKF2's `isVerticalVelocityAidingActive` (GNSS only here).
    #[must_use]
    pub fn vertical_velocity_aiding_active(&self) -> bool {
        self.gnss.fusing_vel
    }

    /// EKF2's `isLocalVerticalPositionValid`.
    #[must_use]
    pub fn vertical_valid_local(&self) -> bool {
        !self.vertical_dr_exceeded
    }

    /// The source is the height reference in use.
    #[must_use]
    pub fn is_height_ref(&self, s: HeightRef) -> bool {
        self.height_ref == Some(s)
    }

    /// EKF2's `resetAltitudeTo` with the local height `hgt_m`: the down
    /// position and its variance (if finite), the delta counted, the
    /// fusing sources' biases moved by it.
    pub fn reset_altitude(&mut self, hgt_m: f32, var: f32) {
        let i = POS + 2;
        let old = self.d.x.x[i];
        let new = -hgt_m;
        if !new.is_finite() {
            return;
        }
        self.d.x.x[i] = new;
        if var.is_finite() {
            uncorrelate(&mut self.d.p, i, var.max(1e-4));
        }
        let delta = new - old;
        let r = &mut self.resets;
        r.pos_d_count = r.pos_d_count.wrapping_add(1);
        r.pos_d_last_m = delta;
        r.pos_d_sum_m += delta;
        if self.baro.fusing {
            self.baro_bias.bias_m += delta;
        }
        if self.gnss_hgt.fusing {
            self.gnss_hgt.bias.bias_m += delta;
        }
    }

    /// EKF2's `initialiseAltitudeTo` with a reading `alt_m` in the
    /// reference's scale: the origin set if there is none (module
    /// documentation), then the height reset to the reading.
    pub fn initialise_altitude(&mut self, alt_m: f32, var: f32) {
        if !alt_m.is_finite() {
            return;
        }
        let h0 = match self.hgt_origin_m {
            Some(h0) => h0,
            None => {
                let h0 = if self.vertical_valid_local() {
                    alt_m - self.local_height_m()
                } else {
                    alt_m
                };
                self.hgt_origin_m = Some(h0);
                h0
            }
        };
        self.reset_altitude(alt_m - h0, var);
    }

    /// The height origin, or zero before there is one (EKF2's altitude
    /// before its origin is set).
    #[must_use]
    pub fn hgt_origin_or_zero(&self) -> f32 {
        self.hgt_origin_m.unwrap_or(0.0)
    }

    /// EKF2's `updateVerticalDeadReckoningStatus` (the position part).
    pub fn update_vertical_dead_reckoning(&mut self, cfg: &Config) {
        if self.vpos_sources() > 0 {
            self.time_last_v_pos_aiding_us = self.time_last_hgt_fuse_us;
            self.vertical_dr_exceeded = false;
        } else if self.timed_out(self.time_last_v_pos_aiding_us, cfg.noaid_tout_us) {
            self.vertical_dr_exceeded = true;
        }
    }

    /// EKF2's `checkHeightSensorRefFallback` (module documentation).
    pub fn height_ref_fallback(&mut self, cfg: &Config) {
        if self.height_ref.is_some() {
            return;
        }
        let order = match cfg.hgt_ref {
            HeightRef::Gnss => [HeightRef::Gnss, HeightRef::Baro],
            HeightRef::Baro => [HeightRef::Baro, HeightRef::Gnss],
        };
        for s in order {
            let fusing = match s {
                HeightRef::Baro => self.baro.fusing,
                HeightRef::Gnss => self.gnss_hgt.fusing,
            };
            if fusing {
                self.height_ref = Some(s);
                break;
            }
        }
    }

    /// EKF2's `stopGpsHgtFusion`.
    pub fn stop_gnss_hgt(&mut self) {
        if self.gnss_hgt.fusing {
            if self.is_height_ref(HeightRef::Gnss) {
                self.height_ref = None;
            }
            self.gnss_hgt.bias.active = false;
            self.gnss_hgt.fusing = false;
        }
    }

    /// EKF2's `isGnssHgtResetAllowed`.
    #[must_use]
    pub fn gnss_hgt_reset_allowed(&self, cfg: &Config) -> bool {
        !(cfg.gps_mode == GnssMode::DeadReckoning
            && self.other_vpos_aiding_than(self.gnss_hgt.fusing))
            || self.hgt_origin_m.is_none()
    }

    /// Queues the height fusion (EKF2's `fuseVerticalPosition`); `false` if
    /// the innovation was rejected.
    fn queue_gnss_hgt_fusion(&mut self) -> bool {
        if self.gnss_hgt.aid.rejected {
            return false;
        }
        self.ops.push(Op::FuseGnssHgt);
        self.gnss_hgt.aid.time_last_fuse_us = self.time_delayed_us;
        self.time_last_hgt_fuse_us = self.time_delayed_us;
        true
    }

    /// Queues the height reset to the reading.
    fn queue_gnss_hgt_reset(&mut self, bias_only: bool) {
        self.ops.push(Op::ResetGnssHgt);
        self.gnss_hgt.reset_sets_bias_only = bias_only;
        let a = &mut self.gnss_hgt.aid;
        a.innovation = 0.0;
        a.innov_var = self.gnss_hgt.obs_var_m2;
        a.test_ratio = 0.0;
        a.rejected = false;
    }

    /// EKF2's `controlGnssHeightFusion` (module documentation).
    pub fn control_gnss_hgt(&mut self, cfg: &Config, q: &Queues) {
        let is_ref = self.is_height_ref(HeightRef::Gnss);
        self.gnss_hgt.bias.predict(self.dt_ekf_avg_s, is_ref);
        if cfg.gps_ctrl == 0 {
            self.stop_gnss_hgt();
            return;
        }
        let recent = q.gnss_last_push_us != 0
            && q.gnss_last_push_us + 2 * GNSS_MAX_INTERVAL_US > q.time_latest_us;
        if !self.gnss.data_ready {
            if self.gnss_hgt.fusing && !recent {
                self.stop_gnss_hgt();
            }
            return;
        }
        let now = self.time_delayed_us;
        let mut noise = self.gnss.meas_vacc_m.max(VACC_TO_HACC * cfg.gps_p_noise_m);
        if !self.other_vpos_aiding_than(self.gnss_hgt.fusing) {
            noise = noise.min(cfg.noaid_noise_m);
        }
        #[allow(
            clippy::cast_precision_loss,
            reason = "a height in mm fits f32 to 1 mm"
        )]
        let meas = self.gnss.meas_alt_mm as f32 * 1e-3;
        let var = noise * noise;
        let valid = meas.is_finite() && var.is_finite();
        let g = &mut self.gnss_hgt;
        g.meas_m = meas;
        g.meas_var_m2 = var;
        g.obs_var_m2 = var + g.bias.var_m2;
        let obs = -(meas - g.bias.bias_m);
        let pz = self.d.p[POS + 2][POS + 2];
        let mut innov = self.d.x.x[POS + 2] - obs;
        let innov_var = pz + g.obs_var_m2;
        let gate = cfg.gps_p_gate_sd.max(1.0);
        let test_ratio = innov * innov / (gate * gate * innov_var);
        let mut rejected = test_ratio.is_nan() || test_ratio > 1.0 || !innov_var.is_finite();
        if self.health.bad_acc_vertical && rejected {
            let lim = gate * libm::sqrtf(innov_var);
            innov = innov.clamp(-lim, lim);
            rejected = false;
        }
        let g = &mut self.gnss_hgt;
        g.aid.innovation = innov;
        g.aid.innov_var = innov_var;
        g.aid.test_ratio = test_ratio;
        g.aid.rejected = rejected;

        let common = valid && self.origin.is_some() && !self.gnss.fault;
        let continuing = cfg.gps_ctrl & GPS_CTRL_VPOS != 0 && common;
        let starting = continuing && recent;
        let alt_init =
            common && self.hgt_origin_m.is_none() && cfg.hgt_ref == HeightRef::Gnss && recent;

        if self.gnss_hgt.fusing {
            if !continuing {
                self.stop_gnss_hgt();
                return;
            }
            let a = self.local_height_m();
            let is_ref = self.is_height_ref(HeightRef::Gnss);
            self.gnss_hgt.bias.fuse(meas - a, var + pz, var, is_ref);
            let _ = self.queue_gnss_hgt_fusion();
            let failing =
                self.timed_out(self.gnss_hgt.aid.time_last_fuse_us, HGT_FUSION_TIMEOUT_US);
            if self.height_reset_required(HGT_FUSION_TIMEOUT_US)
                && self.is_height_ref(HeightRef::Gnss)
                && self.gnss_hgt_reset_allowed(cfg)
            {
                // Every height source is failing.
                self.queue_gnss_hgt_reset(true);
                self.gnss_hgt.aid.time_last_fuse_us = now;
            } else if failing {
                // Another height source still works.
                self.stop_gnss_hgt();
                if !self.gnss_hgt_reset_allowed(cfg) {
                    self.gnss_hgt.fault = true;
                    self.gnss_hgt.time_last_rejected_us = now;
                }
            }
        } else if alt_init {
            self.initialise_altitude(meas, var);
            let h0 = self.hgt_origin_or_zero();
            self.gnss_hgt.bias.reset(h0);
            if starting {
                self.height_ref = Some(HeightRef::Gnss);
                self.zero_gnss_hgt_innovation();
                self.gnss_hgt.aid.time_last_fuse_us = now;
                self.gnss_hgt.bias.active = true;
                self.gnss_hgt.fusing = true;
            }
        } else if starting {
            let mut consistent = true;
            if self.gnss_hgt.fault {
                if self.gnss_hgt.aid.rejected {
                    self.gnss_hgt.time_last_rejected_us = now;
                }
                consistent =
                    self.timed_out(self.gnss_hgt.time_last_rejected_us, HGT_FUSION_TIMEOUT_US);
            }
            if !consistent {
                return;
            }
            if cfg.hgt_ref == HeightRef::Gnss {
                // Start without a reset if the reading agrees.
                let fused = self.gnss_hgt.aid.test_ratio < 1.0 && self.queue_gnss_hgt_fusion();
                let mut reset = false;
                if !fused && self.gnss_hgt_reset_allowed(cfg) {
                    self.queue_gnss_hgt_reset(false);
                    reset = true;
                }
                if fused || reset {
                    self.height_ref = Some(HeightRef::Gnss);
                    self.gnss_hgt.aid.time_last_fuse_us = now;
                    self.gnss_hgt.bias.active = true;
                    self.gnss_hgt.fusing = true;
                    self.gnss_hgt.fault = false;
                }
            } else {
                self.gnss_hgt.bias.bias_m = meas - self.local_height_m();
                self.gnss_hgt.aid.time_last_fuse_us = now;
                self.gnss_hgt.bias.active = true;
                self.gnss_hgt.fusing = true;
                self.gnss_hgt.fault = false;
            }
        }
    }

    fn zero_gnss_hgt_innovation(&mut self) {
        let a = &mut self.gnss_hgt.aid;
        a.innovation = 0.0;
        a.innov_var = self.gnss_hgt.obs_var_m2;
        a.test_ratio = 0.0;
        a.rejected = false;
    }

    /// Runs a queued GNSS height operation.
    pub fn run_gnss_hgt_op(&mut self, cfg: &Config, op: Op) {
        match op {
            Op::FuseGnssHgt => {
                let g = self.gnss_hgt;
                let h = SparseRow::new(&[(POS + 2, 1.0)]);
                let _: Fusion<N> =
                    self.fuse_checked(cfg, &h, g.aid.innovation, g.obs_var_m2, f32::INFINITY);
            }
            Op::ResetGnssHgt => {
                let g = self.gnss_hgt;
                let h0 = self.hgt_origin_or_zero();
                self.reset_altitude(g.meas_m - h0, g.meas_var_m2);
                // The reading less the new height is the origin's height:
                // EKF2's zero bias.
                if g.reset_sets_bias_only {
                    self.gnss_hgt.bias.bias_m = h0;
                } else {
                    self.gnss_hgt.bias.reset(h0);
                }
            }
            // The other aiding sources' operations.
            Op::FuseGnssVel(_)
            | Op::FuseGnssPos(_)
            | Op::ResetGnssVel
            | Op::ResetGnssPos
            | Op::FuseFakePos(_)
            | Op::ResetFakePos => {}
        }
    }
}
