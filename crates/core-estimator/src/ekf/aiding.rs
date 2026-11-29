// SPDX-License-Identifier: BSD-3-Clause
//! Fake position, the horizontal dead-reckoning status and the validity
//! of the horizontal solution (ADR-0041 part 2 and part 8, decision 4;
//! ADR-0037; package E3, read from EKF2 and the PX4 commander's position
//! check 2026-11-25).
//!
//! **Fake position** (EKF2's `controlFakePosFusion`; planned for E6 and
//! brought forward, DL144): while no horizontal source aids, at most every
//! 0.2 s, the last known position is fused as an observation, gate 3 SD,
//! variance `max(NOAID_NOISE, 1)^2` in the air with the tilt aligned,
//! `0.01^2` on the ground at rest, `0.5^2` otherwise. It runs as *valid*
//! fake position at rest, and as plain fake position while the tilt is not
//! aligned (tilt variance above (3 deg)^2) and the dead-reckoning time is
//! exceeded. Starting either resets the position to the last known one
//! (variance `NOAID_NOISE^2`) and the horizontal velocity to zero
//! (variance 25); 0.4 s without a fused fake position does the same. This
//! is what aligns the tilt before GNSS can start in EKF2: GNSS fusion needs
//! the tilt aligned, and EKF2's gravity fusion also waits for it.
//!
//! **Dead reckoning** (`updateHorizontalDeadReckoningstatus`): the filter
//! is inertial dead reckoning unless the GNSS velocity or position fused
//! within the last second (`no_aid_timeout_max`); the fake positions do
//! not count (they would only with a source expected once airborne, flow
//! or air data, which do not exist yet). While aided, the time of the last
//! aiding is held one second back; the dead-reckoning time is exceeded
//! `NOAID_TOUT` (5 s) after it. EKF2's local horizontal position (and
//! velocity) is valid while that time is not exceeded.
//!
//! **Accuracy** (`get_ekf_lpos_accuracy`, `get_ekf_vel_accuracy`): the
//! horizontal position error is the root of the summed north and east
//! variances; with the dead-reckoning time exceeded, at least the GNSS
//! position innovation while it is fused. The velocity error likewise,
//! with the GNSS position and velocity innovations.
//!
//! **The accuracy test** (the commander's `checkPosVelValidity`; ADR-0037
//! decision 4): the flag becomes valid when the solution is valid and the
//! error is below the threshold for one second, stays valid up to 2.5
//! times the threshold, and is lost at once beyond it. The thresholds:
//! position 5 m (PX4's `COM_POS_FS_EPH`; ADR-0037's 3 m until DL180,
//! which replaced DL145's choice), velocity 1 m/s (PX4's
//! `COM_VEL_FS_EVH`).

use super::filter::{Config, DelayedHalf};
use super::fuse::{Fusion, SparseRow};
use super::gnss::{Aid, NO_AID_TIMEOUT_MAX_US, Op};
use super::init::TILT_ALIGN_VAR_RAD2;
use super::state::POS;

/// Fake position at most this often, us.
pub const FAKE_POS_INTERVAL_US: u64 = 200_000;
/// Fake position not fused for this long resets it, us.
pub const FAKE_POS_FAIL_US: u64 = 400_000;
/// Gate of the fake position, SD.
pub const FAKE_POS_GATE_SD: f32 = 3.0;
/// Velocity variance of the fake-position reset, (m/s)^2.
pub const FAKE_POS_VEL_VAR: f32 = 25.0;
/// The keep limit of the accuracy test, times the threshold (PX4's).
pub const ACCURACY_KEEP_FACTOR: f32 = 2.5;
/// Time the accuracy must pass before the flag becomes valid, us.
pub const ACCURACY_PROBATION_US: u64 = 1_000_000;

/// Fake position control.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FakePos {
    /// EKF2's `fake_pos`.
    pub fake_pos: bool,
    /// EKF2's `valid_fake_pos` (at rest).
    pub valid_fake_pos: bool,
    /// The last known position, north and east, m.
    pub last_known_ne_m: [f32; 2],
    /// Aid status.
    pub aid: Aid<2>,
}

impl FakePos {
    /// Nothing seen.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            fake_pos: false,
            valid_fake_pos: false,
            last_known_ne_m: [0.0; 2],
            aid: Aid::new(),
        }
    }
}

impl Default for FakePos {
    fn default() -> Self {
        Self::new()
    }
}

/// One accuracy test with hysteresis.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AccuracyTest {
    /// Valid.
    pub valid: bool,
    /// Horizon time of the last failure, us.
    pub time_last_fail_us: u64,
}

impl AccuracyTest {
    /// One test at horizon time `now_us` (module documentation).
    pub fn update(&mut self, now_us: u64, data_valid: bool, accuracy: f32, threshold: f32) {
        let req = if self.valid {
            threshold * ACCURACY_KEEP_FACTOR
        } else {
            threshold
        };
        if data_valid && accuracy < req {
            if !self.valid && now_us > self.time_last_fail_us + ACCURACY_PROBATION_US {
                self.valid = true;
            }
        } else {
            self.valid = false;
            self.time_last_fail_us = now_us;
        }
    }
}

impl<const N: usize> DelayedHalf<N> {
    /// EKF2's `isLocalHorizontalPositionValid`.
    #[must_use]
    pub fn horizontal_valid_local(&self) -> bool {
        !self.dr_exceeded
    }

    /// EKF2's `controlFakePosFusion` (module documentation).
    pub fn control_fake_pos(&mut self, cfg: &Config) {
        let aiding = self.horizontal_aiding_active();
        let ready =
            !aiding && self.timed_out(self.fake.aid.time_last_fuse_us, FAKE_POS_INTERVAL_US);
        if ready {
            let sd = if self.status.in_air && self.status.tilt_align {
                cfg.noaid_noise_m.max(1.0)
            } else if !self.status.in_air && self.at_rest {
                0.01
            } else {
                0.5
            };
            let var = sd * sd;
            let lk = self.fake.last_known_ne_m;
            let mut innov = [0.0; 2];
            let mut innov_var = [0.0; 2];
            for k in 0..2 {
                innov[k] = self.d.x.x[POS + k] - lk[k];
                innov_var[k] = self.d.p[POS + k][POS + k] + var;
            }
            self.fake
                .aid
                .update(lk, [var, var], innov, innov_var, FAKE_POS_GATE_SD);
            let enable_valid = self.at_rest;
            let tilt_var = self.d.p[0][0] + self.d.p[1][1];
            let enable_fake = !enable_valid && tilt_var > TILT_ALIGN_VAR_RAD2 && self.dr_exceeded;
            self.fake.fake_pos = self.run_fake_state_machine(enable_fake, self.fake.fake_pos);
            self.fake.valid_fake_pos =
                self.run_fake_state_machine(enable_valid, self.fake.valid_fake_pos);
        } else if (self.fake.fake_pos || self.fake.valid_fake_pos) && aiding {
            self.fake.fake_pos = false;
            self.fake.valid_fake_pos = false;
        }
    }

    /// EKF2's `runFakePosStateMachine`.
    fn run_fake_state_machine(&mut self, enable: bool, flag: bool) -> bool {
        if flag {
            if !enable {
                return false;
            }
            if !self.fake.aid.rejected {
                self.ops.push(Op::FuseFakePos(0));
                self.ops.push(Op::FuseFakePos(1));
                self.fake.aid.fused = true;
                self.fake.aid.time_last_fuse_us = self.time_delayed_us;
            } else {
                self.fake.aid.fused = false;
            }
            if self.timed_out(self.fake.aid.time_last_fuse_us, FAKE_POS_FAIL_US) {
                self.queue_fake_reset();
            }
            true
        } else {
            if enable {
                self.queue_fake_reset();
            }
            enable
        }
    }

    fn queue_fake_reset(&mut self) {
        self.ops.push(Op::ResetFakePos);
        self.fake.aid.time_last_fuse_us = self.time_delayed_us;
    }

    /// Runs one fake-position operation.
    pub fn run_fake_op(&mut self, cfg: &Config, op: Op) {
        match op {
            Op::FuseFakePos(k) => {
                let k = usize::from(k).min(1);
                let i = POS + k;
                let a = self.fake.aid;
                let innov = self.d.x.x[i] - a.observation[k];
                self.fake.aid.innovation[k] = innov;
                self.fake.aid.innov_var[k] = self.d.p[i][i] + a.obs_var[k];
                let h = SparseRow::new(&[(i, 1.0)]);
                let _: Fusion<N> = self.fuse_checked(cfg, &h, innov, a.obs_var[k], f32::INFINITY);
            }
            Op::ResetFakePos => {
                // EKF2's `resetFakePosFusion`.
                let p = self.d.x.pos_ned_m();
                self.fake.last_known_ne_m = [p.x, p.y];
                let nn = cfg.noaid_noise_m;
                self.reset_pos_ne([p.x, p.y], nn * nn);
                self.reset_vel_ne([0.0; 2], [FAKE_POS_VEL_VAR; 2]);
            }
            // GNSS operations: `gnss.rs` and `gnss_hgt.rs`.
            Op::FuseGnssVel(_)
            | Op::FuseGnssPos(_)
            | Op::ResetGnssVel
            | Op::ResetGnssPos
            | Op::FuseGnssHgt
            | Op::ResetGnssHgt => {}
        }
    }

    /// EKF2's `updateHorizontalDeadReckoningstatus`, then the accuracy and
    /// the validity of the horizontal solution (module documentation).
    pub fn update_dead_reckoning(&mut self, cfg: &Config) {
        let now = self.time_delayed_us;
        let mut idr = true;
        if self.gnss.fusing_vel
            && self.recent(self.time_last_hor_vel_fuse_us, NO_AID_TIMEOUT_MAX_US)
        {
            idr = false;
        }
        if self.gnss.fusing_pos
            && self.recent(self.time_last_hor_pos_fuse_us, NO_AID_TIMEOUT_MAX_US)
        {
            idr = false;
        }
        if idr {
            if self.timed_out(self.time_last_horizontal_aiding_us, cfg.noaid_tout_us) {
                self.dr_exceeded = true;
            }
        } else {
            if now > NO_AID_TIMEOUT_MAX_US {
                self.time_last_horizontal_aiding_us = now - NO_AID_TIMEOUT_MAX_US;
            }
            self.dr_exceeded = false;
        }
        self.status.inertial_dead_reckoning = idr;
        self.status.dead_reckoning_exceeded = self.dr_exceeded;

        let p = &self.d.p;
        let mut eph = libm::sqrtf(p[POS][POS] + p[POS + 1][POS + 1]);
        let mut evh = libm::sqrtf(p[3][3] + p[4][4]);
        if self.dr_exceeded {
            if self.gnss.fusing_pos {
                let ip = self.gnss.pos.horizontal_innovation();
                eph = eph.max(ip);
                evh = evh.max(ip);
            }
            if self.gnss.fusing_vel {
                evh = evh.max(self.gnss.vel.horizontal_innovation());
            }
        }
        self.status.eph_m = eph;
        self.status.evh_mps = evh;
        let valid = self.horizontal_valid_local();
        self.pos_accuracy.update(now, valid, eph, cfg.eph_valid_m);
        self.vel_accuracy.update(now, valid, evh, cfg.evh_valid_mps);
        self.status.horizontal_position_valid = self.pos_accuracy.valid;
        self.status.horizontal_velocity_valid = self.vel_accuracy.valid;
        self.status.global_position_valid = self.origin.is_some() && self.pos_accuracy.valid;
    }
}
