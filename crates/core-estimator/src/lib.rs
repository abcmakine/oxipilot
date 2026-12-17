// SPDX-License-Identifier: BSD-3-Clause
//! InEKF-based state estimation and measurement models.
//!
//! # Model
//!
//! The state is `X = (R, v, p) ∈ SE₂(3)` (attitude body to NED, NED velocity, local NED
//! position) and the IMU biases `b_g, b_a`. Continuous-time dynamics:
//!
//! ```text
//! Ṙ = R (ω̃ - b_g - n_g)^      v̇ = R (ã - b_a - n_a) + g      ṗ = v
//! ```
//!
//! # Right-invariant error (why right)
//!
//! The error is `η = X̂·X⁻¹ ≈ I + ξ^`, `ξ = (ξ_R, ξ_v, ξ_p)`; the bias error is `ζ = b̂ - b`.
//! Components: `η_R = R̂Rᵀ`, `η_v = v̂ - η_R v`, `η_p = p̂ - η_R p`. Derivation:
//!
//! ```text
//! d/dt η_R = R̂ (b - b̂ + n_g)^ Rᵀ        ⇒ ξ̇_R = -R̂ ζ_g (+ R̂ n_g)
//! d/dt η_v = R̂(ã-b̂_a) - η_R R(ã-b_a-n_a) + (I - η_R) g - η̇_R v
//!          (using η_R R = R̂)   ⇒ ξ̇_v = g^ ξ_R - v̂^R̂ ζ_g - R̂ ζ_a
//! d/dt η_p = η_v - η̇_R p              ⇒ ξ̇_p = ξ_v - p̂^R̂ ζ_g
//! ```
//!
//! Reasons for choosing the right-invariant form:
//! 1. In the bias-free core block, `A` depends only on `g`; it does not depend on the trajectory or
//!    the estimate. However bad the estimate is, the Jacobian is not taken
//!    "at the wrong point": the source of the classical EKF's yaw inconsistency
//!    disappears (Barrau & Bonnabel 2017, the unobservable yaw direction
//!    is preserved automatically by the filter).
//! 2. The error is in the world frame: the unobservable direction (yaw without a magnetometer)
//!    sits exactly in `ξ_R,z` as rotation about the world z axis;
//!    tilt (`ξ_R,x/y`) and yaw covariances are read directly and the flags
//!    are computed from them.
//! 3. Measuring in the body a vector known in the world frame (magnetometer,
//!    gravity direction in the future) is a right-invariant observation; the measurement Jacobian
//!    is constant.
//!
//! Cost: GNSS position/velocity measurements in the world frame are left-invariant
//! observations, and their Jacobians depend on the state through `p̂^`, `v̂^`. This only
//! loses the "ideal InEKF" property in these two updates; the error is still
//! smaller than a standard EKF. The biases (the known "imperfect InEKF"
//! case) also bring state dependence into `A` through the `v̂^R̂`, `p̂^R̂` terms.
//!
//! # Measurements (in the form `r = H·ξ + noise`)
//!
//! ```text
//! GNSS position : r = p̂ - y         H = [-p̂^  0  I  0  0]
//! GNSS velocity : r = v̂ - y         H = [-v̂^  I  0  0  0]
//! Barometer     : r = p̂_z - z_baro  3rd row of the GNSS position H
//! Magnetometer (heading only):
//!              r = ψ(R̂·m̃) - δ    H = [e_zᵀ 0 0 0 0]
//! ```
//!
//! The relation `p̂ - p ≈ ξ_p - p̂^ξ_R` follows to first order from the definition of `η_p`.
//! The magnetometer's coupling to tilt (through the `m_D/m_N` ratio) is deliberately
//! zeroed: so that magnetic disturbance does not corrupt roll/pitch; tilt is observed
//! with IMU + GNSS. `δ` is the declination angle.
//!
//! Updates are done as sequential scalars (no matrix inverse), each in
//! Joseph form (`P = (I-KH)P(I-KH)ᵀ + KσKᵀ`), and the covariance is
//! symmetrized every step. Every scalar passes a χ² gate
//! (`r² ≤ γ²·S`); a measurement that fails the gate is rejected. The correction is applied on the left:
//! `X⁺ = Exp(-δ)·X̂`.
//!
//! # Health and divergence
//!
//! If the state or covariance is not finite, a covariance diagonal entry is negative, or
//! it exceeds physical limits, the filter is considered **diverged**: the report
//! returns `diverged` (the core produces `Event::EstimatorDiverged`) and the filter
//! returns to starting from scratch. If the GNSS position is rejected continuously for a long time (7 s by default,
//! PX4's `reset_timeout_max`), the position/velocity are reset to GNSS; this is also
//! reported as divergence (the filter was contradicting its own measurement).
//!
//! # Dead reckoning (ADR-0037)
//!
//! The horizontal position and velocity flags follow PX4's EKF2: they stay
//! valid while a GNSS position or a GNSS velocity was fused within the
//! last `noaid_timeout_us` (5 s), so a position the gate refuses is flown on
//! the fused velocity and, with neither, on the IMU alone for at most that
//! long; the position flag also needs its uncertainty under
//! [`EPH_VALID_M`] (kept up to [`EPH_KEEP_FACTOR`] times it once valid).
//!
//! # Initialization
//!
//! While the vehicle is still (gyro small, acceleration ≈ g) the IMU is averaged for a
//! set time: tilt from the acceleration, yaw from the magnetometer, gyro bias from the gyro
//! average. The local NED origin is the initialization point; at the first GNSS
//! solution the latitude/longitude/height origin is fixed in such a way that
//! the current estimate does not change.
//!
//! # Heading alignment
//!
//! Without a compass sample at initialization the yaw starts at zero and is
//! not aligned (PX4's EKF2: `yaw_align` false). Until a heading source (today
//! only the compass) aligns it, the yaw is held out of every update while it
//! is not observable (PX4's `heading_observable`: no GNSS aiding, or the
//! vehicle at rest): its correlations are cut after each covariance
//! prediction and no measurement row sees or moves it, so it follows the
//! gyro alone. GNSS aiding while the vehicle moves does correct it, as in
//! PX4, but does not align it. The first compass sample resets it to the
//! measured heading and aligns it ([`Estimator::yaw_aligned`]);
//! [`StateFlags::heading_valid`] needs the alignment (PX4's
//! `heading_good_for_control`).
//!
//! This module was written from scratch; no code was taken from reference
//! implementations (`docs/licensing.md` §3). Source: only published
//! mathematics (Barrau & Bonnabel, "The Invariant Extended Kalman Filter as a
//! Stable Observer", 2017; Hartley et al., "Contact-Aided Invariant Extended
//! Kalman Filtering for Robot State Estimation", 2020) and the derivation above.
#![no_std]
#![forbid(clippy::mem_forget)]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

mod accessors;
mod calibration;
mod clock;
mod config;
pub mod declination;
pub mod ekf;
mod fusion;
pub mod heading_obs;
mod health;
pub mod height_aid;
mod imu;
mod init;
pub mod mag_check;
pub mod mag_frozen;
pub mod magmodel;
pub mod nav;
pub mod rest;
mod scalar;
mod state_view;

pub use config::EstimatorConfig;
use core_math::ext::wrap_pi;
use core_math::{Mat3, QuatExt, Vec3Ext};
use core_types::{
    BaroSample, GYRO_PLAUSIBLE_RPS, GnssFix, ImuSample, Inputs, MagSample, Quat, RestartReason,
    State, StateFlags, Timestamp, Vec3,
};
#[cfg(test)]
use fusion::{drag_prediction, drag_rows, numeric_rows};
use fusion::{pos_row, vel_row};
use nav::{Cov, IBA, IBG, IP, IR, IV, N, Nav};
#[cfg(test)]
use scalar::dot;

/// Report of one `update` call.
///
/// A reset that keeps the filter running reports its delta, so a caller
/// can carry it into what it holds in the same frame (PX4's
/// `delta_xy` / `delta_heading`): the position setpoints and the heading
/// to hold. A full restart (`diverged` with the filter re-initialised)
/// has no delta; its flags go invalid instead.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Report {
    /// The filter diverged in this step (and was reset), or the position
    /// was reset to GNSS.
    pub diverged: bool,
    /// The filter failed its health check in this step and started again
    /// from nothing; why. [`Estimator::restarts`] counts them.
    pub restart: Option<RestartReason>,
    /// The heading was reset to the magnetometer in this step.
    pub heading_reset: bool,
    /// That heading reset's change of the yaw, new minus old, rad (wrapped
    /// to ±π); 0 without one.
    pub heading_delta_rad: f32,
    /// The compass was refused long enough for a reset but the heading was
    /// kept: its readings were inconsistent
    /// ([`mag_check::Verdict::Inconsistent`]; set once, when the compass
    /// becomes distrusted), or GNSS aiding holds the heading while the
    /// vehicle moves (set once per refusal); or the compass was just found
    /// frozen ([`mag_frozen`]).
    pub mag_inconsistent: bool,
    /// The position was reset to GNSS in this step: new minus old position,
    /// NED, m.
    pub pos_reset_ned_m: Option<Vec3>,
}

/// Initialization accumulation: IMU average over the still window.
#[derive(Clone, Copy, PartialEq, Debug)]
struct InitAccum {
    start: Option<Timestamp>,
    acc_sum: Vec3,
    gyro_sum: Vec3,
    n: u32,
}

impl InitAccum {
    const EMPTY: Self = Self {
        start: None,
        acc_sum: Vec3::ZERO,
        gyro_sum: Vec3::ZERO,
        n: 0,
    };
}

use core_types::geo::LocalOrigin as Origin;

/// Barometric height (ISA, standard sea level), m. `None` if the
/// pressure is invalid.
fn baro_altitude_m(pressure_pa: f32) -> Option<f32> {
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return None;
    }
    let h = (1.0 - libm::powf(pressure_pa / 101_325.0, 1.0 / 5.255_88)) / 2.255_77e-5;
    h.is_finite().then_some(h)
}

/// Right-invariant extended Kalman filter on SE₂(3).
///
/// All state is inside this struct (no `static`, no allocation); its size is ~1.1 KB,
/// mostly the 15×15 covariance.
#[derive(Clone, Debug)]
pub struct Estimator {
    cfg: EstimatorConfig,
    nav: Nav,
    cov: Cov,
    running: bool,
    init: InitAccum,
    last_imu_t: Option<Timestamp>,
    /// The step time at which the IMU last gave a sample the filter took
    /// (or a plausible clipped one: the sensor answers). The step's time, not the
    /// sample's stamp: a wrong stamp cannot make a silent sensor look alive.
    imu_seen_t: Option<Timestamp>,
    /// The body rate of the last sample the filter took, bias removed,
    /// rad/s: one end of a gap in the samples ([`GAP_RATE_MARGIN_RPS`]).
    last_rate_rps: Vec3,
    /// IMU samples refused for a stamp after their step
    /// ([`Estimator::imu_future_stamps`]).
    imu_future_stamps: u32,
    gyro_raw: Vec3,
    /// Accelerometer calibration: `(raw - offset) * scale` per axis.
    accel_offset: Vec3,
    accel_scale: Vec3,
    mag_offset: Vec3,
    mag_scale: Vec3,
    last_mag: Option<Vec3>,
    baro_ref_m: Option<f32>,
    last_baro_m: Option<f32>,
    origin: Option<Origin>,
    t_mag: Option<Timestamp>,
    t_vert: Option<Timestamp>,
    t_gnss_pos: Option<Timestamp>,
    t_gnss_vel: Option<Timestamp>,
    gnss_reject_since: Option<Timestamp>,
    /// The first moment the GNSS horizontal velocity was refused
    /// continuously (ADR-0037).
    gnss_vel_reject_since: Option<Timestamp>,
    /// The horizontal position's uncertainty passed its level check at the
    /// last update (ADR-0037: the hysteresis of PX4's `COM_POS_FS_EPH`).
    h_pos_ok: bool,
    /// "Vehicle on the ground" hint from the caller (disarm or landing detection).
    ground_hint: bool,
    /// "Ground effect expected" from the caller (HL1): take-off or landing
    /// near the ground, where rotor wash makes the barometer read low.
    gnd_effect: bool,
    /// The last update at which it was expected (it holds for
    /// [`GND_EFFECT_HOLD_US`] after).
    gnd_effect_t: Option<Timestamp>,
    /// The first moment the IMU has been continuously still.
    still_since: Option<Timestamp>,
    /// Fixed-position reference (horizontal) when there is no aiding measurement.
    no_aid_ref: Option<Vec3>,
    /// Time of the last pseudo-measurement.
    t_pseudo: Option<Timestamp>,
    /// Sum of the horizontal specific force in the last period, for drag fusion.
    acc_xy_sum: [f32; 2],
    acc_n: u32,
    /// Velocity variance owed to accelerometer samples that clipped since
    /// the last covariance prediction, (m/s)² per axis (HL2; added at the
    /// next [`Self::flush_cov`]).
    clip_vel_var: f32,
    /// The envelopes, the bias inhibit and the zero rate sum ([`rest`]).
    rest: rest::RestState,
    /// Health-check restarts since power-up (kept across them).
    restarts: u32,
    /// The magnetometer samples refused since the first refusal.
    mag_win: mag_check::MagWindow,
    /// The compass was shown inconsistent and may not reset the heading
    /// until a tested consistent window clears it.
    mag_distrusted: bool,
    /// The compass's refusal was reported while the heading was kept on
    /// the GNSS-aided estimate; cleared when the compass fuses or resets.
    mag_kept_reported: bool,
    /// The compass repeating one reading ([`mag_frozen`]).
    mag_frozen: mag_frozen::FrozenCheck,
    /// Whether the GNSS velocity carries heading information
    /// ([`heading_obs`]).
    heading_obs: heading_obs::HeadingObs,
    /// The declination in use ([`declination`]).
    decl: declination::Declination,
    /// The barometer's bias against the GNSS height ([`height_aid`]).
    height: height_aid::HeightAid,
    /// A heading source has set the yaw (PX4's `yaw_align`).
    yaw_aligned: bool,
    /// The yaw is not aligned and not observable this step (PX4's
    /// `heading_observable` false): no measurement sees or moves it, it
    /// follows the gyro alone.
    yaw_held: bool,
    /// State at the start of the covariance interval not yet predicted.
    cov_from: Nav,
    /// Length of that interval, s, and its IMU sample count.
    cov_dt: f32,
    cov_n: u8,
    /// Measurements waiting for their turn (ADR-0012: one source a step).
    pending: Pending,
    /// The source that gets the next turn first (`SRC_*`).
    turn: u8,
}

/// Measurements that arrived and wait for a step of their own. A newer
/// sample replaces a waiting one of the same source.
#[derive(Clone, Copy, Debug)]
struct Pending {
    gnss_pos: Option<GnssFix>,
    /// The velocity of a fix whose position was already fused.
    gnss_vel: Option<GnssFix>,
    baro_m: Option<f32>,
    mag: Option<Vec3>,
    /// The fixed-position half of an in-air pseudo-measurement.
    pseudo_pos: bool,
}

impl Pending {
    const NONE: Self = Self {
        gnss_pos: None,
        gnss_vel: None,
        baro_m: None,
        mag: None,
        pseudo_pos: false,
    };
}

/// Fusion sources in turn order. A later source type (airspeed, sideslip,
/// optical flow) is one more entry here.
const SRC_GNSS_POS: u8 = 0;
const SRC_GNSS_VEL: u8 = 1;
const SRC_BARO: u8 = 2;
const SRC_MAG: u8 = 3;
const SRC_PSEUDO: u8 = 4;
const SRC_PSEUDO_POS: u8 = 5;
const SRC_COUNT: u8 = 6;

/// How long the ground-effect dead zone holds after the caller last
/// expected ground effect, µs (PX4's `GNDEFFECT_TIMEOUT`, 10 s): it covers
/// the climb out of a take-off and the last of a landing.
pub const GND_EFFECT_HOLD_US: i64 = 10_000_000;

/// The acceleration uncertainty of a sample whose accelerometer clipped
/// (`ImuSample::accel_clipped`, HL2), m/s² one sigma: its velocity increment
/// adds `(ACCEL_CLIP_SD_MPS2 · dt)²` to each velocity variance. PX4's EKF2
/// replaces its accelerometer noise by the same value on a clip
/// (`BADACC_BIAS_PNOISE`, 4.9 m/s², half a g). A constant, not a parameter:
/// the sample's true value is unknown beyond the range, so no setting can
/// make it right; it only makes the next height or speed measurement count.
pub const ACCEL_CLIP_SD_MPS2: f32 = 4.9;

/// The horizontal position uncertainty (1 sigma, the root of the summed
/// north and east variances) under which the position becomes valid, m
/// (ADR-0037). PX4 gates its autonomous modes on 5 m (`COM_POS_FS_EPH`);
/// ours is the stricter 3 m it always was, since home is taken from the
/// first valid position.
pub const EPH_VALID_M: f32 = 3.0;

/// Once valid, the position stays valid up to this many times
/// [`EPH_VALID_M`] (PX4's factor in `checkPosVelValidity`, 2.5): an
/// uncertainty that grows on dead reckoning does not flicker the flag at
/// the threshold.
pub const EPH_KEEP_FACTOR: f32 = 2.5;

/// How far the body rate may have strayed, unseen, from the straight line
/// between the rates measured at the two ends of a gap in the IMU samples,
/// rad/s (5 °/s). Across a gap longer than `max_imu_gap_us` the attitude
/// is turned by the mean of the two rates, and what that may miss is
/// `gap · (|ω_after − ω_before| / 2 + GAP_RATE_MARGIN_RPS)` (1σ, each axis).
/// A change of rate shows at the gap's ends; the margin covers only what
/// left no trace there, and is set just above what the filter itself
/// counts as not turning (the still detector's 0.05 rad/s, 3 °/s). At rest,
/// or in a steady turn, it is the whole bound: the tilt then stays valid up
/// to a gap of about 350 ms; a gap across which the rate changed by
/// 1 rad/s invalidates it past about 60 ms (DL267). PX4's EKF2 adds nothing
/// for a gap (it bounds each step's integration time instead).
pub const GAP_RATE_MARGIN_RPS: f32 = 5.0 * core::f32::consts::PI / 180.0;

/// A compass may reset the heading only while the vehicle turns slower
/// than this, rad/s (10 °/s), or is at rest: a reset is never a snap in
/// the middle of a turn ([`mag_check`]).
pub const MAG_RESET_RATE_MAX_RPS: f32 = 10.0 * core::f32::consts::PI / 180.0;

/// The yaw variance while no heading source has aligned the yaw, rad²
/// (1σ of 3 rad: unknown). It starts there and is held at most there,
/// uncorrelated with the other states; no measurement sees it, so its
/// value only says "unknown" ([`StateFlags::heading_valid`] needs the
/// alignment anyway). PX4's EKF2 starts its yaw variance small and limits
/// it to its heading noise while the heading is not observable; its
/// commander reads the alignment flag, not the variance.
pub const UNALIGNED_YAW_VAR: f32 = 3.0 * 3.0;

impl Estimator {
    /// Uninitialized filter.
    #[must_use]
    pub const fn new(cfg: EstimatorConfig) -> Self {
        Self {
            cfg,
            nav: Nav::ZERO,
            cov: Cov::ZERO,
            running: false,
            init: InitAccum::EMPTY,
            last_imu_t: None,
            imu_seen_t: None,
            last_rate_rps: Vec3::ZERO,
            imu_future_stamps: 0,
            gyro_raw: Vec3::ZERO,
            accel_offset: Vec3::ZERO,
            accel_scale: Vec3::new(1.0, 1.0, 1.0),
            mag_offset: Vec3::ZERO,
            mag_scale: Vec3::new(1.0, 1.0, 1.0),
            last_mag: None,
            baro_ref_m: None,
            last_baro_m: None,
            origin: None,
            t_mag: None,
            t_vert: None,
            t_gnss_pos: None,
            t_gnss_vel: None,
            gnss_reject_since: None,
            gnss_vel_reject_since: None,
            h_pos_ok: false,
            ground_hint: false,
            gnd_effect: false,
            gnd_effect_t: None,
            still_since: None,
            no_aid_ref: None,
            t_pseudo: None,
            acc_xy_sum: [0.0; 2],
            acc_n: 0,
            clip_vel_var: 0.0,
            rest: rest::RestState::EMPTY,
            restarts: 0,
            mag_win: mag_check::MagWindow::EMPTY,
            mag_distrusted: false,
            mag_kept_reported: false,
            mag_frozen: mag_frozen::FrozenCheck::EMPTY,
            heading_obs: heading_obs::HeadingObs::EMPTY,
            decl: declination::Declination::new(cfg.mag_declination_rad),
            height: height_aid::HeightAid::EMPTY,
            yaw_aligned: false,
            yaw_held: true,
            cov_from: Nav::ZERO,
            cov_dt: 0.0,
            cov_n: 0,
            pending: Pending::NONE,
            turn: 0,
        }
    }

    /// "Vehicle on the ground" hint. The core supplies it every step (`true` if
    /// disarm or landing has been detected).
    ///
    /// A still IMU alone is not enough: hover also looks still to the IMU; a vehicle
    /// drifting at constant speed in wind must not be told "the speed is
    /// zero". The zero-velocity pseudo-measurement is made only while this hint is on.
    pub fn set_ground_hint(&mut self, on_ground: bool) {
        self.ground_hint = on_ground;
    }

    /// "Ground effect expected" (HL1): the caller supplies it every step,
    /// `true` while the vehicle is armed on the ground, taking off or
    /// descending to land. Rotor wash near the ground raises the static
    /// pressure, so the barometer reads low; while this holds, and for
    /// [`GND_EFFECT_HOLD_US`] after (PX4's timeout), a barometer that reads
    /// below the estimate is believed only beyond
    /// [`EstimatorConfig::gnd_effect_dead_zone_m`]. Cleared at once when it
    /// is off on the ground (disarmed).
    pub fn set_ground_effect(&mut self, expected: bool) {
        self.gnd_effect = expected;
    }

    /// Whether the barometer's ground-effect dead zone applies at `t`.
    fn in_ground_effect(&self, t: Timestamp) -> bool {
        self.gnd_effect
            || self
                .gnd_effect_t
                .is_some_and(|at| t >= at && t.duration_since(at).as_micros() <= GND_EFFECT_HOLD_US)
    }

    /// Processes the sensor samples of one control step.
    ///
    /// Order: IMU prediction (in sample order), then magnetometer, barometer,
    /// GNSS corrections, then the health check. An implausible or non-finite
    /// sample does not enter the filter.
    pub fn update(&mut self, t: Timestamp, input: &Inputs<'_>) -> Report {
        let mut rep = Report::default();
        if self.gnd_effect {
            self.gnd_effect_t = Some(t);
        } else if self.ground_hint {
            // Not expected and on the ground (PX4: not in the air): off.
            self.gnd_effect_t = None;
        }
        let mag = latest_mag(input.mag).map(|m| {
            let d = m - self.mag_offset;
            Vec3::new(
                d.x * self.mag_scale.x,
                d.y * self.mag_scale.y,
                d.z * self.mag_scale.z,
            )
        });
        let baro = latest_baro(input.baro);
        if !self.running {
            for s in input.imu {
                self.on_imu(t, s, false);
            }
            if mag.is_some() {
                self.last_mag = mag;
            }
            if baro.is_some() {
                self.last_baro_m = baro;
            }
            self.try_finish_init();
            return rep;
        }
        // PX4's `heading_observable`: a yaw not aligned is still observed
        // by GNSS aiding while the vehicle moves (a heading error then
        // shows in the velocity), never at rest.
        let ne_aided = self.recent(self.t_gnss_pos, t) || self.recent(self.t_gnss_vel, t);
        self.yaw_held = !self.yaw_aligned && (!ne_aided || self.at_rest(t));
        if let Some(m) = mag {
            self.check_mag_frozen(t, m, &mut rep);
        }
        // What arrived waits for its turn; a newer sample replaces a
        // waiting one. A frozen compass's does not.
        if mag.is_some() && !self.mag_frozen.frozen() {
            self.pending.mag = mag;
        }
        if baro.is_some() {
            self.pending.baro_m = baro;
        }
        if let Some(g) = input
            .gnss
            .iter()
            .rev()
            .find(|g| g.fix_type.has_horizontal())
        {
            self.pending.gnss_pos = Some(*g);
            self.pending.gnss_vel = None;
        }
        if self.recent(self.t_gnss_pos, t) || self.recent(self.t_gnss_vel, t) {
            self.no_aid_ref = None;
            self.pending.pseudo_pos = false;
        }
        // One piece of covariance work a step (ADR-0012): either the
        // prediction or one fusion source, in turn. The prediction waits
        // while sources fuse, at most twice its interval; then it goes
        // first and the sources wait a step.
        let n_imu = u8::try_from(input.imu.len()).unwrap_or(u8::MAX);
        let must_predict =
            self.cov_n.saturating_add(n_imu) >= self.cfg.cov_every_n_imu.saturating_mul(2);
        let source = if must_predict {
            None
        } else {
            self.next_source(t)
        };
        for s in input.imu {
            self.on_imu(t, s, source.is_some());
        }
        self.update_bias_inhibit(t);
        if let Some(src) = source {
            self.turn = (src + 1) % SRC_COUNT;
        }
        match source {
            Some(SRC_GNSS_POS) => {
                if let Some(g) = self.pending.gnss_pos.take() {
                    let reset = self.fuse_gnss_pos(t, &g);
                    rep.diverged |= reset.is_some();
                    rep.pos_reset_ned_m = reset;
                    self.update_declination(&g, &mut rep);
                    if reset.is_none() && g.vel_ned_mps.is_finite() {
                        self.pending.gnss_vel = Some(g);
                    }
                }
            }
            Some(SRC_GNSS_VEL) => {
                if let Some(g) = self.pending.gnss_vel.take() {
                    self.fuse_gnss_vel(t, &g);
                }
            }
            Some(SRC_BARO) => {
                if let Some(h) = self.pending.baro_m.take() {
                    self.fuse_baro(t, h);
                }
            }
            Some(SRC_MAG) => {
                if let Some(m) = self.pending.mag.take() {
                    self.fuse_mag(t, m, &mut rep);
                }
            }
            Some(SRC_PSEUDO) => self.fuse_pseudo(t),
            Some(SRC_PSEUDO_POS) => self.fuse_pseudo_pos(),
            _ => {}
        }
        if let Some(reason) = self.health() {
            rep.diverged = true;
            rep.restart = Some(reason);
            // The filter starts again; when the IMU last answered is a fact
            // about the sensor, not about the filter, and is kept, and so
            // is the count of restarts.
            let (seen, future) = (self.imu_seen_t, self.imu_future_stamps);
            let restarts = self.restarts.saturating_add(1);
            *self = Self::new(self.cfg);
            self.imu_seen_t = seen;
            self.imu_future_stamps = future;
            self.restarts = restarts;
        }
        // The uncertainty's level check, with PX4's hysteresis: valid under
        // `EPH_VALID_M`, kept up to `EPH_KEEP_FACTOR` times it.
        let eph2 = self.horizontal_pos_var();
        let limit = if self.h_pos_ok {
            EPH_KEEP_FACTOR * EPH_VALID_M
        } else {
            EPH_VALID_M
        };
        self.h_pos_ok = eph2 < limit * limit;
        rep
    }
}

fn latest_mag(s: &[MagSample]) -> Option<Vec3> {
    s.iter()
        .rev()
        .map(|m| m.field_gauss)
        .find(|f| f.is_finite() && f.norm_squared() > 0.0)
}

fn latest_baro(s: &[BaroSample]) -> Option<f32> {
    s.iter().rev().find_map(|b| baro_altitude_m(b.pressure_pa))
}

#[cfg(test)]
mod tests;
