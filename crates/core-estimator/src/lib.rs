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

mod config;
pub mod declination;
pub mod ekf;
mod fusion;
pub mod heading_obs;
pub mod height_aid;
pub mod mag_check;
pub mod mag_frozen;
pub mod magmodel;
pub mod nav;
pub mod rest;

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

    /// Configuration.
    #[must_use]
    pub const fn config(&self) -> &EstimatorConfig {
        &self.cfg
    }

    /// Whether initialization is complete.
    #[must_use]
    pub const fn is_initialized(&self) -> bool {
        self.running
    }

    /// Whether a heading source has aligned the yaw (PX4's `yaw_align`).
    /// Only the compass does today (PX4 also has GNSS yaw, vision yaw and
    /// its yaw estimator from GNSS velocity, none of which is here); without
    /// one the yaw started at zero and follows the gyro alone.
    #[must_use]
    pub const fn yaw_aligned(&self) -> bool {
        self.running && self.yaw_aligned
    }

    /// The compass was shown inconsistent (its refused readings wandered
    /// as the vehicle turned, or its strength is no Earth field) and may
    /// neither reset nor move the heading (PX4's `mag_fault`: it is not
    /// fused) until a turn it follows clears it.
    #[must_use]
    pub const fn mag_distrusted(&self) -> bool {
        self.mag_distrusted
    }

    /// The compass repeats one reading while the vehicle turns
    /// ([`mag_frozen`]): it is not fused until its readings change again.
    #[must_use]
    pub const fn mag_frozen(&self) -> bool {
        self.mag_frozen.frozen()
    }

    /// Sets the accelerometer calibration (`ACC_OFF_*`, `ACC_SCALE_*`):
    /// every sample is used as `(raw - offset) * scale`. Values that are
    /// not finite, or a scale that is not positive, leave it unchanged.
    pub fn set_accel_cal(&mut self, offset_mps2: Vec3, scale: Vec3) {
        if offset_mps2.is_finite()
            && scale.is_finite()
            && scale.x > 0.0
            && scale.y > 0.0
            && scale.z > 0.0
        {
            self.accel_offset = offset_mps2;
            self.accel_scale = scale;
        }
    }

    /// Sets the compass calibration (`MAG_OFF_*`, `MAG_SCALE_*`): every
    /// sample is used as `(raw - offset) * scale`. Values that are not
    /// finite, or a scale that is not positive, leave it unchanged.
    pub fn set_mag_cal(&mut self, offset_gauss: Vec3, scale: Vec3) {
        if offset_gauss.is_finite()
            && scale.is_finite()
            && scale.x > 0.0
            && scale.y > 0.0
            && scale.z > 0.0
        {
            self.mag_offset = offset_gauss;
            self.mag_scale = scale;
        }
    }

    /// Takes a freshly measured gyro bias (the mean of a still window),
    /// as the start-up does. Limited like every bias correction; a value
    /// that is not finite changes nothing.
    pub fn set_gyro_bias(&mut self, bias_rps: Vec3) {
        if bias_rps.is_finite() {
            self.nav.bg = bias_rps.clamp_symmetric(rest::GYRO_BIAS_LIMIT_RPS);
        }
    }

    /// Covariance (internal representation; for tests and diagnostics).
    #[must_use]
    pub const fn covariance(&self) -> &Cov {
        &self.cov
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

    /// North plus east position variance, m² (the square of PX4's `eph`).
    fn horizontal_pos_var(&self) -> f32 {
        self.cov.quadratic_form(&pos_row(&self.nav, 0))
            + self.cov.quadratic_form(&pos_row(&self.nav, 1))
    }

    /// Whether the horizontal estimate is still aided or within its dead
    /// reckoning time (ADR-0037, PX4's `isLocalHorizontalPositionValid`):
    /// a GNSS position has been fused since the start, and a GNSS position
    /// or velocity was fused within [`EstimatorConfig::noaid_timeout_us`].
    /// The barometer, the compass and the pseudo-measurements do not count
    /// (they do not bound the horizontal drift); neither does the drag
    /// fusion (PX4 counts it only together with airspeed on a fixed wing).
    ///
    /// A receiver that keeps reporting while the gate refuses both its
    /// position and its velocity is not silence: the estimate contradicts
    /// it (a wrong heading flies the vehicle one way while the estimate
    /// goes the other). That ends the dead reckoning after
    /// [`EstimatorConfig::sensor_timeout_us`] of refused velocity, as
    /// ArduPilot's EKF failsafe acts on a second of failing innovations
    /// and PX4 resets its yaw after the same second; dead reckoning on
    /// the IMU alone is for a receiver that went silent.
    fn horizontal_aided(&self, t: Timestamp) -> bool {
        let last = match (self.t_gnss_pos, self.t_gnss_vel) {
            (Some(p), Some(v)) => p.max(v),
            (Some(p), None) => p,
            (None, _) => return false,
        };
        let contradicted = !self.recent(self.t_gnss_pos, t)
            && self.gnss_vel_reject_since.is_some_and(|s| {
                t >= s && t.duration_since(s).as_micros() >= self.cfg.sensor_timeout_us
            });
        !contradicted
            && t >= last
            && t.duration_since(last).as_micros() <= self.cfg.noaid_timeout_us
    }

    /// Interpreted state exposed to the outside.
    #[must_use]
    pub fn state(&self, t: Timestamp) -> State {
        let mut s = State {
            t,
            ..State::default()
        };
        if !self.running {
            return s;
        }
        let n = &self.nav;
        s.pos_ned_m = n.p;
        s.vel_ned_mps = n.v;
        s.att = n.q;
        s.gyro_rps = self.gyro_raw - n.bg;
        s.gyro_bias_rps = n.bg;
        s.accel_bias_mps2 = n.ba;
        if let Some(o) = self.origin {
            s.origin_lat_1e7 = o.lat_1e7;
            s.origin_lon_1e7 = o.lon_1e7;
            s.origin_alt_mm = o.alt_mm;
        }
        s.flags = self.flags(t);
        s
    }

    /// How many IMU samples were refused for a stamp after the step that
    /// brought them (since the filter was made; a restart keeps it). They
    /// are not usable: a driver that stamps every sample so goes silent.
    #[must_use]
    pub const fn imu_future_stamps(&self) -> u32 {
        self.imu_future_stamps
    }

    /// Pulls every kept time after `t` back to `t`: the caller's step
    /// clock was re-anchored after a jump, and the durations measured from
    /// them restart rather than wait for the clock to catch up (an IMU
    /// that goes quiet just then is seen as quiet, and later samples are
    /// not refused as older than the last one).
    pub fn reanchor(&mut self, t: Timestamp) {
        for s in [
            &mut self.init.start,
            &mut self.last_imu_t,
            &mut self.imu_seen_t,
            &mut self.t_mag,
            &mut self.t_vert,
            &mut self.t_gnss_pos,
            &mut self.t_gnss_vel,
            &mut self.gnss_reject_since,
            &mut self.gnss_vel_reject_since,
            &mut self.gnd_effect_t,
            &mut self.still_since,
            &mut self.t_pseudo,
        ] {
            if let Some(v) = s.as_mut() {
                *v = (*v).min(t);
            }
        }
        self.height.reanchor(t);
    }

    /// The barometer's bias against the GNSS height, m ([`height_aid`]):
    /// its height less the filter's.
    #[must_use]
    pub const fn baro_bias_m(&self) -> f32 {
        self.height.baro_bias_m()
    }

    /// How long ago the IMU last gave a usable sample, µs, at the step time
    /// `t`: `i64::MAX` if it never did, 0 for a `t` before it (no step
    /// runs with one: the core refuses a time that goes back). A sample
    /// counts when the filter took it, or when its driver marked it clipped
    /// and its values are plausible (the sensor answers); a non-finite one,
    /// one beyond any gyro's range, one stamped after the step that brings
    /// it, and one whose stamp does not advance do not.
    #[must_use]
    pub fn imu_age_us(&self, t: Timestamp) -> i64 {
        match self.imu_seen_t {
            Some(l) if t >= l => t.duration_since(l).as_micros(),
            Some(_) => 0,
            None => i64::MAX,
        }
    }

    /// Whether the IMU is silent at `t`: no usable sample for longer than
    /// [`EstimatorConfig::max_imu_gap_us`], the longest interval the filter
    /// integrates sample by sample. Past it the rate the last sample read
    /// is not the vehicle's any more, and the sample that ends the gap
    /// adds what the gap may hide to the attitude's uncertainty
    /// ([`GAP_RATE_MARGIN_RPS`]). The attitude itself stays valid through a
    /// silence of up to `sensor_timeout_us` (1 s, the time after which PX4's
    /// commander calls a stale attitude invalid, DL267).
    #[must_use]
    pub fn imu_silent(&self, t: Timestamp) -> bool {
        self.imu_age_us(t) > self.cfg.max_imu_gap_us
    }

    /// The IMU has been still for `still_confirm_us` (PX4's
    /// `vehicle_at_rest`).
    fn at_rest(&self, t: Timestamp) -> bool {
        self.still_since
            .is_some_and(|s| t >= s && t.duration_since(s).as_micros() >= self.cfg.still_confirm_us)
    }

    fn recent(&self, last: Option<Timestamp>, t: Timestamp) -> bool {
        last.is_some_and(|l| {
            t >= l && t.duration_since(l).as_micros() <= self.cfg.sensor_timeout_us
        })
    }

    fn flags(&self, t: Timestamp) -> StateFlags {
        let d = self.cov.diagonal();
        let pos_var = |i: usize| self.cov.quadratic_form(&pos_row(&self.nav, i));
        let vel_var = |i: usize| self.cov.quadratic_form(&vel_row(&self.nav, i));
        // ADR-0037 (PX4): the horizontal position and velocity stay valid
        // while a GNSS position or velocity was fused within the dead
        // reckoning time; a position the gate refuses while its velocity
        // still fuses is followed on that velocity, and the uncertainty
        // that grows meanwhile is checked against its limit.
        let aided = self.horizontal_aided(t);
        // The uncertainty only moves when a sample arrives, so a silent IMU
        // is checked by time too: an attitude no sample has refreshed for
        // `sensor_timeout_us` is not the vehicle's (PX4: stale after 1 s).
        let fresh = self.imu_age_us(t) <= self.cfg.sensor_timeout_us;
        StateFlags {
            initialized: true,
            // Tilt 1σ < ~3°; the yaw aligned by a heading source and its
            // 1σ < ~9°.
            attitude_valid: fresh && d[IR] + d[IR + 1] < 0.05 * 0.05,
            heading_valid: self.yaw_aligned && d[IR + 2] < 0.15 * 0.15,
            horizontal_velocity_valid: aided && vel_var(0) + vel_var(1) < 1.0,
            horizontal_position_valid: aided && self.h_pos_ok,
            vertical_valid: self.recent(self.t_vert, t) && pos_var(2) < 4.0,
        }
    }

    // ------------------------------------------------------------- prediction

    fn on_imu(&mut self, t: Timestamp, s: &ImuSample, fusing: bool) {
        if s.t > t {
            // Stamped after the step that brings it: refused. Taken, it
            // would be the newest stamp and every sample after it would
            // count as old until time caught up with it. Counted, so a
            // caller that stamps wrongly can see why its IMU is silent.
            self.imu_future_stamps = self.imu_future_stamps.saturating_add(1);
            return;
        }
        if !s.is_plausible() || s.gyro_clipped {
            self.on_gyro_saturation(t, s);
            return;
        }
        let a = s.accel_mps2 - self.accel_offset;
        let calibrated = ImuSample {
            accel_mps2: Vec3::new(
                a.x * self.accel_scale.x,
                a.y * self.accel_scale.y,
                a.z * self.accel_scale.z,
            ),
            ..*s
        };
        let s = &calibrated;
        let dt_us = match self.last_imu_t {
            Some(prev) if s.t <= prev => return,
            Some(prev) => s.t.duration_since(prev).as_micros(),
            None => i64::MAX,
        };
        self.last_imu_t = Some(s.t);
        self.imu_seen_t = Some(t);
        self.gyro_raw = s.gyro_rps;
        let rate_before = self.last_rate_rps;
        self.last_rate_rps = s.gyro_rps - self.nav.bg;
        // A clipped accelerometer sample (HL2) is not still, whatever it
        // reads: the sensor saw more than its range.
        let still = !s.accel_clipped
            && (s.gyro_rps - self.nav.bg).norm() < 0.05
            && (s.accel_mps2.norm() - self.cfg.gravity_mps2).abs() < 0.3;
        if still {
            self.still_since.get_or_insert(s.t);
        } else {
            self.still_since = None;
        }
        if !self.running {
            self.accumulate_init(s);
            return;
        }
        if dt_us > self.cfg.max_imu_gap_us {
            // Too long to integrate sample by sample: the rotation in the
            // gap was not measured. The attitude is turned by the mean of
            // the rates at its two ends, the sample is the new start, and
            // the attitude says what that may miss, no more: a short gap
            // at rest or in a steady turn keeps it valid, a long one, or
            // one across which the rate changed, does not.
            // Past 10 s the bound is far beyond any limit; the cap keeps
            // the numbers finite.
            #[allow(clippy::cast_precision_loss, reason = "capped at 10 s")]
            let gap_s = dt_us.min(10_000_000) as f32 * 1e-6;
            // The velocity and position follow on this sample's specific
            // force, taken at the gap's middle attitude.
            let (w0, w1) = (rate_before, self.last_rate_rps);
            let turn = (w0 + w1) * (0.5 * gap_s);
            if turn.is_finite() {
                let mid = self
                    .nav
                    .q
                    .compose(Quat::from_rotvec(turn * 0.5))
                    .normalize();
                let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
                let a_ned = mid.rotate(s.accel_mps2 - self.nav.ba) + g;
                let n = &mut self.nav;
                n.p = n.p + n.v * gap_s + a_ned * (0.5 * gap_s * gap_s);
                n.v += a_ned * gap_s;
                n.q = n.q.compose(Quat::from_rotvec(turn)).normalize();
            }
            let sd = gap_s * (0.5 * (w1 - w0).norm() + GAP_RATE_MARGIN_RPS);
            self.attitude_unknown(sd);
            return;
        }
        #[allow(clippy::cast_precision_loss, reason = "dt_us ≤ max_imu_gap_us")]
        let dt = dt_us as f32 * 1e-6;
        self.mag_frozen.on_gyro(s.gyro_rps, dt);
        if s.accel_clipped {
            // HL2, PX4's EKF2 on an accelerometer clip: the sample still
            // propagates (it is the best there is), but its velocity
            // increment is trusted no better than [`ACCEL_CLIP_SD_MPS2`],
            // and it is no measurement (PX4 skips its gravity fusion; here
            // the drag fusion's sum and the still detector leave it out).
            let sd = ACCEL_CLIP_SD_MPS2 * dt;
            self.clip_vel_var += sd * sd;
        } else {
            self.acc_xy_sum[0] += s.accel_mps2.x;
            self.acc_xy_sum[1] += s.accel_mps2.y;
            self.acc_n = self.acc_n.saturating_add(1);
        }
        let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
        if self.cov_n == 0 {
            self.cov_from = self.nav;
        }
        self.rest_on_imu(t, s.gyro_rps, s.accel_mps2, dt);
        self.nav = nav::propagate(&self.nav, s.gyro_rps, s.accel_mps2, g, dt);
        self.cov_dt += dt;
        self.cov_n = self.cov_n.saturating_add(1);
        let k = self.cfg.cov_every_n_imu;
        if self.cov_n >= k && (!fusing || self.cov_n >= k.saturating_mul(2)) {
            self.flush_cov();
        }
    }

    /// Covariance prediction over the samples since the last one (ADR-0012):
    /// Φ and Q over the whole interval, linearised at the state at its start.
    /// The right-invariant Φ depends on the state, not on the IMU readings,
    /// so one first-order step stands for the interval.
    fn flush_cov(&mut self) {
        if self.cov_n == 0 {
            return;
        }
        let g = Vec3::new(0.0, 0.0, self.cfg.gravity_mps2);
        let dt = self.cov_dt;
        let from = self.cov_from;
        let phi = nav::transition_blocks(&from, g, dt);
        // Block-sparse Φ·P·Φᵀ + Q: the same result as the dense product,
        // a third of the work.
        self.cov = nav::propagate_cov(&self.cov, &phi);
        let c = &self.cfg;
        nav::add_process_noise(
            &mut self.cov,
            &from,
            c.gyro_noise_density * c.gyro_noise_density,
            c.accel_noise_density * c.accel_noise_density,
            c.gyro_bias_walk * c.gyro_bias_walk,
            c.accel_bias_walk * c.accel_bias_walk,
            dt,
        );
        let clip = core::mem::take(&mut self.clip_vel_var);
        if clip > 0.0 && clip.is_finite() {
            for i in IV..IV + 3 {
                self.cov.m[i][i] += clip;
            }
        }
        self.cov.symmetrize();
        if self.yaw_held {
            self.hold_unaligned_yaw();
        }
        self.cov_n = 0;
        self.cov_dt = 0.0;
    }

    /// The held yaw (not aligned, not observable) is kept out of the other
    /// states (PX4's EKF2 while the heading is not observable): its
    /// correlations are cut and its variance limited to
    /// [`UNALIGNED_YAW_VAR`]. With [`Self::fuse_scalar`] ignoring it, no
    /// measurement then moves it and it follows the gyro alone.
    fn hold_unaligned_yaw(&mut self) {
        let v = self.cov.get(IR + 2, IR + 2).unwrap_or(UNALIGNED_YAW_VAR);
        for j in 0..N {
            let _ = self.cov.set(IR + 2, j, 0.0);
            let _ = self.cov.set(j, IR + 2, 0.0);
        }
        let _ = self.cov.set(IR + 2, IR + 2, v.min(UNALIGNED_YAW_VAR));
    }

    // ----------------------------------------------------------- initialization

    fn accumulate_init(&mut self, s: &ImuSample) {
        let g = self.cfg.gravity_mps2;
        let still =
            !s.accel_clipped && s.gyro_rps.norm() < 0.3 && (s.accel_mps2.norm() - g).abs() < 1.5;
        if !still {
            self.init = InitAccum::EMPTY;
            return;
        }
        let a = &mut self.init;
        if a.start.is_none() {
            a.start = Some(s.t);
        }
        a.acc_sum += s.accel_mps2;
        a.gyro_sum += s.gyro_rps;
        a.n = a.n.saturating_add(1);
    }

    fn try_finish_init(&mut self) {
        let a = self.init;
        let (Some(start), Some(last)) = (a.start, self.last_imu_t) else {
            return;
        };
        if a.n < 10 || last.duration_since(start).as_micros() < self.cfg.init_duration_us {
            return;
        }
        #[allow(clippy::cast_precision_loss, reason = "sample count is small")]
        let inv_n = 1.0 / a.n as f32;
        let f = a.acc_sum * inv_n;
        let gyro_mean = a.gyro_sum * inv_n;
        // If the average is still not stationary (slow rotation), the window restarts.
        if gyro_mean.norm() > 0.1 {
            self.init = InitAccum::EMPTY;
            return;
        }
        // While still, specific force f = Rᵀ·(0, 0, -g).
        let roll = libm::atan2f(-f.y, -f.z);
        let pitch = libm::atan2f(f.x, libm::sqrtf(f.y * f.y + f.z * f.z));
        // Without a compass the yaw starts at zero, not aligned (PX4's
        // EKF2 starts every boot near zero the same way).
        let (yaw, yaw_var, aligned) = match self.last_mag {
            Some(m) => {
                // Tilt-free field, ψ = δ - heading(R_tilt·m).
                let h = Quat::from_euler(roll, pitch, 0.0).rotate(m);
                let yaw = wrap_pi(self.decl.rad() - libm::atan2f(h.y, h.x));
                (yaw, 0.1 * 0.1, true)
            }
            None => (0.0, UNALIGNED_YAW_VAR, false),
        };
        self.yaw_aligned = aligned;
        self.yaw_held = !aligned;
        self.nav = Nav {
            q: Quat::from_euler(roll, pitch, yaw),
            v: Vec3::ZERO,
            p: Vec3::ZERO,
            bg: gyro_mean,
            ba: Vec3::ZERO,
        };
        let mut d = [0.0; N];
        d[IR] = 0.03 * 0.03;
        d[IR + 1] = 0.03 * 0.03;
        d[IR + 2] = yaw_var;
        for i in 0..3 {
            d[IV + i] = 0.3 * 0.3;
            d[IP + i] = 1.0;
            d[IBG + i] = 0.005 * 0.005;
            d[IBA + i] = 0.1 * 0.1;
        }
        self.cov = Cov::from_diagonal(&d);
        // Height origin: the initialization point is 0 m.
        self.baro_ref_m = self.last_baro_m;
        self.running = true;
        self.init = InitAccum::EMPTY;
    }

    // ---------------------------------------------------------- correction

    /// Sequential scalar update. `r` is the innovation of this row (at prediction time),
    /// `dx` is the correction accumulated in this batch. Returns `true` if it passes the gate.
    ///
    /// While the yaw is held (not aligned, not observable) the row's yaw
    /// entry is dropped and the yaw gets no gain (PX4's EKF2 zeroes the
    /// heading gain while the heading is not observable): a height, a
    /// zero-velocity or a fixed-position measurement says nothing about
    /// the heading, and its tiny correlations with the yaw's large variance
    /// turned the yaw at random (2026-11-27: 0.15 rad in 100 s at rest).
    fn fuse_scalar(&mut self, h: &[f32; N], r: f32, var: f32, dx: &mut [f32; N]) -> bool {
        self.fuse_scalar_gated(h, r, var, dx, true)
    }

    /// [`Self::fuse_scalar`] without the innovation gate: for what is
    /// known, not measured (the vehicle at rest does not move or turn).
    fn fuse_scalar_ungated(&mut self, h: &[f32; N], r: f32, var: f32, dx: &mut [f32; N]) -> bool {
        self.fuse_scalar_gated(h, r, var, dx, false)
    }

    fn fuse_scalar_gated(
        &mut self,
        h: &[f32; N],
        r: f32,
        var: f32,
        dx: &mut [f32; N],
        gated: bool,
    ) -> bool {
        let mut h_held = *h;
        if self.yaw_held {
            h_held[IR + 2] = 0.0;
        }
        let h = &h_held;
        // Effect of the previous scalars in the batch: r_i - h·dx (linear model).
        let resid = r - dot(h, dx);
        let ph = self.cov.mul_vec(h);
        let s = dot(h, &ph) + var;
        if !s.is_finite() || s <= 0.0 || !resid.is_finite() {
            return false;
        }
        let gate = self.cfg.gate_sigma;
        if gated && resid * resid > gate * gate * s {
            return false;
        }
        let mut k = [0.0; N];
        for (ki, &p) in k.iter_mut().zip(ph.iter()) {
            *ki = p / s;
        }
        if self.yaw_held {
            k[IR + 2] = 0.0;
        }
        self.mask_bias_gain(&mut k);
        for (d, &ki) in dx.iter_mut().zip(k.iter()) {
            *d += ki * resid;
        }
        // Joseph: A = P - k·(hP); P = A - (A·hᵀ)·kᵀ + σ²·k·kᵀ.
        let p = &mut self.cov.m;
        for (row, &ki) in p.iter_mut().zip(k.iter()) {
            for (x, &phj) in row.iter_mut().zip(ph.iter()) {
                *x -= ki * phj;
            }
        }
        let ah = self.cov.mul_vec(h);
        for ((row, &ai), &ki) in self.cov.m.iter_mut().zip(ah.iter()).zip(k.iter()) {
            for (x, &kj) in row.iter_mut().zip(k.iter()) {
                *x += (var * ki - ai) * kj;
            }
        }
        true
    }

    fn apply(&mut self, dx: &[f32; N]) {
        self.nav.correct(dx);
        self.nav.bg = self.nav.bg.clamp_symmetric(rest::GYRO_BIAS_LIMIT_RPS);
        self.nav.ba = self.nav.ba.clamp_symmetric(rest::ACCEL_BIAS_LIMIT_MPS2);
        self.cov.symmetrize();
    }

    /// A gyro sample the sensor clipped (`ImuSample::gyro_clipped`, set by
    /// its driver), or a finite one beyond any gyro's range: the current
    /// rotation is unknown.
    ///
    /// The sample is not integrated (its value is wrong), but the attitude uncertainty is
    /// honestly increased: otherwise the filter would stay "valid" without knowing the rotation it missed.
    /// The attitude flag drops and the core goes to failsafe;
    /// GNSS/pseudo-measurements make the attitude converge again. (x-io Fusion restarts the
    /// algorithm in the same situation; the idea is from its README.)
    fn on_gyro_saturation(&mut self, t: Timestamp, s: &ImuSample) {
        let g = s.gyro_rps;
        // Clipped, as the driver says (only it knows the range it set), or
        // finite beyond the range of any gyro.
        let saturated = s.gyro_clipped || (g.is_finite() && g.max_abs() >= GYRO_PLAUSIBLE_RPS);
        if !saturated {
            return;
        }
        if s.is_plausible() {
            // Clipped as its driver says, within what a gyro can read: the
            // sensor answers. Beyond any gyro's range it is not a reading.
            self.imu_seen_t = Some(t);
        }
        if !self.running {
            return;
        }
        self.attitude_unknown(self.cfg.gyro_saturation_att_sd_rad);
        // The timestamp advances: after a saturated interval it is not integrated.
        self.last_imu_t = Some(s.t);
    }

    /// A rotation the filter did not measure, of `sd` rad (1σ, each axis):
    /// a saturated gyro ([`EstimatorConfig::gyro_saturation_att_sd_rad`]),
    /// a gap in the samples longer than it integrates across
    /// ([`GAP_RATE_MARGIN_RPS`]). The attitude's variance is raised by it
    /// and its relation to the other states is cut.
    fn attitude_unknown(&mut self, sd: f32) {
        self.flush_cov();
        // The missed rotation is a new error independent of the old error: the attitude's
        // relation to the other states is cut and its variance is increased. (Increasing only the
        // diagonal spoils the conditioning in f32 and makes Cholesky fail.)
        for i in IR..IR + 3 {
            let v = self.cov.get(i, i).unwrap_or(0.0);
            for j in 0..N {
                if !(IR..IR + 3).contains(&j) {
                    let _ = self.cov.set(i, j, 0.0);
                    let _ = self.cov.set(j, i, 0.0);
                }
            }
            // Tilt σ ≤ ~29°, yaw σ ≤ 1 rad: the attitude is clearly invalid but stays
            // below the `healthy()` limit (sum of tilt variances < 1);
            // otherwise the filter would be deemed diverged and start from scratch.
            // A yaw not aligned keeps its own limit.
            let cap = match (i == IR + 2, self.yaw_aligned) {
                (true, true) => 1.0,
                (true, false) => UNALIGNED_YAW_VAR,
                (false, _) => 0.25,
            };
            let _ = self.cov.set(i, i, (v + sd * sd).min(cap));
        }
        if self.yaw_held {
            self.hold_unaligned_yaw();
        }
    }

    // ------------------------------------------------------------- health

    /// `None` when healthy, else why the filter must start again.
    fn health(&self) -> Option<RestartReason> {
        if !self.nav.is_finite() || !self.cov.is_finite() {
            return Some(RestartReason::NotFinite);
        }
        let d = self.cov.diagonal();
        if d.iter().any(|&x| x < 0.0) {
            return Some(RestartReason::NegativeVariance);
        }
        // Physical limits: beyond them is numerical divergence.
        // (The checks above leave no NaN here.)
        if d[IR] + d[IR + 1] >= 1.0 {
            return Some(RestartReason::Tilt);
        }
        if d[IR + 2] >= 20.0 {
            return Some(RestartReason::Heading);
        }
        if !(d[IV..IP].iter().all(|&x| x < 1e4) && self.nav.v.max_abs() < 300.0) {
            return Some(RestartReason::Velocity);
        }
        if !(d[IP..IBG].iter().all(|&x| x < 1e8) && self.nav.p.max_abs() < 1e6) {
            return Some(RestartReason::Position);
        }
        None
    }

    /// Health-check restarts since power-up (each also reported once in
    /// [`Report::restart`]).
    #[must_use]
    pub const fn restarts(&self) -> u32 {
        self.restarts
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

fn dot(a: &[f32; N], b: &[f32; N]) -> f32 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

#[cfg(test)]
mod tests;
