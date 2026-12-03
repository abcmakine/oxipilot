// SPDX-License-Identifier: BSD-3-Clause
//! Fixed-wing plant (ADR-0052 section 7 item 1, stage FW4).
//!
//! A small aerodynamic model, ours, written from the textbook
//! coefficient form and no aircraft file:
//!
//! - **lift** linear in the angle of attack up to the stall angle
//!   (`cl0 + cl_alpha·α`), then falling over `stall_drop_rad` to a flat
//!   plate's `sin 2α`; **drag** `cd0 + k·CL²` (CL held at its stall
//!   value past the stall), with the flat plate's `sin²α` added there;
//! - **moments** from the surfaces proportional to the deflection and the
//!   dynamic pressure, a static pitch and yaw stability, a roll from
//!   sideslip (dihedral) and damping in roll, pitch and yaw;
//! - **thrust** along body x, following the command with a first-order
//!   lag and falling linearly with the forward airspeed to zero at the
//!   propeller's pitch speed.
//!
//! Which servo moves what comes from the layout table ([`airframes`]),
//! the core's in plant form: a new layout is a table entry, the
//! coefficients a parameter set ([`PlaneParams`]). The plant is
//! deterministic and `no_std`, as the quad.

use sim_physics::{BodyParams, BodyState, Environment, V3, Wrench};

pub mod airframes;

pub use airframes::{PlaneAirframe, SurfaceDef};

/// Most motors a plane layout has.
pub const MAX_PLANE_MOTORS: usize = 4;

/// Plane parameters: mass, geometry, aerodynamic coefficients (per radian
/// where they take an angle), control power and propulsion.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PlaneParams {
    /// Layout: which servo moves what.
    pub airframe: &'static PlaneAirframe,
    /// Mass, kg.
    pub mass_kg: f32,
    /// Principal moments of inertia, kg·m².
    pub inertia_kgm2: V3,
    /// Wing area, m².
    pub wing_area_m2: f32,
    /// Wing span, m.
    pub span_m: f32,
    /// Mean chord, m.
    pub chord_m: f32,
    /// Lift coefficient at zero angle of attack.
    pub cl0: f32,
    /// Lift slope, per rad.
    pub cl_alpha: f32,
    /// Stall angle of attack, rad (both signs).
    pub alpha_stall_rad: f32,
    /// Angle past the stall over which the lift falls to the flat plate's, rad.
    pub stall_drop_rad: f32,
    /// Zero-lift drag coefficient.
    pub cd0: f32,
    /// Induced drag factor `k` of `k·CL²` (`1 / (π·e·AR)`).
    pub cd_induced: f32,
    /// Pitching moment coefficient at zero angle of attack.
    pub cm0: f32,
    /// Static pitch stability, per rad (negative: stable).
    pub cm_alpha: f32,
    /// Pitch damping, per unit `q·c / 2V` (negative).
    pub cm_q: f32,
    /// Side force from sideslip, per rad (negative).
    pub cy_beta: f32,
    /// Roll from sideslip (dihedral), per rad (negative: stable).
    pub cl_beta: f32,
    /// Roll damping, per unit `p·b / 2V` (negative).
    pub cl_p: f32,
    /// Static yaw stability (weathercock), per rad (positive: stable).
    pub cn_beta: f32,
    /// Yaw damping, per unit `r·b / 2V` (negative).
    pub cn_r: f32,
    /// Roll moment coefficient at a full roll demand of the surfaces.
    pub roll_control: f32,
    /// Pitch moment coefficient at a full pitch demand.
    pub pitch_control: f32,
    /// Yaw moment coefficient at a full yaw demand.
    pub yaw_control: f32,
    /// Static thrust of all motors together at full command, N.
    pub thrust_max_n: f32,
    /// Forward airspeed at which the propeller's thrust has fallen to zero, m/s.
    pub prop_pitch_speed_mps: f32,
    /// Motor time constant, s.
    pub motor_tau_s: f32,
}

impl PlaneParams {
    /// A 1 kg foam trainer, conventional layout: 1.2 m span, 0.25 m² of
    /// wing (aspect ratio 5.8), trimmed glide at about 11 m/s and 3°
    /// angle of attack, stall at 14° (about 7 m/s), 8 N static thrust.
    /// Typical rules-of-thumb values, **not measured** on a vehicle.
    #[must_use]
    pub const fn trainer_1kg() -> Self {
        Self {
            airframe: &airframes::CONVENTIONAL,
            mass_kg: 1.0,
            inertia_kgm2: V3::new(0.03, 0.04, 0.065),
            wing_area_m2: 0.25,
            span_m: 1.2,
            chord_m: 0.21,
            cl0: 0.25,
            cl_alpha: 4.8,
            alpha_stall_rad: 0.244,
            stall_drop_rad: 0.175,
            cd0: 0.035,
            cd_induced: 0.069,
            cm0: 0.03,
            cm_alpha: -0.6,
            cm_q: -12.0,
            cy_beta: -0.4,
            cl_beta: -0.05,
            cl_p: -0.45,
            cn_beta: 0.08,
            cn_r: -0.1,
            roll_control: 0.05,
            pitch_control: 0.3,
            yaw_control: 0.04,
            thrust_max_n: 8.0,
            prop_pitch_speed_mps: 25.0,
            motor_tau_s: 0.05,
        }
    }

    /// An 0.8 kg flying wing (elevons): 0.9 m span, 0.2 m² of wing, a
    /// small static margin and weak yaw stability (no fin but the
    /// winglets), stall at 12°. Typical values, **not measured**.
    #[must_use]
    pub const fn flying_wing_800g() -> Self {
        Self {
            airframe: &airframes::FLYING_WING,
            mass_kg: 0.8,
            inertia_kgm2: V3::new(0.015, 0.012, 0.026),
            wing_area_m2: 0.2,
            span_m: 0.9,
            chord_m: 0.23,
            cl0: 0.1,
            cl_alpha: 4.0,
            alpha_stall_rad: 0.21,
            stall_drop_rad: 0.175,
            cd0: 0.03,
            cd_induced: 0.08,
            cm0: 0.035,
            cm_alpha: -0.35,
            cm_q: -4.0,
            cy_beta: -0.2,
            cl_beta: -0.04,
            cl_p: -0.4,
            cn_beta: 0.03,
            cn_r: -0.05,
            roll_control: 0.06,
            pitch_control: 0.12,
            yaw_control: 0.0,
            thrust_max_n: 7.0,
            prop_pitch_speed_mps: 28.0,
            motor_tau_s: 0.05,
        }
    }

    /// These coefficients on another layout (a parameter set, not new
    /// plant code).
    #[must_use]
    pub const fn on(mut self, airframe: &'static PlaneAirframe) -> Self {
        self.airframe = airframe;
        self
    }

    /// Lift coefficient at angle of attack `alpha` (rad, any value).
    #[must_use]
    pub fn lift_coefficient(&self, alpha: f32) -> f32 {
        let a = alpha.abs();
        if a <= self.alpha_stall_rad {
            return self.cl0 + self.cl_alpha * alpha;
        }
        let sign = if alpha < 0.0 { -1.0 } else { 1.0 };
        let edge = self.cl0 + self.cl_alpha * self.alpha_stall_rad * sign;
        let plate = libm::sinf(2.0 * alpha);
        let k = if self.stall_drop_rad > 0.0 {
            (1.0 - (a - self.alpha_stall_rad) / self.stall_drop_rad).max(0.0)
        } else {
            0.0
        };
        edge * k + plate * (1.0 - k)
    }

    /// Drag coefficient at angle of attack `alpha` (rad).
    #[must_use]
    pub fn drag_coefficient(&self, alpha: f32) -> f32 {
        // The induced drag of the attached flow, held at its stall value
        // past the stall, where the separated flow's drag comes on top.
        let held = alpha.clamp(-self.alpha_stall_rad, self.alpha_stall_rad);
        let cl = self.cl0 + self.cl_alpha * held;
        let mut cd = self.cd0 + self.cd_induced * cl * cl;
        let a = alpha.abs();
        if a > self.alpha_stall_rad {
            let s = libm::sinf(a);
            let s0 = libm::sinf(self.alpha_stall_rad);
            cd += 1.2 * (s * s - s0 * s0);
        }
        cd
    }
}

/// The air relative to the body.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct AirData {
    /// True airspeed, m/s.
    pub airspeed_mps: f32,
    /// Angle of attack, rad.
    pub alpha_rad: f32,
    /// Sideslip, rad (positive: the air comes from the right).
    pub beta_rad: f32,
}

/// The body's air data: its velocity against the wind, in the body frame.
#[must_use]
pub fn air_data(s: &BodyState, env: &Environment) -> AirData {
    let v = s.att.rotate_inv(s.vel_ned_mps - env.wind_ned_mps);
    let va = v.norm();
    AirData {
        airspeed_mps: va,
        alpha_rad: libm::atan2f(v.z, v.x),
        beta_rad: if va > 1e-3 {
            libm::asinf((v.y / va).clamp(-1.0, 1.0))
        } else {
            0.0
        },
    }
}

/// Fixed-wing model.
#[derive(Clone, Debug)]
pub struct Plane {
    /// Parameters.
    pub params: PlaneParams,
    motor: [f32; MAX_PLANE_MOTORS],
}

impl Plane {
    /// A plane with its motors stopped.
    #[must_use]
    pub const fn new(params: PlaneParams) -> Self {
        Self {
            params,
            motor: [0.0; MAX_PLANE_MOTORS],
        }
    }

    /// Mass and inertia for the physics.
    #[must_use]
    pub const fn body_params(&self) -> BodyParams {
        BodyParams {
            mass_kg: self.params.mass_kg,
            inertia_kgm2: self.params.inertia_kgm2,
        }
    }

    /// Number of motors of the layout.
    #[must_use]
    pub const fn motor_count(&self) -> usize {
        if self.params.airframe.motors < MAX_PLANE_MOTORS {
            self.params.airframe.motors
        } else {
            MAX_PLANE_MOTORS
        }
    }

    /// The motors' normalised throttle after their lag, `[0, 1]`.
    #[must_use]
    pub const fn motor_speeds(&self) -> [f32; MAX_PLANE_MOTORS] {
        self.motor
    }

    /// The propeller thrust of all motors at forward airspeed `u_mps`, N.
    #[must_use]
    pub fn thrust_n(&self, u_mps: f32) -> f32 {
        let p = &self.params;
        let n = self.motor_count();
        if n == 0 {
            return 0.0;
        }
        let fall = if p.prop_pitch_speed_mps > 0.0 {
            (1.0 - u_mps.max(0.0) / p.prop_pitch_speed_mps).max(0.0)
        } else {
            0.0
        };
        #[allow(clippy::cast_precision_loss, reason = "at most four motors")]
        let each = p.thrust_max_n / n as f32;
        self.motor[..n].iter().map(|&c| each * c * fall).sum()
    }

    /// Applies the commands and returns the force and torque on the body.
    ///
    /// `motors[k]` is motor *k*'s command in `[0, 1]`, `servos[k]` servo
    /// *k*'s deflection in `[-1, 1]` (the layout says what it moves);
    /// out-of-range values are clipped, `NaN` counts as zero.
    pub fn update(
        &mut self,
        motors: &[f32],
        servos: &[f32],
        s: &BodyState,
        env: &Environment,
        dt: f32,
    ) -> Wrench {
        let p = self.params;
        let lag = if p.motor_tau_s > 0.0 {
            1.0 - libm::expf(-dt / p.motor_tau_s)
        } else {
            1.0
        };
        let n = self.motor_count();
        for (k, m) in self.motor[..n].iter_mut().enumerate() {
            let c = motors.get(k).copied().unwrap_or(0.0);
            let c = if c.is_nan() { 0.0 } else { c.clamp(0.0, 1.0) };
            *m += (c - *m) * lag;
        }

        let v = s.att.rotate_inv(s.vel_ned_mps - env.wind_ned_mps);
        let air = air_data(s, env);
        let va = air.airspeed_mps;
        let alpha = air.alpha_rad;
        let q_bar = 0.5 * env.air_density * va * va;
        let qs = q_bar * p.wing_area_m2;
        // Damping terms written as `q̄·S·l · C · ω·l / 2V` without the
        // division, so they stay finite at zero airspeed.
        let damp = 0.25 * env.air_density * va * p.wing_area_m2;

        let lift = qs * p.lift_coefficient(alpha);
        let drag = qs * p.drag_coefficient(alpha);
        let (sa, ca) = (libm::sinf(alpha), libm::cosf(alpha));
        let sin_beta = if va > 1e-3 { v.y / va } else { 0.0 };
        let mut force = V3::new(lift * sa - drag * ca, 0.0, -lift * ca - drag * sa);
        force.y += qs * p.cy_beta * sin_beta;
        force.x += self.thrust_n(v.x);

        let [d_roll, d_pitch, d_yaw] = p.airframe.deflection(servos);
        let w = s.omega_body_rps;
        let (b, c) = (p.span_m, p.chord_m);
        let torque = V3::new(
            qs * b * (p.cl_beta * sin_beta + p.roll_control * d_roll) + damp * b * b * p.cl_p * w.x,
            qs * c * (p.cm0 + p.cm_alpha * sa + p.pitch_control * d_pitch)
                + damp * c * c * p.cm_q * w.y,
            qs * b * (p.cn_beta * sin_beta + p.yaw_control * d_yaw) + damp * b * b * p.cn_r * w.z,
        );
        Wrench {
            force_body_n: force,
            torque_body_nm: torque,
        }
    }
}

#[cfg(test)]
mod tests;
