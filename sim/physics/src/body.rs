// SPDX-License-Identifier: BSD-3-Clause
//! Six-degree-of-freedom rigid body and environment.

use crate::math::{Quat, V3};

/// Mass and inertia.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BodyParams {
    /// Mass, kg.
    pub mass_kg: f32,
    /// Principal moments of inertia (diagonal inertia tensor), kg·m².
    pub inertia_kgm2: V3,
}

/// The body's true (ground truth) state.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct BodyState {
    /// Konum, NED, m.
    pub pos_ned_m: V3,
    /// Velocity, NED, m/s.
    pub vel_ned_mps: V3,
    /// Body-to-world transform.
    pub att: Quat,
    /// Angular velocity, body, rad/s.
    pub omega_body_rps: V3,
    /// Acceleration applied in the last step, NED, m/s². The IMU model derives the specific force
    /// from it.
    pub accel_ned_mps2: V3,
    /// Yerde mi.
    pub on_ground: bool,
    /// Velocity zeroed at contact but not yet reflected in the accelerometer, NED, m/s.
    ///
    /// An inelastic contact zeroes the velocity in a single step; a real IMU instead measures this
    /// impact (the few ms of damping of the landing gear). This field
    /// spreads the impact over the acceleration of the following steps, limited by
    /// [`MAX_CONTACT_DECEL_MPS2`]; otherwise the estimator would learn of the touchdown only
    /// through GNSS/baro, within seconds.
    pub contact_impulse_ned_mps: V3,
}

/// Largest acceleration at which the contact impact is reflected in the accelerometer, m/s² (~15 g;
/// within the typical MEMS ±16 g range, below the plausibility threshold).
pub const MAX_CONTACT_DECEL_MPS2: f32 = 150.0;

impl BodyState {
    /// Start at the given height (m), stationary and level.
    #[must_use]
    pub fn at_altitude(alt_m: f32) -> Self {
        Self {
            pos_ned_m: V3::new(0.0, 0.0, -alt_m),
            on_ground: alt_m <= 0.0,
            ..Self::default()
        }
    }

    /// Height above the ground, m.
    #[must_use]
    pub fn altitude_m(&self) -> f32 {
        -self.pos_ned_m.z
    }

    /// Specific force measured in the body (the true accelerometer value), m/s².
    ///
    /// Zero in free fall, `(0, 0, -g)` when stationary on the ground.
    #[must_use]
    pub fn specific_force_body(&self, env: &Environment) -> V3 {
        self.att.rotate_inv(self.accel_ned_mps2 - env.gravity_ned())
    }
}

/// Ortam.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Environment {
    /// Gravitational acceleration, m/s².
    pub gravity_mps2: f32,
    /// Constant wind, NED, m/s.
    pub wind_ned_mps: V3,
    /// Air density, kg/m³.
    pub air_density: f32,
    /// NED z coordinate of the ground surface.
    pub ground_z_m: f32,
    /// Yaw on the ground. `None` (default): a body on the ground does not
    /// turn at all. `Some(c)`: it turns about body z under the yaw torque
    /// against a viscous friction `c`, N·m·s (a frame standing on a table
    /// on the bench, props off: the rotors' spin-up reaction turns it).
    pub ground_yaw_friction_nms: Option<f32>,
}

impl Default for Environment {
    fn default() -> Self {
        Self {
            gravity_mps2: 9.806_65,
            wind_ned_mps: V3::ZERO,
            air_density: 1.225,
            ground_z_m: 0.0,
            ground_yaw_friction_nms: None,
        }
    }
}

impl Environment {
    /// Gravity vector, NED.
    #[must_use]
    pub fn gravity_ned(&self) -> V3 {
        V3::new(0.0, 0.0, self.gravity_mps2)
    }
}

/// Total force and torque acting on the body (excluding gravity), body frame.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Wrench {
    /// Kuvvet, N.
    pub force_body_n: V3,
    /// Moment, N·m.
    pub torque_body_nm: V3,
}

/// Side information of a step.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct StepInfo {
    /// Whether it touched the ground in this step (air-to-ground transition).
    pub touched_down: bool,
    /// Vertical speed at contact, m/s (down positive). For crash analysis and landing
    /// tests.
    pub impact_speed_mps: f32,
}

/// Advances the body by `dt` (semi-implicit Euler).
///
/// Ground contact is simple and inelastic: when the body touches the ground the vertical velocity
/// is zeroed; on the ground, if the net force points down the ground carries it (acceleration, velocity and
/// angular velocity are zero), and if it points up the body lifts off. This model produces the landing/take-off logic and
/// the IMU's reading on the ground correctly; bouncing, tipping over and friction
/// dynamics are outside the scope of this phase.
pub fn step(s: &mut BodyState, p: &BodyParams, env: &Environment, w: &Wrench, dt: f32) -> StepInfo {
    let mut info = StepInfo::default();

    // Translation.
    let mut accel = (s.att.rotate(w.force_body_n) / p.mass_kg) + env.gravity_ned();

    // Rotation: I·ω̇ = τ − ω × (I·ω)  (diagonal inertia).
    let i = p.inertia_kgm2;
    let iw = s.omega_body_rps.hadamard(i);
    let net = w.torque_body_nm - s.omega_body_rps.cross(iw);
    let mut omega_dot = V3::new(net.x / i.x, net.y / i.y, net.z / i.z);

    // A body pushed down while on the ground stays in place (it may turn
    // in yaw only, against the table's friction, see `Environment`).
    let ground_yaw = |s: &BodyState, tau_z: f32| match env.ground_yaw_friction_nms {
        Some(c) if i.z > 0.0 => (tau_z - c * s.omega_body_rps.z) / i.z,
        _ => 0.0,
    };
    if s.on_ground && accel.z >= 0.0 {
        let wz = env
            .ground_yaw_friction_nms
            .map_or(0.0, |_| s.omega_body_rps.z);
        accel = V3::ZERO;
        omega_dot = V3::new(0.0, 0.0, ground_yaw(s, w.torque_body_nm.z));
        s.vel_ned_mps = V3::ZERO;
        s.omega_body_rps = V3::new(0.0, 0.0, wz);
    }

    s.vel_ned_mps += accel * dt;
    s.pos_ned_m += s.vel_ned_mps * dt;
    s.omega_body_rps += omega_dot * dt;
    s.att = s.att.integrate(s.omega_body_rps, dt);
    s.accel_ned_mps2 = accel;

    // Penetrating the ground: contact.
    if s.pos_ned_m.z >= env.ground_z_m {
        if !s.on_ground {
            info.touched_down = true;
            info.impact_speed_mps = s.vel_ned_mps.z.max(0.0);
        }
        s.pos_ned_m.z = env.ground_z_m;
        if !s.on_ground {
            s.contact_impulse_ned_mps = s.vel_ned_mps;
        }
        s.vel_ned_mps = V3::ZERO;
        let wz = if s.on_ground {
            env.ground_yaw_friction_nms
                .map_or(0.0, |_| s.omega_body_rps.z)
        } else {
            0.0
        };
        s.omega_body_rps = V3::new(0.0, 0.0, wz);
        s.accel_ned_mps2 = V3::ZERO;
        s.on_ground = true;
        // The impact is spread over the acceleration the IMU sees, as a limited deceleration.
        let imp = s.contact_impulse_ned_mps;
        let n = imp.norm();
        if n > 0.0 && dt > 0.0 {
            let dv = n.min(MAX_CONTACT_DECEL_MPS2 * dt);
            s.accel_ned_mps2 = imp * (-dv / (n * dt));
            s.contact_impulse_ned_mps = if dv >= n {
                V3::ZERO
            } else {
                imp * (1.0 - dv / n)
            };
        }
    } else {
        s.on_ground = false;
        s.contact_impulse_ned_mps = V3::ZERO;
    }
    info
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1e-3;

    fn boxy() -> BodyParams {
        BodyParams {
            mass_kg: 2.0,
            inertia_kgm2: V3::new(0.02, 0.02, 0.04),
        }
    }

    #[test]
    fn free_fall_matches_the_analytic_result() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(100.0);
        for _ in 0..1000 {
            step(&mut s, &boxy(), &env, &Wrench::default(), DT);
        }
        // After 1 s: distance fallen ½gt² ≈ 4.903 m, speed g·t.
        assert!(
            (s.altitude_m() - (100.0 - 4.903)).abs() < 0.01,
            "{}",
            s.altitude_m()
        );
        assert!((s.vel_ned_mps.z - 9.807).abs() < 1e-3);
        // The accelerometer reads zero in free fall.
        assert!(s.specific_force_body(&env).norm() < 1e-4);
    }

    #[test]
    fn ground_impact_speed_and_time() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(10.0);
        let mut contact = None;
        for k in 0..3000 {
            let info = step(&mut s, &boxy(), &env, &Wrench::default(), DT);
            if info.touched_down {
                contact = Some((k as f32 * DT, info.impact_speed_mps));
                break;
            }
        }
        let (t, v) = contact.expect("did not land");
        // √(2h/g) = 1.428 s, √(2gh) = 14.0 m/s.
        assert!((t - 1.428).abs() < 0.01, "t={t}");
        assert!((v - 14.0).abs() < 0.05, "v={v}");
        assert_eq!(s.altitude_m(), 0.0);
    }

    #[test]
    fn a_body_on_the_ground_does_not_sink_and_the_accelerometer_reads_g() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(0.0);
        for _ in 0..500 {
            step(&mut s, &boxy(), &env, &Wrench::default(), DT);
        }
        assert_eq!(s.altitude_m(), 0.0);
        assert!(s.on_ground);
        let f = s.specific_force_body(&env);
        assert!((f.z + 9.806_65).abs() < 1e-4 && f.x.abs() < 1e-6, "{f:?}");
    }

    #[test]
    fn impact_is_reflected_in_the_accelerometer_with_a_limit() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(1.0);
        let mut impact = 0.0;
        let mut dv = 0.0;
        let mut max_decel: f32 = 0.0;
        for _ in 0..2000 {
            let info = step(&mut s, &boxy(), &env, &Wrench::default(), DT);
            if info.touched_down {
                impact = info.impact_speed_mps;
            }
            if s.on_ground {
                let a = s.accel_ned_mps2.norm();
                max_decel = max_decel.max(a);
                dv += a * DT;
            }
        }
        assert!(impact > 4.0, "{impact}");
        // All of the lost velocity was reflected in the IMU, the limit was not exceeded.
        assert!((dv - impact).abs() < 1e-3, "dv {dv} impact {impact}");
        assert!(max_decel <= MAX_CONTACT_DECEL_MPS2 + 1e-3);
        // When the impact ends, the stationary reading on the ground returns.
        assert!((s.specific_force_body(&env).z + 9.806_65).abs() < 1e-4);
    }

    #[test]
    fn takes_off_with_sufficient_thrust() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(0.0);
        let thrust = Wrench {
            force_body_n: V3::new(0.0, 0.0, -2.0 * 9.806_65 * 1.5),
            ..Wrench::default()
        };
        for _ in 0..500 {
            step(&mut s, &boxy(), &env, &thrust, DT);
        }
        assert!(!s.on_ground);
        // Net acceleration 0.5 g upward, 0.5 s: ½·4.9·0.25 ≈ 0.61 m.
        assert!((s.altitude_m() - 0.613).abs() < 0.01, "{}", s.altitude_m());
    }

    #[test]
    fn on_a_table_with_friction_a_yaw_torque_turns_the_body_and_nothing_else() {
        let env = Environment {
            ground_yaw_friction_nms: Some(0.1),
            ..Environment::default()
        };
        let mut s = BodyState::at_altitude(0.0);
        let w = Wrench {
            torque_body_nm: V3::new(0.05, 0.05, 0.01),
            ..Wrench::default()
        };
        for _ in 0..3000 {
            step(&mut s, &boxy(), &env, &w, DT);
        }
        // Steady state tau / c = 0.1 rad/s; no roll, pitch or height.
        assert!(
            (s.omega_body_rps.z - 0.1).abs() < 1e-3,
            "{:?}",
            s.omega_body_rps
        );
        assert!(s.omega_body_rps.x == 0.0 && s.omega_body_rps.y == 0.0);
        assert_eq!(s.altitude_m(), 0.0);
        // The default ground does not turn.
        let mut s = BodyState::at_altitude(0.0);
        for _ in 0..100 {
            step(&mut s, &boxy(), &Environment::default(), &w, DT);
        }
        assert_eq!(s.omega_body_rps, V3::ZERO);
    }

    #[test]
    fn constant_torque_produces_angular_acceleration() {
        let env = Environment::default();
        let mut s = BodyState::at_altitude(1000.0);
        let w = Wrench {
            torque_body_nm: V3::new(0.02, 0.0, 0.0),
            ..Wrench::default()
        };
        for _ in 0..100 {
            step(&mut s, &boxy(), &env, &w, DT);
        }
        // τ/I = 1 rad/s², 0.1 s -> 0.1 rad/s.
        assert!(
            (s.omega_body_rps.x - 0.1).abs() < 1e-4,
            "{:?}",
            s.omega_body_rps
        );
    }
}
