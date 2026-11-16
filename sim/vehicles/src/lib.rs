// SPDX-License-Identifier: Apache-2.0
//! Simulation vehicle models.
//!
//! A vehicle model turns actuator commands into the force and torque acting on the body
//! ([`sim_physics::Wrench`]). The physics ([`sim_physics::step`]) is unaware of the
//! vehicle type.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use sim_physics::{BodyParams, BodyState, Environment, V3, Wrench};

/// Multirotor frame geometries, `(forward, right, yaw sign)` per motor on a
/// unit arm; the codes are the core's `Frame` / `FRAME_TYPE` values. The
/// tables must equal the core's (`core_vehicle::Frame::geometry`); a test in
/// `sim-runner` compares them.
pub mod frames {
    const H: f32 = core::f32::consts::FRAC_1_SQRT_2;
    const C30: f32 = 0.866_025_4;
    const C22: f32 = 0.923_879_5;
    const S22: f32 = 0.382_683_43;

    /// Quad X (code 0).
    pub const QUAD_X: [(f32, f32, f32); 4] =
        [(H, H, 1.0), (-H, -H, 1.0), (H, -H, -1.0), (-H, H, -1.0)];
    /// Quad + (code 1).
    pub const QUAD_PLUS: [(f32, f32, f32); 4] = [
        (-1.0, 0.0, -1.0),
        (0.0, 1.0, 1.0),
        (0.0, -1.0, 1.0),
        (1.0, 0.0, -1.0),
    ];
    /// Hexa X (code 2).
    pub const HEX_X: [(f32, f32, f32); 6] = [
        (-C30, 0.5, 1.0),
        (C30, 0.5, 1.0),
        (-C30, -0.5, -1.0),
        (C30, -0.5, -1.0),
        (0.0, 1.0, -1.0),
        (0.0, -1.0, 1.0),
    ];
    /// Hexa + (code 3).
    pub const HEX_PLUS: [(f32, f32, f32); 6] = [
        (-0.5, C30, 1.0),
        (0.5, C30, -1.0),
        (-0.5, -C30, 1.0),
        (0.5, -C30, -1.0),
        (1.0, 0.0, 1.0),
        (-1.0, 0.0, -1.0),
    ];
    /// Octo X (code 4).
    pub const OCTO_X: [(f32, f32, f32); 8] = [
        (S22, -C22, 1.0),
        (C22, S22, 1.0),
        (-S22, C22, 1.0),
        (-C22, -S22, 1.0),
        (C22, -S22, -1.0),
        (S22, C22, -1.0),
        (-C22, S22, -1.0),
        (-S22, -C22, -1.0),
    ];
    /// Octo + (code 5).
    pub const OCTO_PLUS: [(f32, f32, f32); 8] = [
        (H, -H, 1.0),
        (H, H, 1.0),
        (-H, H, 1.0),
        (-H, -H, 1.0),
        (1.0, 0.0, -1.0),
        (0.0, 1.0, -1.0),
        (-1.0, 0.0, -1.0),
        (0.0, -1.0, -1.0),
    ];

    /// The table of a frame code (quad X for an unknown code).
    #[must_use]
    pub const fn geometry(code: u8) -> &'static [(f32, f32, f32)] {
        match code {
            1 => &QUAD_PLUS,
            2 => &HEX_X,
            3 => &HEX_PLUS,
            4 => &OCTO_X,
            5 => &OCTO_PLUS,
            _ => &QUAD_X,
        }
    }
}

/// Most motors a frame has.
pub const MAX_MOTORS: usize = 8;

/// Quad parameters.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct QuadParams {
    /// Frame code (see [`frames`]); 0 quad X.
    pub frame: u8,
    /// Mass, kg.
    pub mass_kg: f32,
    /// Principal moments of inertia, kg·m².
    pub inertia_kgm2: V3,
    /// Distance from the centre to a motor, m.
    pub arm_m: f32,
    /// Thrust of a single motor at full throttle, N.
    pub max_thrust_n: f32,
    /// First-order time constant of the motor speed, s.
    pub motor_tau_s: f32,
    /// Yaw moment / thrust ratio, m.
    pub yaw_moment_per_thrust_m: f32,
    /// Linear drag proportional to the air-relative velocity, N/(m/s).
    pub drag_ns_per_m: f32,
    /// Per-motor thrust multiplier (1.0 nominal). For testing model errors such as a damaged
    /// propeller or an efficiency difference between motors;
    /// the core does not know about it.
    pub thrust_scale: [f32; MAX_MOTORS],
}

impl QuadParams {
    /// 2 kg class X-quad (thrust/weight ≈ 2.4). The `quad_x_2kg` in scenarios.
    #[must_use]
    pub const fn quad_x_2kg() -> Self {
        Self {
            frame: 0,
            mass_kg: 2.0,
            inertia_kgm2: V3::new(0.02, 0.02, 0.04),
            arm_m: 0.25,
            max_thrust_n: 12.0,
            motor_tau_s: 0.03,
            yaw_moment_per_thrust_m: 0.016,
            drag_ns_per_m: 0.1,
            thrust_scale: [1.0; MAX_MOTORS],
        }
    }
}

/// X-quad model.
#[derive(Clone, Debug)]
pub struct QuadX {
    /// Parameters.
    pub params: QuadParams,
    motor_speed: [f32; MAX_MOTORS],
}

impl QuadX {
    /// A quad with stopped motors.
    #[must_use]
    pub const fn new(params: QuadParams) -> Self {
        Self {
            params,
            motor_speed: [0.0; MAX_MOTORS],
        }
    }

    /// Mass/inertia for the physics.
    #[must_use]
    pub const fn body_params(&self) -> BodyParams {
        BodyParams {
            mass_kg: self.params.mass_kg,
            inertia_kgm2: self.params.inertia_kgm2,
        }
    }

    /// The normalised command needed to hover.
    #[must_use]
    pub fn hover_command(&self, env: &Environment) -> f32 {
        #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
        let n = frames::geometry(self.params.frame).len() as f32;
        libm::sqrtf(self.params.mass_kg * env.gravity_mps2 / (n * self.params.max_thrust_n))
    }

    /// Normalised motor speeds (`[0, 1]`).
    #[must_use]
    pub const fn motor_speeds(&self) -> [f32; MAX_MOTORS] {
        self.motor_speed
    }

    /// Sets the motor speeds directly (e.g. to start from hover in a test).
    pub fn set_motor_speeds(&mut self, speeds: &[f32]) {
        for (s, &v) in self.motor_speed.iter_mut().zip(speeds) {
            *s = if v.is_nan() { 0.0 } else { v.clamp(0.0, 1.0) };
        }
    }

    /// Applies the commands and returns the force/torque acting on the body.
    ///
    /// `cmd[i]` is a normalised motor command in `[0, 1]`; out-of-range values are clipped,
    /// `NaN` counts as zero. The motor speed approaches the command with a first-order lag;
    /// thrust is proportional to the square of the speed.
    pub fn update(&mut self, cmd: &[f32], s: &BodyState, env: &Environment, dt: f32) -> Wrench {
        let p = &self.params;
        let alpha = 1.0 - libm::expf(-dt / p.motor_tau_s);
        let g = frames::geometry(p.frame);

        let mut force = V3::ZERO;
        let mut torque = V3::ZERO;
        for (i, &(fx, fy, yaw)) in g.iter().enumerate() {
            let ci = cmd.get(i).copied().unwrap_or(0.0);
            let c = if ci.is_nan() { 0.0 } else { ci.clamp(0.0, 1.0) };
            self.motor_speed[i] += (c - self.motor_speed[i]) * alpha;
            let thrust =
                p.thrust_scale[i] * p.max_thrust_n * self.motor_speed[i] * self.motor_speed[i];
            let pos = V3::new(fx * p.arm_m, fy * p.arm_m, 0.0);
            let f = V3::new(0.0, 0.0, -thrust);
            force += f;
            torque += pos.cross(f);
            torque.z += yaw * p.yaw_moment_per_thrust_m * thrust;
        }

        // Drag against the air-relative velocity.
        let v_air_body = s.att.rotate_inv(s.vel_ned_mps - env.wind_ned_mps);
        force += v_air_body * -p.drag_ns_per_m;

        Wrench {
            force_body_n: force,
            torque_body_nm: torque,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_physics::step;

    const DT: f32 = 1e-3;

    fn hover_setup(alt: f32) -> (QuadX, BodyState, Environment, f32) {
        let env = Environment::default();
        let mut q = QuadX::new(QuadParams::quad_x_2kg());
        let h = q.hover_command(&env);
        q.set_motor_speeds(&[h; 4]);
        (q, BodyState::at_altitude(alt), env, h)
    }

    fn run_for(q: &mut QuadX, s: &mut BodyState, env: &Environment, cmd: [f32; 4], steps: usize) {
        let bp = q.body_params();
        for _ in 0..steps {
            let w = q.update(&cmd, s, env, DT);
            step(s, &bp, env, &w, DT);
        }
    }

    #[test]
    fn hover_command_holds_altitude() {
        let (mut q, mut s, env, h) = hover_setup(10.0);
        run_for(&mut q, &mut s, &env, [h; 4], 5_000);
        assert!(
            (s.altitude_m() - 10.0).abs() < 0.05,
            "altitude {}",
            s.altitude_m()
        );
        assert!(
            s.omega_body_rps.norm() < 1e-4,
            "no rotation expected with a symmetric command"
        );
    }

    #[test]
    fn motor_responds_with_a_first_order_lag() {
        let env = Environment::default();
        let mut q = QuadX::new(QuadParams::quad_x_2kg());
        let s = BodyState::at_altitude(0.0);
        // One time constant = 30 steps. `(0.03 / DT) as usize` is not written: in f32 it
        // comes out as 29.999… and is truncated to 29.
        for _ in 0..30 {
            let _ = q.update(&[1.0; 4], &s, &env, DT);
        }
        let v = q.motor_speeds()[0];
        assert!((v - 0.632).abs() < 0.01, "speed at τ {v}");
    }

    #[test]
    fn raising_the_left_motors_rolls_right() {
        let (mut q, mut s, env, h) = hover_setup(50.0);
        let mut c = [h; 4];
        c[1] += 0.02; // rear left
        c[2] += 0.02; // front left
        run_for(&mut q, &mut s, &env, c, 100);
        assert!(s.omega_body_rps.x > 0.0, "roll rate {:?}", s.omega_body_rps);
    }

    #[test]
    fn raising_the_front_motors_pitches_the_nose_up() {
        let (mut q, mut s, env, h) = hover_setup(50.0);
        let mut c = [h; 4];
        c[0] += 0.02; // front right
        c[2] += 0.02; // front left
        run_for(&mut q, &mut s, &env, c, 100);
        assert!(
            s.omega_body_rps.y > 0.0,
            "pitch rate {:?}",
            s.omega_body_rps
        );
    }

    #[test]
    fn raising_the_ccw_motors_yaws_right() {
        let (mut q, mut s, env, h) = hover_setup(50.0);
        let mut c = [h; 4];
        c[0] += 0.02;
        c[1] += 0.02;
        run_for(&mut q, &mut s, &env, c, 100);
        assert!(s.omega_body_rps.z > 0.0, "yaw rate {:?}", s.omega_body_rps);
        assert!(s.omega_body_rps.x.abs() < 1e-3 && s.omega_body_rps.y.abs() < 1e-3);
    }

    #[test]
    fn an_invalid_command_stops_the_motor() {
        let env = Environment::default();
        let mut q = QuadX::new(QuadParams::quad_x_2kg());
        q.set_motor_speeds(&[0.5; 4]);
        let s = BodyState::at_altitude(10.0);
        for _ in 0..1000 {
            let _ = q.update(&[f32::NAN, -3.0, 0.0, 0.0], &s, &env, DT);
        }
        assert!(q.motor_speeds().iter().all(|v| *v < 1e-6));
    }

    #[test]
    fn drag_opposes_the_air_relative_velocity() {
        let env = Environment {
            wind_ned_mps: V3::new(0.0, 5.0, 0.0),
            ..Environment::default()
        };
        let mut q = QuadX::new(QuadParams::quad_x_2kg());
        let s = BodyState::at_altitude(10.0);
        // The vehicle is still and the wind blows east: the vehicle must be pushed east (+y).
        let w = q.update(&[0.0; 4], &s, &env, DT);
        assert!(w.force_body_n.y > 0.0, "{:?}", w.force_body_n);
    }
}
