// SPDX-License-Identifier: BSD-3-Clause
//! Simulation vehicle models.
//!
//! A vehicle model turns actuator commands into the force and torque acting on the body
//! ([`sim_physics::Wrench`]). The physics ([`sim_physics::step`]) is unaware of the
//! vehicle type.
#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

use sim_physics::{BodyParams, BodyState, Environment, V3, Wrench};

pub mod battery;
pub mod plane;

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

/// Longest command delay the model holds, steps ([`QuadParams::motor_delay_s`]).
pub const MAX_DELAY_STEPS: usize = 16;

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
    /// Moment of inertia of one rotor (motor bell and propeller) about its
    /// axis, kg·m². Speeding a rotor up pushes the frame the other way
    /// (`J_r dΩ/dt`, the same sign as the rotor's drag torque); on a small
    /// quad this, not the drag torque, dominates fast yaw (Smeur et al.
    /// 2016, their `G2` term). 0: no reaction torque.
    pub rotor_inertia_kgm2: f32,
    /// Rotor speed at full command, rad/s (the normalised speed times this
    /// is the rotor speed).
    pub rotor_max_speed_rps: f32,
    /// Transport delay from the command to the motor (output frame, ESC
    /// processing), s; rounded to whole steps, at most
    /// [`MAX_DELAY_STEPS`] - 1.
    pub motor_delay_s: f32,
    /// Centre of gravity relative to the geometric centre of the motors,
    /// body frame (forward, right, down), m. The thrust of each motor acts
    /// at its position seen from the centre of gravity, so an offset turns
    /// collective thrust into a steady moment (a battery not centred, a
    /// deck on one side). Zero: balanced.
    pub cg_offset_m: V3,
    /// A yaw moment about body z in proportion to the total thrust, N·m per
    /// N (m), on top of the rotors' own: a tilted motor mount or a
    /// propeller of another pitch makes a yaw that grows with thrust. Acts
    /// on the ground too, where the floor's yaw friction holds it.
    pub yaw_torque_per_thrust_m: f32,
    /// Every rotor turns the other way from the frame table's direction
    /// (the table's yaw signs are the frame's default, as the core's):
    /// both the drag torque and the spin-up reaction change sign.
    pub spin_reversed: bool,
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
            // A 10-inch propeller (12..15 g) and its motor bell, at about
            // 1000 rad/s full speed: assumed, not measured. Every real
            // rotor has it; the core models it (ADR-0020 stage b).
            rotor_inertia_kgm2: 5.5e-5,
            rotor_max_speed_rps: 1000.0,
            motor_delay_s: 0.0,
            cg_offset_m: V3::ZERO,
            yaw_torque_per_thrust_m: 0.0,
            spin_reversed: false,
        }
    }

    /// The reference plus 2 ms of output delay (output frame, ESC), as a
    /// board has.
    #[must_use]
    pub const fn quad_x_2kg_realistic() -> Self {
        let mut p = Self::quad_x_2kg();
        p.motor_delay_s = 0.002;
        p
    }

    /// A 5-inch freestyle class quad X (as the GEPRC on the bench): 0.65 kg
    /// with a 4S battery, 225 mm motor to motor (arm 0.1125 m), 2306-class
    /// motors with 5-inch propellers. **Assumed from typical parts, not
    /// measured on the vehicle:**
    ///
    /// - Inertia (0.0016, 0.0018, 0.0030) kg·m²: four 33 g motor-propeller
    ///   pairs at the arm (yaw 1.7e-3, roll/pitch 0.8e-3), a 180 g battery
    ///   above the centre, frame and electronics; the range usually quoted
    ///   for 5-inch frames is 1.5..2.5e-3 (roll/pitch) and 2.5..4e-3 (yaw).
    /// - Thrust 10 N per motor at full command (about 1 kgf, thrust to
    ///   weight 6.3); hover near 40 % command.
    /// - Yaw moment per thrust 0.009 m: `C_Q / C_T · D` with a power to
    ///   thrust coefficient ratio of about 0.45 for a 5x4.3 propeller,
    ///   `0.45 / 2π · 0.127 m`.
    /// - Motor time constant 20 ms with the propeller; 2 ms output delay
    ///   (DShot frame, ESC processing).
    /// - Rotor inertia 6e-6 kg·m² (bell about 1.5e-6, propeller about
    ///   4.5e-6) at 3300 rad/s (about 31 500 rpm) full speed.
    #[must_use]
    pub const fn quad_5inch() -> Self {
        Self {
            frame: 0,
            mass_kg: 0.65,
            inertia_kgm2: V3::new(0.0016, 0.0018, 0.0030),
            arm_m: 0.1125,
            max_thrust_n: 10.0,
            motor_tau_s: 0.02,
            yaw_moment_per_thrust_m: 0.009,
            drag_ns_per_m: 0.035,
            thrust_scale: [1.0; MAX_MOTORS],
            rotor_inertia_kgm2: 6.0e-6,
            rotor_max_speed_rps: 3300.0,
            motor_delay_s: 0.002,
            cg_offset_m: V3::ZERO,
            yaw_torque_per_thrust_m: 0.0,
            spin_reversed: false,
        }
    }

    /// A nano class brushed quad X (ADR-0024 D3 and section 9): 30 g, 92 mm
    /// motor to motor (arm 0.046 m), coreless 7x16 motors with 45 mm
    /// propellers driven straight by PWM. **From published data for this
    /// class (ADR-0024 S5, S26, S27), not measured on a vehicle:**
    ///
    /// - Inertia (1.66e-5, 1.66e-5, 2.93e-5) kg·m² (a system
    ///   identification of a vehicle of this class, secondary source).
    /// - Thrust 0.15 N per motor at full duty (the thrust-stand table
    ///   reaches 57.9 g for the vehicle at 93.75 %): thrust to weight about
    ///   2, hover near 70 % command.
    /// - Yaw moment per thrust 0.006 m; motor time constant 30 ms; linear
    ///   drag 0.007 N/(m/s).
    /// - Rotor inertia 6e-8 kg·m² (propeller about 0.25 g, coreless rotor)
    ///   at 2600 rad/s full speed.
    /// - Output delay 2 ms: one 500 Hz step (no ESC, the PWM duty is
    ///   written at the end of the step).
    ///
    /// `core_vehicle::MultirotorParams::quad_x_nano` is the same vehicle.
    #[must_use]
    pub const fn quad_nano() -> Self {
        Self {
            frame: 0,
            mass_kg: 0.030,
            inertia_kgm2: V3::new(1.66e-5, 1.66e-5, 2.93e-5),
            arm_m: 0.046,
            max_thrust_n: 0.15,
            motor_tau_s: 0.03,
            yaw_moment_per_thrust_m: 0.006,
            drag_ns_per_m: 0.007,
            thrust_scale: [1.0; MAX_MOTORS],
            rotor_inertia_kgm2: 6.0e-8,
            rotor_max_speed_rps: 2600.0,
            motor_delay_s: 0.002,
            cg_offset_m: V3::ZERO,
            yaw_torque_per_thrust_m: 0.0,
            spin_reversed: false,
        }
    }

    /// The 5-inch quad on the bench with the propellers off: no thrust,
    /// no drag torque; the only yaw torque on the frame is the bare rotors'
    /// spin-up reaction (bell about 1.5e-6 kg·m², about 4300 rad/s unloaded
    /// at 4S and 2450 kV), and an unloaded motor follows its command
    /// faster (10 ms assumed). Run it with
    /// `Environment::ground_yaw_friction_nms` so the frame can turn on the
    /// table.
    #[must_use]
    pub const fn quad_5inch_props_off() -> Self {
        let mut p = Self::quad_5inch();
        p.max_thrust_n = 0.0;
        p.yaw_moment_per_thrust_m = 0.0;
        p.rotor_inertia_kgm2 = 1.5e-6;
        p.rotor_max_speed_rps = 4300.0;
        p.motor_tau_s = 0.01;
        p
    }
}

/// X-quad model.
#[derive(Clone, Debug)]
pub struct QuadX {
    /// Parameters.
    pub params: QuadParams,
    motor_speed: [f32; MAX_MOTORS],
    delay_line: [[f32; MAX_MOTORS]; MAX_DELAY_STEPS],
    delay_head: usize,
}

impl QuadX {
    /// A quad with stopped motors.
    #[must_use]
    pub const fn new(params: QuadParams) -> Self {
        Self {
            params,
            motor_speed: [0.0; MAX_MOTORS],
            delay_line: [[0.0; MAX_MOTORS]; MAX_DELAY_STEPS],
            delay_head: 0,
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
        // The commands on their way to the motors are the same speeds.
        let now = self.motor_speed;
        self.delay_line = [now; MAX_DELAY_STEPS];
    }

    /// `cmd` into the delay line; returns the command that reaches the
    /// motors now.
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "a small positive step count"
    )]
    fn delayed(&mut self, cmd: &[f32], dt: f32) -> [f32; MAX_MOTORS] {
        let mut c = [0.0; MAX_MOTORS];
        for (o, &v) in c.iter_mut().zip(cmd) {
            *o = v;
        }
        let d = self.params.motor_delay_s;
        let steps = if d > 0.0 && dt > 0.0 {
            ((d / dt + 0.5) as usize).min(MAX_DELAY_STEPS - 1)
        } else {
            0
        };
        self.delay_line[self.delay_head] = c;
        let out = self.delay_line[(self.delay_head + MAX_DELAY_STEPS - steps) % MAX_DELAY_STEPS];
        self.delay_head = (self.delay_head + 1) % MAX_DELAY_STEPS;
        out
    }

    /// Applies the commands and returns the force/torque acting on the body.
    ///
    /// `cmd[i]` is a normalised motor command in `[0, 1]`; out-of-range values are clipped,
    /// `NaN` counts as zero. The motor speed approaches the command with a first-order lag;
    /// thrust is proportional to the square of the speed. The commands reach
    /// the motors `motor_delay_s` late; a rotor that speeds up or slows down
    /// adds its reaction torque about body z (`rotor_inertia_kgm2`).
    pub fn update(&mut self, cmd: &[f32], s: &BodyState, env: &Environment, dt: f32) -> Wrench {
        let cmd = self.delayed(cmd, dt);
        let p = &self.params;
        let alpha = 1.0 - libm::expf(-dt / p.motor_tau_s);
        let g = frames::geometry(p.frame);
        let spin_up = if dt > 0.0 {
            p.rotor_inertia_kgm2 * p.rotor_max_speed_rps / dt
        } else {
            0.0
        };

        let mut force = V3::ZERO;
        let mut torque = V3::ZERO;
        let spin = if p.spin_reversed { -1.0 } else { 1.0 };
        for (i, &(fx, fy, yaw)) in g.iter().enumerate() {
            let yaw = yaw * spin;
            let ci = cmd[i];
            let c = if ci.is_nan() { 0.0 } else { ci.clamp(0.0, 1.0) };
            let d_speed = (c - self.motor_speed[i]) * alpha;
            self.motor_speed[i] += d_speed;
            torque.z += yaw * spin_up * d_speed;
            let thrust =
                p.thrust_scale[i] * p.max_thrust_n * self.motor_speed[i] * self.motor_speed[i];
            let pos = V3::new(fx * p.arm_m, fy * p.arm_m, 0.0) - p.cg_offset_m;
            let f = V3::new(0.0, 0.0, -thrust);
            force += f;
            torque += pos.cross(f);
            torque.z += yaw * p.yaw_moment_per_thrust_m * thrust;
        }

        torque.z -= p.yaw_torque_per_thrust_m * force.z;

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
    fn spinning_up_the_ccw_rotors_without_propellers_yaws_right_only_while_they_speed_up() {
        let env = Environment::default();
        let mut q = QuadX::new(QuadParams::quad_5inch_props_off());
        q.set_motor_speeds(&[0.2; 4]);
        let s = BodyState::at_altitude(0.0);
        // Motors 1 and 2 spin counter-clockwise (yaw sign +1). The step
        // reaches the motors after the 2 ms output delay.
        let mut w = Wrench::default();
        for _ in 0..3 {
            w = q.update(&[0.4, 0.4, 0.2, 0.2], &s, &env, DT);
        }
        // J_r * Omega_max * d(speed)/dt per rotor, two rotors.
        let a = 1.0 - libm::expf(-DT / 0.01);
        let expect = 2.0 * 1.5e-6 * 4300.0 * 0.2 * a / DT;
        assert!(
            (w.torque_body_nm.z - expect).abs() < 0.01 * expect,
            "{:?} vs {expect}",
            w.torque_body_nm
        );
        assert_eq!(w.force_body_n.z, 0.0, "no propellers, no thrust");
        // Once the speeds settle, no torque is left.
        for _ in 0..200 {
            w = q.update(&[0.4, 0.4, 0.2, 0.2], &s, &env, DT);
        }
        assert!(w.torque_body_nm.z.abs() < 1e-6, "{:?}", w.torque_body_nm);
    }

    #[test]
    fn a_command_reaches_the_motors_after_the_output_delay() {
        let env = Environment::default();
        let mut q = QuadX::new(QuadParams::quad_5inch());
        let s = BodyState::at_altitude(10.0);
        let _ = q.update(&[1.0; 4], &s, &env, DT);
        assert_eq!(q.motor_speeds()[0], 0.0, "1 ms after the command");
        let _ = q.update(&[1.0; 4], &s, &env, DT);
        assert_eq!(q.motor_speeds()[0], 0.0, "2 ms");
        let _ = q.update(&[1.0; 4], &s, &env, DT);
        assert!(q.motor_speeds()[0] > 0.0, "3 ms: the first command arrived");
    }

    #[test]
    fn the_five_inch_quad_hovers_near_forty_percent() {
        let q = QuadX::new(QuadParams::quad_5inch());
        let h = q.hover_command(&Environment::default());
        assert!((0.35..0.45).contains(&h), "{h}");
    }

    #[test]
    fn a_centre_of_gravity_ahead_of_the_motors_pitches_the_nose_down_and_a_yaw_bias_follows_thrust()
    {
        let (mut q, mut s, env, h) = hover_setup(50.0);
        q.params.cg_offset_m = V3::new(0.01, 0.0, 0.0);
        run_for(&mut q, &mut s, &env, [h; 4], 50);
        assert!(s.omega_body_rps.y < 0.0, "{:?}", s.omega_body_rps);
        assert!(s.omega_body_rps.x.abs() < 1e-4);
        let (mut q, mut s, env, h) = hover_setup(50.0);
        q.params.yaw_torque_per_thrust_m = 1e-3;
        run_for(&mut q, &mut s, &env, [h; 4], 50);
        assert!(s.omega_body_rps.z > 0.0, "{:?}", s.omega_body_rps);
    }

    #[test]
    fn reversed_rotors_yaw_the_other_way() {
        let (mut q, mut s, env, h) = hover_setup(50.0);
        q.params.spin_reversed = true;
        let mut c = [h; 4];
        c[0] += 0.02;
        c[1] += 0.02;
        run_for(&mut q, &mut s, &env, c, 100);
        assert!(s.omega_body_rps.z < 0.0, "{:?}", s.omega_body_rps);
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
