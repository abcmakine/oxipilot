// SPDX-License-Identifier: GPL-3.0-or-later
//! Vehicle plugins: the **only** place where vehicle-type-specific knowledge lives (plan
//! §5.6).
//!
//! Estimation and control are unaware of the vehicle; only this crate knows the vehicle
//! type: geometry, actuator effectiveness, motor curve and safe state.
//! Dispatch is by enum (in the spirit of ADR-0007): [`Vehicle`] is a variant of every
//! vehicle type compiled in; there is no vtable and no allocation.
//!
//! # Frame and signs
//!
//! The body is FRD (x forward, y right, z down). Positive roll is right wing down, positive
//! pitch is nose up, positive yaw is clockwise seen from above.
#![no_std]
#![forbid(unsafe_code)]
#![forbid(clippy::mem_forget)]
#![deny(missing_docs)]

use core_types::{ActuatorSet, DofSpec, Vec3};

/// Motors a frame can have.
pub const MAX_FRAME_MOTORS: usize = 8;

/// Rows of the effectiveness matrix: torque about body x, y, z (N·m),
/// then force along body x, y, z (N). The order is [`Axis`].
pub const CTRL_AXES: usize = 6;

/// Columns of the effectiveness matrix: the actuators allocation can
/// drive. Today the motors of the largest frame. Servos and larger frames
/// raise it towards `core_types::limits::MAX_ACTUATORS` (12 motors and 8
/// servos); each column costs 24 bytes in the matrix and 24 in its
/// inverse, both held in the autopilot.
pub const MAX_ALLOC_ACTUATORS: usize = MAX_FRAME_MOTORS;

/// One row of the effectiveness matrix (a control axis), body FRD.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Axis {
    /// Torque about body x (roll), N·m.
    Roll = 0,
    /// Torque about body y (pitch), N·m.
    Pitch = 1,
    /// Torque about body z (yaw), N·m.
    Yaw = 2,
    /// Force along body x (forward), N.
    ForceX = 3,
    /// Force along body y (right), N.
    ForceY = 4,
    /// Force along body z (down), N. A multirotor's thrust is negative here.
    ForceZ = 5,
}

impl Axis {
    /// Every axis in row order.
    pub const ALL: [Self; CTRL_AXES] = [
        Self::Roll,
        Self::Pitch,
        Self::Yaw,
        Self::ForceX,
        Self::ForceY,
        Self::ForceZ,
    ];

    /// The axis as a bit of an axis mask.
    #[must_use]
    pub const fn bit(self) -> u8 {
        1 << self as u8
    }

    /// The row index.
    #[must_use]
    pub const fn row(self) -> usize {
        self as usize
    }
}

/// Effectiveness matrix B: column `j` is what one unit of actuator `j`
/// does to each axis. For a motor the unit is one newton of thrust, so B
/// is in metres (torque per newton) and in N/N (force per newton). The
/// allocation inverts it once at boot (`core_allocation::Mixer`).
///
/// It holds geometry only. The motors' real thrust (the learned thrust
/// gain) changes the actuator limits, not B, so B never has to be
/// inverted in flight.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Effectiveness {
    /// `b[axis][actuator]`; columns from `actuators` on are zero.
    pub b: [[f32; MAX_ALLOC_ACTUATORS]; CTRL_AXES],
    /// Actuators in use (columns filled).
    pub actuators: usize,
    /// Axes the vehicle must control ([`Axis::bit`] mask): a matrix that
    /// cannot produce one of them gives no mixer, and the vehicle does
    /// not arm.
    pub required: u8,
}

impl Effectiveness {
    /// The axis vector `B t` that actuator values `t` produce (missing
    /// entries count as zero).
    #[must_use]
    pub fn apply(&self, t: &[f32]) -> [f32; CTRL_AXES] {
        let mut out = [0.0; CTRL_AXES];
        for (row, o) in self.b.iter().zip(&mut out) {
            *o = row
                .iter()
                .zip(t)
                .take(self.actuators)
                .map(|(b, t)| b * t)
                .sum();
        }
        out
    }
}

/// Multirotor frame geometry (ADR-0016). One firmware flies every frame;
/// `FRAME_TYPE` picks it at boot. The numbers are stable (parameter values,
/// log wire).
///
/// Positions are unit vectors in the body frame, `(forward, right)`, scaled
/// by the arm length; the yaw sign is the reaction torque of the motor's
/// spin (+1: the propeller turns counter-clockwise seen from above and
/// pushes the body clockwise). Quad X keeps the core's original order;
/// every other frame lists its motors in Betaflight's order, so a board
/// wired for Betaflight works with the default output assignment.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Frame {
    /// Quad X: front right, rear left, front left, rear right.
    QuadX = 0,
    /// Quad +: rear, right, left, front.
    QuadPlus = 1,
    /// Hexa X: rear right, front right, rear left, front left, right, left.
    HexX = 2,
    /// Hexa +: rear right, front right, rear left, front left, front, rear.
    HexPlus = 3,
    /// Octo X (flat): mid-front left, front right, mid-rear right, rear left,
    /// front left, mid-front right, rear right, mid-rear left.
    OctoX = 4,
    /// Octo + (flat): front left, front right, rear right, rear left, front,
    /// right, rear, left.
    OctoPlus = 5,
}

const H: f32 = core::f32::consts::FRAC_1_SQRT_2;
const C30: f32 = 0.866_025_4;
const C22: f32 = 0.923_879_5;
const S22: f32 = 0.382_683_43;

const QUAD_X: [(f32, f32, f32); 4] = [(H, H, 1.0), (-H, -H, 1.0), (H, -H, -1.0), (-H, H, -1.0)];
const QUAD_PLUS: [(f32, f32, f32); 4] = [
    (-1.0, 0.0, -1.0),
    (0.0, 1.0, 1.0),
    (0.0, -1.0, 1.0),
    (1.0, 0.0, -1.0),
];
const HEX_X: [(f32, f32, f32); 6] = [
    (-C30, 0.5, 1.0),
    (C30, 0.5, 1.0),
    (-C30, -0.5, -1.0),
    (C30, -0.5, -1.0),
    (0.0, 1.0, -1.0),
    (0.0, -1.0, 1.0),
];
const HEX_PLUS: [(f32, f32, f32); 6] = [
    (-0.5, C30, 1.0),
    (0.5, C30, -1.0),
    (-0.5, -C30, 1.0),
    (0.5, -C30, -1.0),
    (1.0, 0.0, 1.0),
    (-1.0, 0.0, -1.0),
];
const OCTO_X: [(f32, f32, f32); 8] = [
    (S22, -C22, 1.0),
    (C22, S22, 1.0),
    (-S22, C22, 1.0),
    (-C22, -S22, 1.0),
    (C22, -S22, -1.0),
    (S22, C22, -1.0),
    (-C22, S22, -1.0),
    (-S22, -C22, -1.0),
];
const OCTO_PLUS: [(f32, f32, f32); 8] = [
    (H, -H, 1.0),
    (H, H, 1.0),
    (-H, H, 1.0),
    (-H, -H, 1.0),
    (1.0, 0.0, -1.0),
    (0.0, 1.0, -1.0),
    (-1.0, 0.0, -1.0),
    (0.0, -1.0, -1.0),
];

impl Frame {
    /// Every frame, in code order.
    pub const ALL: [Self; 6] = [
        Self::QuadX,
        Self::QuadPlus,
        Self::HexX,
        Self::HexPlus,
        Self::OctoX,
        Self::OctoPlus,
    ];

    /// From a `FRAME_TYPE` value.
    #[must_use]
    pub fn from_code(c: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|f| *f as i32 == c)
    }

    /// `(forward, right, yaw sign)` of each motor, unit arm.
    #[must_use]
    pub const fn geometry(self) -> &'static [(f32, f32, f32)] {
        match self {
            Self::QuadX => &QUAD_X,
            Self::QuadPlus => &QUAD_PLUS,
            Self::HexX => &HEX_X,
            Self::HexPlus => &HEX_PLUS,
            Self::OctoX => &OCTO_X,
            Self::OctoPlus => &OCTO_PLUS,
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motors(self) -> usize {
        self.geometry().len()
    }
}

/// Multirotor physical parameters (the reference is a 2 kg quad X).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct MultirotorParams {
    /// Frame geometry.
    pub frame: Frame,
    /// Mass, kg.
    pub mass_kg: f32,
    /// Principal moments of inertia (diagonal), kg·m².
    pub inertia_kgm2: Vec3,
    /// Distance from the centre to a motor, m.
    pub arm_m: f32,
    /// Thrust of a single motor at full throttle, N. Thrust is proportional to the square of the command.
    pub max_thrust_n: f32,
    /// Yaw moment / thrust ratio, m.
    pub yaw_moment_per_thrust_m: f32,
    /// First-order time constant of motor speed, s.
    pub motor_tau_s: f32,
    /// Linear drag proportional to air-relative speed (body horizontal
    /// axes), N/(m/s). When GNSS is absent the estimator uses this as speed
    /// information (drag fusion).
    pub drag_ns_per_m: f32,
}

impl MultirotorParams {
    /// 2 kg class X-quad (thrust/weight ≈ 2.4).
    #[must_use]
    pub const fn quad_x_2kg() -> Self {
        Self {
            frame: Frame::QuadX,
            mass_kg: 2.0,
            inertia_kgm2: Vec3::new(0.02, 0.02, 0.04),
            arm_m: 0.25,
            max_thrust_n: 12.0,
            yaw_moment_per_thrust_m: 0.016,
            motor_tau_s: 0.03,
            drag_ns_per_m: 0.1,
        }
    }

    /// The reference vehicle on another frame (same motors, mass and arm;
    /// the core learns the real thrust in flight).
    #[must_use]
    pub const fn reference_on(frame: Frame) -> Self {
        let mut p = Self::quad_x_2kg();
        p.frame = frame;
        p
    }

    /// The 5-inch class quad X (0.65 kg, 225 mm motor to motor, 2306-class
    /// motors), the smaller anchor of [`Self::for_prop`]. Typical parts,
    /// **not measured** on a vehicle: inertia (0.0016, 0.0018, 0.0030)
    /// kg·m² (four 33 g motor-propeller pairs at the arm, a 180 g battery
    /// above the centre, frame and electronics), 10 N per motor at full
    /// command, yaw moment per thrust 0.009 m (`C_Q / C_T · D` of a 5-inch
    /// propeller), motor time constant 20 ms. The simulator's
    /// `sim_vehicles::QuadParams::quad_5inch` is the same vehicle.
    #[must_use]
    pub const fn quad_x_5inch() -> Self {
        Self {
            frame: Frame::QuadX,
            mass_kg: 0.65,
            inertia_kgm2: Vec3::new(0.0016, 0.0018, 0.0030),
            arm_m: 0.1125,
            max_thrust_n: 10.0,
            yaw_moment_per_thrust_m: 0.009,
            motor_tau_s: 0.02,
            drag_ns_per_m: 0.035,
        }
    }

    /// The propeller diameter of [`Self::quad_x_2kg`] for [`Self::for_prop`]:
    /// its 0.25 m arm is a 10-inch frame.
    pub const REFERENCE_PROP_IN: f32 = 10.0;

    /// The vehicle model of a multirotor with `prop_in` inch propellers on
    /// `frame` (ADR-0020 stage a): every quantity follows a power law of
    /// the propeller size through two anchors, [`Self::quad_x_5inch`] at 5
    /// inches and the reference at 10, so 5 and 10 give the anchors and
    /// sizes between them a geometric interpolation (outside, an
    /// extrapolation; `prop_in` is clamped to 2..30, a non-finite value is
    /// the 5-inch class). The thrust gain learned in flight corrects the
    /// motors on top of it. A model smaller than the vehicle is the safe
    /// error for INDI (slower, stable), one larger oscillates.
    #[must_use]
    pub fn for_prop(frame: Frame, prop_in: f32) -> Self {
        let d = if prop_in.is_finite() {
            prop_in.clamp(2.0, 30.0)
        } else {
            5.0
        };
        let (a, b) = (Self::quad_x_5inch(), Self::quad_x_2kg());
        // x = 0 at 5 inches, 1 at 10.
        let x = libm::log2f(d / 5.0);
        let law = |small: f32, big: f32| {
            if x == 0.0 {
                small
            } else if x == 1.0 {
                big
            } else {
                small * libm::powf(big / small, x)
            }
        };
        Self {
            frame,
            mass_kg: law(a.mass_kg, b.mass_kg),
            inertia_kgm2: Vec3::new(
                law(a.inertia_kgm2.x, b.inertia_kgm2.x),
                law(a.inertia_kgm2.y, b.inertia_kgm2.y),
                law(a.inertia_kgm2.z, b.inertia_kgm2.z),
            ),
            arm_m: law(a.arm_m, b.arm_m),
            max_thrust_n: law(a.max_thrust_n, b.max_thrust_n),
            yaw_moment_per_thrust_m: law(a.yaw_moment_per_thrust_m, b.yaw_moment_per_thrust_m),
            motor_tau_s: law(a.motor_tau_s, b.motor_tau_s),
            drag_ns_per_m: law(a.drag_ns_per_m, b.drag_ns_per_m),
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motors(&self) -> usize {
        self.frame.motors()
    }

    /// Angular momentum of one rotor (motor bell and propeller) at full
    /// command, `J_r · Ω_max`, N·m·s: what a rotor's spin-up pushes the
    /// frame with (ADR-0020 stage b). Not a field (the vehicle is in the
    /// log header, whose layout stays): the class is read back from the arm
    /// length ([`Self::for_prop`] sets it) and the same power law gives
    /// the momentum through the two anchors, 5-inch 6e-6 kg·m² at 3300
    /// rad/s and 10-inch 5.5e-5 kg·m² at 1000 rad/s (typical parts, not
    /// measured; about `D^1.5`). A nonsense arm gives the 5-inch value.
    #[must_use]
    pub fn rotor_momentum_nms(&self) -> f32 {
        const SMALL: f32 = 6.0e-6 * 3300.0;
        const BIG: f32 = 5.5e-5 * 1000.0;
        let (a, b) = (Self::quad_x_5inch().arm_m, Self::quad_x_2kg().arm_m);
        if !(self.arm_m.is_finite() && self.arm_m > 0.0) {
            return SMALL;
        }
        // x = 0 at the 5-inch arm, 1 at the reference's.
        let x = libm::logf(self.arm_m / a) / libm::logf(b / a);
        let h = SMALL * libm::powf(BIG / SMALL, x.clamp(-2.0, 2.0));
        if h.is_finite() { h } else { SMALL }
    }

    /// Normalized command (`[0, 1]`) → motor thrust, N.
    #[must_use]
    pub fn cmd_to_thrust(&self, cmd: f32) -> f32 {
        let c = if cmd.is_nan() {
            0.0
        } else {
            cmd.clamp(0.0, 1.0)
        };
        self.max_thrust_n * c * c
    }

    /// Motor thrust, N → normalized command. Out-of-range values are clipped.
    #[must_use]
    pub fn thrust_to_cmd(&self, thrust_n: f32) -> f32 {
        // NaN also counts as "not positive".
        let positive = |v: f32| v.is_finite() && v > 0.0;
        if !positive(thrust_n) || !positive(self.max_thrust_n) {
            return 0.0;
        }
        libm::sqrtf((thrust_n / self.max_thrust_n).min(1.0))
    }

    /// Moment that motor thrusts apply to the body, N·m.
    #[must_use]
    pub fn torque_from_thrusts(&self, t: &[f32]) -> Vec3 {
        let a = self.arm_m;
        let k = self.yaw_moment_per_thrust_m;
        let mut m = Vec3::ZERO;
        for (&(fx, fy, s), &ti) in self.frame.geometry().iter().zip(t) {
            // pos × (0, 0, -T) = (-y·T, x·T, 0)
            m.x -= fy * a * ti;
            m.y += fx * a * ti;
            m.z += s * k * ti;
        }
        m
    }

    /// Effectiveness matrix of the frame: per motor, one newton of thrust
    /// along body -z at `arm_m` times the preset's unit position gives
    /// torque `(-right·arm, forward·arm, spin·yaw_moment_per_thrust)` and
    /// force `(0, 0, -1)`. The presets stay the only geometry source
    /// (ADR-0016); the thrust gain does not enter (see [`Effectiveness`]).
    /// Roll, pitch, yaw and vertical force are required.
    #[must_use]
    pub fn effectiveness(&self) -> Effectiveness {
        let a = self.arm_m;
        let k = self.yaw_moment_per_thrust_m;
        let mut b = [[0.0; MAX_ALLOC_ACTUATORS]; CTRL_AXES];
        let g = self.frame.geometry();
        for (j, &(fx, fy, s)) in g.iter().enumerate().take(MAX_ALLOC_ACTUATORS) {
            b[Axis::Roll.row()][j] = -fy * a;
            b[Axis::Pitch.row()][j] = fx * a;
            b[Axis::Yaw.row()][j] = s * k;
            b[Axis::ForceZ.row()][j] = -1.0;
        }
        Effectiveness {
            b,
            actuators: g.len().min(MAX_ALLOC_ACTUATORS),
            required: Axis::Roll.bit() | Axis::Pitch.bit() | Axis::Yaw.bit() | Axis::ForceZ.bit(),
        }
    }
}

/// Model of the thrust the motors actually produce.
///
/// INDI computes the moment as "moment produced now + increment"; on hardware with no
/// speed feedback from the ESC, the "produced now" part is estimated by passing the commands
/// through the motor lag. The model has the same form as the simulation's motor model
/// (first-order speed, thrust ∝ speed²).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct MotorModel {
    speed: [f32; MAX_FRAME_MOTORS],
}

impl MotorModel {
    /// Motors are stopped.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            speed: [0.0; MAX_FRAME_MOTORS],
        }
    }

    /// Mean estimated speed of the first `n` motors, normalised (0..1).
    #[must_use]
    pub fn mean_speed(&self, n: usize) -> f32 {
        let n = n.clamp(1, MAX_FRAME_MOTORS);
        #[allow(clippy::cast_precision_loss, reason = "at most 8 motors")]
        let k = n as f32;
        self.speed[..n].iter().sum::<f32>() / k
    }

    /// Resets motor speeds to zero (disarm).
    pub fn reset(&mut self) {
        self.speed = [0.0; MAX_FRAME_MOTORS];
    }

    /// Advances by `dt_s` with the `cmds` commands; returns the estimated thrusts (N).
    pub fn update(
        &mut self,
        p: &MultirotorParams,
        cmds: &[f32],
        dt_s: f32,
    ) -> [f32; MAX_FRAME_MOTORS] {
        let alpha = if p.motor_tau_s > 0.0 && dt_s > 0.0 {
            1.0 - libm::expf(-dt_s / p.motor_tau_s)
        } else {
            1.0
        };
        let mut t = [0.0; MAX_FRAME_MOTORS];
        let n = p.motors();
        for (i, (speed, thrust)) in self.speed.iter_mut().zip(&mut t).enumerate().take(n) {
            let c = cmds.get(i).copied().unwrap_or(0.0);
            let c = if c.is_nan() { 0.0 } else { c.clamp(0.0, 1.0) };
            *speed += (c - *speed) * alpha;
            *thrust = p.cmd_to_thrust(*speed);
        }
        t
    }
}

/// Vehicle types compiled in.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Vehicle {
    /// Multirotor of any [`Frame`].
    Multirotor(MultirotorParams),
}

impl Vehicle {
    /// Degrees-of-freedom definition.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        match self {
            Self::Multirotor(_) => DofSpec::multirotor(),
        }
    }

    /// Mass, kg.
    #[must_use]
    pub const fn mass_kg(&self) -> f32 {
        match self {
            Self::Multirotor(p) => p.mass_kg,
        }
    }

    /// Principal moments of inertia, kg·m².
    #[must_use]
    pub const fn inertia_kgm2(&self) -> Vec3 {
        match self {
            Self::Multirotor(p) => p.inertia_kgm2,
        }
    }

    /// Drag coefficient / mass, 1/s: horizontal specific force
    /// `f_xy ≈ -k · v_air,body,xy`.
    #[must_use]
    pub fn drag_coeff_per_s(&self) -> f32 {
        match self {
            Self::Multirotor(p) if p.mass_kg > 0.0 => p.drag_ns_per_m / p.mass_kg,
            Self::Multirotor(_) => 0.0,
        }
    }

    /// The multirotor frame.
    #[must_use]
    pub const fn frame(&self) -> Frame {
        match self {
            Self::Multirotor(p) => p.frame,
        }
    }

    /// Effectiveness matrix (allocation inverts it once at boot).
    #[must_use]
    pub fn effectiveness(&self) -> Effectiveness {
        match self {
            Self::Multirotor(p) => p.effectiveness(),
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motor_count(&self) -> usize {
        match self {
            Self::Multirotor(p) => p.motors(),
        }
    }

    /// Safe (disarm/failsafe) output.
    ///
    /// It differs from [`ActuatorSet::disarmed`] in that the channel count is **filled**:
    /// "4 motors, all at the stop value". An output with a channel count of 0 could, on a
    /// platform layer that writes only the active channels, leave no channel updated,
    /// i.e. leave the motor at its last value.
    #[must_use]
    pub fn safe_state(&self) -> ActuatorSet {
        let mut a = ActuatorSet::disarmed();
        for i in 0..self.motor_count() {
            a.set_motor(i, 0.0);
        }
        a
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p() -> MultirotorParams {
        MultirotorParams::quad_x_2kg()
    }

    #[test]
    fn thrust_curve_can_be_inverted() {
        for c in [0.0, 0.1, 0.5, 0.639, 1.0] {
            assert!((p().thrust_to_cmd(p().cmd_to_thrust(c)) - c).abs() < 1e-5);
        }
        assert_eq!(p().thrust_to_cmd(-3.0), 0.0);
        assert_eq!(p().thrust_to_cmd(f32::NAN), 0.0);
        assert_eq!(p().thrust_to_cmd(1e6), 1.0);
        assert_eq!(p().cmd_to_thrust(f32::NAN), 0.0);
    }

    #[test]
    fn left_motors_roll_right_front_motors_raise_the_nose() {
        let m = p().torque_from_thrusts(&[0.0, 1.0, 1.0, 0.0]);
        assert!(m.x > 0.0 && m.y.abs() < 1e-6, "{m:?}");
        let m = p().torque_from_thrusts(&[1.0, 0.0, 1.0, 0.0]);
        assert!(m.y > 0.0 && m.x.abs() < 1e-6, "{m:?}");
        let m = p().torque_from_thrusts(&[1.0, 1.0, 0.0, 0.0]);
        assert!(m.z > 0.0 && m.x.abs() < 1e-6 && m.y.abs() < 1e-6, "{m:?}");
    }

    #[test]
    fn equal_thrust_produces_no_moment() {
        let m = p().torque_from_thrusts(&[3.0; 4]);
        assert!(m.x.abs() < 1e-6 && m.y.abs() < 1e-6 && m.z.abs() < 1e-6);
    }

    #[test]
    fn every_frame_is_balanced_so_equal_thrust_makes_no_torque() {
        for f in Frame::ALL {
            let p = MultirotorParams::reference_on(f);
            let m = p.torque_from_thrusts(&[3.0; MAX_FRAME_MOTORS][..f.motors()]);
            assert!(m.max_abs() < 1e-5, "{f:?}: {m:?}");
            assert_eq!(Frame::from_code(f as i32), Some(f));
            // Unit arms.
            for &(x, y, _) in f.geometry() {
                assert!(((x * x + y * y) - 1.0).abs() < 1e-5, "{f:?}");
            }
        }
    }

    #[test]
    fn the_propeller_size_gives_the_anchors_and_grows_in_between() {
        let f = Frame::HexX;
        let five = MultirotorParams::for_prop(f, 5.0);
        assert_eq!(
            five,
            MultirotorParams {
                frame: f,
                ..MultirotorParams::quad_x_5inch()
            }
        );
        let ten = MultirotorParams::for_prop(f, MultirotorParams::REFERENCE_PROP_IN);
        assert_eq!(ten, MultirotorParams::reference_on(f));
        let seven = MultirotorParams::for_prop(f, 7.0);
        for (s, m, b) in [
            (five.mass_kg, seven.mass_kg, ten.mass_kg),
            (
                five.inertia_kgm2.z,
                seven.inertia_kgm2.z,
                ten.inertia_kgm2.z,
            ),
            (five.arm_m, seven.arm_m, ten.arm_m),
        ] {
            assert!(s < m && m < b, "{s} {m} {b}");
        }
        // Out of range and nonsense are bounded, never NaN.
        assert_eq!(MultirotorParams::for_prop(f, f32::NAN), five);
        let tiny = MultirotorParams::for_prop(f, -3.0);
        assert!(tiny.inertia_kgm2.x > 0.0 && tiny.inertia_kgm2.x < five.inertia_kgm2.x);
        let huge = MultirotorParams::for_prop(f, 1e9);
        assert!(huge.mass_kg.is_finite() && huge.mass_kg > ten.mass_kg);
    }

    #[test]
    fn safe_state_fills_the_channels() {
        let a = Vehicle::Multirotor(p()).safe_state();
        assert_eq!(a.motor_count, 4);
        assert!(a.active_motors().iter().all(|m| *m == 0.0));
    }
}
