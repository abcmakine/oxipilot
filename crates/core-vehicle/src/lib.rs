// SPDX-License-Identifier: BSD-3-Clause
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

pub mod airframe;
pub use airframe::{Airframe, PlaneParams};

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

    /// The nano class quad X (ADR-0024 D3): a brushed quad of about 30 g
    /// with 45 mm propellers ([`Self::NANO_PROP_IN`]) on coreless 7x16
    /// motors, 92 mm motor to motor. The anchor of [`Self::for_prop`] below
    /// [`Self::NANO_CLASS_BELOW_IN`]. Published numbers for this class,
    /// **not measured** on a vehicle (ADR-0024 section 9: S5, S26, S27):
    /// mass 30 g, arm 46 mm, inertia (1.66e-5, 1.66e-5, 2.93e-5) kg·m²,
    /// 0.15 N per motor at full duty (the thrust-stand table's 57.9 g for
    /// the vehicle at 93.75 %; slightly under, the safe side), yaw moment
    /// per thrust 0.006 m, motor time constant 30 ms, drag 0.007 N/(m/s).
    /// The simulator's `sim_vehicles::QuadParams::quad_nano` is the same
    /// vehicle. Its roll effectiveness (thrust · arm / Ixx, about 400
    /// rad/s²) is a thirteenth of what the brushless power law gives at
    /// 2 inches.
    #[must_use]
    pub const fn quad_x_nano() -> Self {
        Self {
            frame: Frame::QuadX,
            mass_kg: 0.030,
            inertia_kgm2: Vec3::new(1.66e-5, 1.66e-5, 2.93e-5),
            arm_m: 0.046,
            max_thrust_n: 0.15,
            yaw_moment_per_thrust_m: 0.006,
            motor_tau_s: 0.03,
            drag_ns_per_m: 0.007,
        }
    }

    /// The propeller diameter of [`Self::quad_x_2kg`] for [`Self::for_prop`]:
    /// its 0.25 m arm is a 10-inch frame.
    pub const REFERENCE_PROP_IN: f32 = 10.0;

    /// The propeller diameter of [`Self::quad_x_nano`], inches (45 mm).
    pub const NANO_PROP_IN: f32 = 1.77;

    /// Below this propeller size [`Self::for_prop`] is the nano class
    /// (brushed coreless motors), inches; from it up the brushless power
    /// law, whose numbers stay as they were before the class existed.
    pub const NANO_CLASS_BELOW_IN: f32 = 2.0;

    /// Smallest propeller size the model takes, inches.
    pub const MIN_PROP_IN: f32 = 1.0;

    /// Mass below which [`Self::rotor_momentum_nms`] reads a model as the
    /// nano class, kg: the nano law gives at most about 45 g (just under 2
    /// inches), the brushless law at least 147 g (2 inches).
    const NANO_CLASS_MAX_KG: f32 = 0.1;

    /// The vehicle model of a multirotor with `prop_in` inch propellers on
    /// `frame` (ADR-0020 stage a; no longer reaches the control path since
    /// ADR-0030, which takes no vehicle numbers; kept for the simulation
    /// and the log header's layout): every quantity follows a power law of
    /// the propeller size through two anchors, [`Self::quad_x_5inch`] at 5
    /// inches and the reference at 10, so 5 and 10 give the anchors and
    /// sizes between them a geometric interpolation (outside, an
    /// extrapolation; a non-finite value is the 5-inch class). Since
    /// ADR-0030 the learned quantity is the hover thrust, not a gain on
    /// this model.
    ///
    /// Below [`Self::NANO_CLASS_BELOW_IN`] (ADR-0024 D3) the vehicle is of
    /// another kind, brushed coreless motors, for which the brushless law
    /// is about 13 times too strong: the same power law then runs between
    /// the nano anchor [`Self::quad_x_nano`] at [`Self::NANO_PROP_IN`] and
    /// the 5-inch anchor, so the class boundary is a step, not a slope
    /// (`prop_in` is clamped to [`Self::MIN_PROP_IN`]..30).
    #[must_use]
    pub fn for_prop(frame: Frame, prop_in: f32) -> Self {
        let d = if prop_in.is_finite() {
            prop_in.clamp(Self::MIN_PROP_IN, 30.0)
        } else {
            5.0
        };
        let (a, b, x) = if d < Self::NANO_CLASS_BELOW_IN {
            // x = 0 at the nano size, 1 at 5 inches.
            let x = libm::logf(d / Self::NANO_PROP_IN) / libm::logf(5.0 / Self::NANO_PROP_IN);
            (Self::quad_x_nano(), Self::quad_x_5inch(), x)
        } else {
            // x = 0 at 5 inches, 1 at 10.
            (
                Self::quad_x_5inch(),
                Self::quad_x_2kg(),
                libm::log2f(d / 5.0),
            )
        };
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
    ///
    /// A nano class model (mass under [`Self::NANO_CLASS_MAX_KG`], what
    /// [`Self::for_prop`] gives below 2 inches) runs the law between the
    /// nano anchor, 6e-8 kg·m² (45 mm propeller and coreless rotor) at 2600
    /// rad/s (typical parts, not measured), and the 5-inch one: its arm
    /// overlaps the brushless law's extrapolated arms, its mass does not.
    #[must_use]
    pub fn rotor_momentum_nms(&self) -> f32 {
        const NANO: f32 = 6.0e-8 * 2600.0;
        const SMALL: f32 = 6.0e-6 * 3300.0;
        const BIG: f32 = 5.5e-5 * 1000.0;
        if !(self.arm_m.is_finite() && self.arm_m > 0.0) {
            return SMALL;
        }
        if self.mass_kg.is_finite() && self.mass_kg < Self::NANO_CLASS_MAX_KG {
            let (a, b) = (Self::quad_x_nano().arm_m, Self::quad_x_5inch().arm_m);
            // x = 0 at the nano arm, 1 at the 5-inch one.
            let x = libm::logf(self.arm_m / a) / libm::logf(b / a);
            let h = NANO * libm::powf(SMALL / NANO, x.clamp(-1.0, 1.0));
            return if h.is_finite() { h } else { NANO };
        }
        let (a, b) = (Self::quad_x_5inch().arm_m, Self::quad_x_2kg().arm_m);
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
    /// (ADR-0016); no vehicle size or mass enters (see [`Effectiveness`]).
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

/// Vehicle types compiled in. The plane is a variant only with the
/// `plane` feature (DL71, ADR-0052): a build without it carries no plane
/// arm in any match. Outside this crate, read a class through
/// [`Vehicle::multirotor`] and [`Vehicle::plane`], which exist in every
/// build.
#[derive(Clone, Copy, PartialEq, Debug)]
#[non_exhaustive]
pub enum Vehicle {
    /// Multirotor of any [`Frame`].
    Multirotor(MultirotorParams),
    /// Plane (fixed wing) on an [`Airframe`] of the table.
    #[cfg(feature = "plane")]
    Plane(PlaneParams),
}

impl Vehicle {
    /// Degrees-of-freedom definition.
    #[must_use]
    pub const fn dof(&self) -> DofSpec {
        match self {
            Self::Multirotor(_) => DofSpec::multirotor(),
            #[cfg(feature = "plane")]
            Self::Plane(_) => DofSpec::fixed_wing(),
        }
    }

    /// Mass, kg.
    #[must_use]
    pub const fn mass_kg(&self) -> f32 {
        match self {
            Self::Multirotor(p) => p.mass_kg,
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.mass_kg,
        }
    }

    /// Principal moments of inertia, kg·m².
    #[must_use]
    pub const fn inertia_kgm2(&self) -> Vec3 {
        match self {
            Self::Multirotor(p) => p.inertia_kgm2,
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.inertia_kgm2,
        }
    }

    /// Drag coefficient / mass, 1/s: horizontal specific force
    /// `f_xy ≈ -k · v_air,body,xy`.
    #[must_use]
    pub fn drag_coeff_per_s(&self) -> f32 {
        match self {
            Self::Multirotor(p) if p.mass_kg > 0.0 => p.drag_ns_per_m / p.mass_kg,
            Self::Multirotor(_) => 0.0,
            #[cfg(feature = "plane")]
            Self::Plane(_) => 0.0,
        }
    }

    /// The multirotor frame (a plane has none: quad X, which nothing of
    /// the plane reads).
    #[must_use]
    pub const fn frame(&self) -> Frame {
        match self {
            Self::Multirotor(p) => p.frame,
            #[cfg(feature = "plane")]
            Self::Plane(_) => Frame::QuadX,
        }
    }

    /// Effectiveness matrix (allocation inverts it once at boot).
    #[must_use]
    pub fn effectiveness(&self) -> Effectiveness {
        match self {
            Self::Multirotor(p) => p.effectiveness(),
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.airframe.effectiveness(),
        }
    }

    /// Number of motors.
    #[must_use]
    pub const fn motor_count(&self) -> usize {
        match self {
            Self::Multirotor(p) => p.motors(),
            #[cfg(feature = "plane")]
            Self::Plane(p) => p.airframe.motors(),
        }
    }

    /// The multirotor's parameters; `None` for another class.
    #[must_use]
    #[allow(
        clippy::unnecessary_wraps,
        reason = "Some always without the plane feature"
    )]
    pub const fn multirotor(&self) -> Option<MultirotorParams> {
        match self {
            Self::Multirotor(p) => Some(*p),
            #[cfg(feature = "plane")]
            Self::Plane(_) => None,
        }
    }

    /// The plane's parameters; `None` for another class and in a build
    /// without the `plane` feature.
    #[must_use]
    #[allow(
        clippy::unused_self,
        reason = "no plane variant without the plane feature"
    )]
    pub const fn plane(&self) -> Option<PlaneParams> {
        #[cfg(feature = "plane")]
        if let Self::Plane(p) = self {
            return Some(*p);
        }
        None
    }

    /// A plane vehicle; `None` in a build without the `plane` feature.
    #[must_use]
    #[allow(
        clippy::missing_const_for_fn,
        reason = "const in one of the two builds only"
    )]
    pub fn from_plane(p: PlaneParams) -> Option<Self> {
        #[cfg(feature = "plane")]
        {
            Some(Self::Plane(p))
        }
        #[cfg(not(feature = "plane"))]
        {
            let _ = p;
            None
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
        // A plane's surfaces: centred, every one of them written (ADR-0052
        // section 3 item 6; the trims are the autopilot's).
        #[cfg(feature = "plane")]
        if let Self::Plane(p) = self {
            for k in 0..p.airframe.servos() {
                a.set_servo(k, 0.0);
            }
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

    /// Roll effectiveness of one motor's thrust at the arm, rad/s².
    fn roll_authority(p: &MultirotorParams) -> f32 {
        p.max_thrust_n * p.arm_m / p.inertia_kgm2.x
    }

    #[test]
    fn a_nano_propeller_gives_the_nano_class_not_the_brushless_law() {
        let f = Frame::QuadX;
        let nano = MultirotorParams::for_prop(f, MultirotorParams::NANO_PROP_IN);
        assert_eq!(nano, MultirotorParams::quad_x_nano());
        // About 400 rad/s² (ADR-0024 section 9), against 5420 from the
        // brushless law at 2 inches: the class, not the extrapolation.
        let a = roll_authority(&nano);
        assert!((350.0..500.0).contains(&a), "{a}");
        let two = MultirotorParams::for_prop(f, 2.0);
        assert!(roll_authority(&two) > 10.0 * a, "{}", roll_authority(&two));
        // Inside the class it still grows with the size, never NaN.
        let small = MultirotorParams::for_prop(f, 1.5);
        let big = MultirotorParams::for_prop(f, 1.95);
        assert!(small.mass_kg < nano.mass_kg && nano.mass_kg < big.mass_kg);
        assert!(big.mass_kg < MultirotorParams::NANO_CLASS_MAX_KG);
        let tiny = MultirotorParams::for_prop(f, 0.1);
        assert_eq!(
            tiny,
            MultirotorParams::for_prop(f, MultirotorParams::MIN_PROP_IN)
        );
        assert!(tiny.inertia_kgm2.x > 0.0 && tiny.mass_kg.is_finite());
    }

    #[test]
    fn the_brushless_law_from_2_inches_up_is_unchanged_by_the_nano_class() {
        // The values before the class existed (the 5 -> 10 inch law).
        for d in [2.0f32, 2.5, 3.0, 4.0, 5.0, 7.0, 10.0, 14.0] {
            let p = MultirotorParams::for_prop(Frame::QuadX, d);
            let x = libm::log2f(d / 5.0);
            let want = 0.65 * libm::powf(2.0 / 0.65, x);
            assert!(
                (p.mass_kg - want).abs() <= 1e-5 * want,
                "{d}: {}",
                p.mass_kg
            );
            assert!(p.mass_kg > MultirotorParams::NANO_CLASS_MAX_KG, "{d}");
        }
    }

    #[test]
    fn the_nano_rotor_momentum_is_its_own_and_the_others_keep_theirs() {
        let nano = MultirotorParams::quad_x_nano();
        assert!((nano.rotor_momentum_nms() - 6.0e-8 * 2600.0).abs() < 1e-9);
        let five = MultirotorParams::quad_x_5inch();
        assert!((five.rotor_momentum_nms() - 6.0e-6 * 3300.0).abs() < 1e-7);
        let two = MultirotorParams::for_prop(Frame::QuadX, 2.0);
        assert!(two.rotor_momentum_nms() > 10.0 * nano.rotor_momentum_nms());
        let mut bad = nano;
        bad.arm_m = f32::NAN;
        assert!(bad.rotor_momentum_nms().is_finite());
    }

    #[test]
    fn safe_state_fills_the_channels() {
        let a = Vehicle::Multirotor(p()).safe_state();
        assert_eq!(a.motor_count, 4);
        assert!(a.active_motors().iter().all(|m| *m == 0.0));
    }
}
