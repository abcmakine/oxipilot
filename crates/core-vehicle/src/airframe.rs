// SPDX-License-Identifier: BSD-3-Clause
//! Plane airframes as data (ADR-0052 section 3 item 2, the owner's answer
//! DL383): one `const` table entry per layout, read by one generic path.
//!
//! An entry lists the airframe's actuators in output order of their kind
//! (motor *k* is the *k*-th motor of the list, servo *k* the *k*-th
//! surface): what each one is (a label for the ground station and the
//! log, never a branch in the code) and its effect per unit command on
//! roll, pitch and yaw, and, for a motor, its thrust along body x. The
//! effectiveness matrix comes from the table ([`Airframe::effectiveness`]),
//! the allocation inverts it once at boot, so **a new airframe is one
//! entry and its tests**: no control code changes.
//!
//! Signs (body FRD, positive roll right wing down, positive pitch nose up,
//! positive yaw nose right): a surface's +1 is its trailing edge down
//! (aileron, elevator, elevon, V-tail) or to the right (rudder). The left
//! aileron down lifts the left wing: roll +. The elevator down lifts the
//! tail: pitch -. The rudder right pushes the tail left: yaw +. A motor's
//! +1 is full thrust forward. A servo that moves the other way is
//! reversed on its output (`OUT_REV`), not in the table.

use crate::{Axis, Effectiveness, MAX_ALLOC_ACTUATORS};

/// What an actuator is: a label (the ground station's drawing, the log),
/// not a branch in the control code.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    /// A propeller motor: motor *k* (`OUTn_FUNC` *k*).
    Motor,
    /// A control surface: servo *k* (`OUTn_FUNC` 32 + *k*).
    Surface(Surface),
}

/// The kinds of control surface the table knows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Surface {
    /// Left aileron.
    LeftAileron,
    /// Right aileron.
    RightAileron,
    /// Elevator.
    Elevator,
    /// Rudder.
    Rudder,
    /// Left elevon (aileron and elevator in one, a flying wing).
    LeftElevon,
    /// Right elevon.
    RightElevon,
    /// Left surface of a V-tail (elevator and rudder in one).
    LeftVTail,
    /// Right surface of a V-tail.
    RightVTail,
}

/// One actuator of an airframe.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ActuatorDef {
    /// What it is.
    pub role: Role,
    /// Roll per unit command (normalised: a single surface that rolls the
    /// plane alone has 1, a pair shares it as 0.5 each).
    pub roll: f32,
    /// Pitch per unit command.
    pub pitch: f32,
    /// Yaw per unit command.
    pub yaw: f32,
    /// Thrust along body x per unit command (a motor: 1).
    pub thrust: f32,
}

impl ActuatorDef {
    const fn surface(s: Surface, roll: f32, pitch: f32, yaw: f32) -> Self {
        Self {
            role: Role::Surface(s),
            roll,
            pitch,
            yaw,
            thrust: 0.0,
        }
    }

    const MOTOR: Self = Self {
        role: Role::Motor,
        roll: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        thrust: 1.0,
    };
}

/// A plane layout: its `FW_AIRFRAME` code, a name and its actuators.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Airframe {
    /// `FW_AIRFRAME` value.
    pub code: u8,
    /// Name, for the ground station and the log decoder.
    pub name: &'static str,
    /// The actuators; motors and surfaces each in their output order.
    pub actuators: &'static [ActuatorDef],
}

use Surface::{
    Elevator, LeftAileron, LeftElevon, LeftVTail, RightAileron, RightElevon, RightVTail, Rudder,
};

/// Conventional: ailerons, elevator, rudder, one motor. The standard
/// airframe and `FW_AIRFRAME`'s default (owner, DL383).
pub const CONVENTIONAL: Airframe = Airframe {
    code: 0,
    name: "conventional",
    actuators: &[
        ActuatorDef::MOTOR,
        ActuatorDef::surface(LeftAileron, 0.5, 0.0, 0.0),
        ActuatorDef::surface(RightAileron, -0.5, 0.0, 0.0),
        ActuatorDef::surface(Elevator, 0.0, -1.0, 0.0),
        ActuatorDef::surface(Rudder, 0.0, 0.0, 1.0),
    ],
};

/// Flying wing: two elevons, one motor, no rudder (no yaw control).
pub const FLYING_WING: Airframe = Airframe {
    code: 1,
    name: "flying wing",
    actuators: &[
        ActuatorDef::MOTOR,
        ActuatorDef::surface(LeftElevon, 0.5, -0.5, 0.0),
        ActuatorDef::surface(RightElevon, -0.5, -0.5, 0.0),
    ],
};

/// V-tail: ailerons and two V-tail surfaces, one motor. A V-tail surface's
/// trailing edge down lifts the tail and pushes it towards the other side.
pub const V_TAIL: Airframe = Airframe {
    code: 2,
    name: "V-tail",
    actuators: &[
        ActuatorDef::MOTOR,
        ActuatorDef::surface(LeftAileron, 0.5, 0.0, 0.0),
        ActuatorDef::surface(RightAileron, -0.5, 0.0, 0.0),
        ActuatorDef::surface(LeftVTail, 0.0, -0.5, -0.5),
        ActuatorDef::surface(RightVTail, 0.0, -0.5, 0.5),
    ],
};

/// Every airframe, indexed by its `FW_AIRFRAME` code.
pub const AIRFRAMES: [Airframe; 3] = [CONVENTIONAL, FLYING_WING, V_TAIL];

impl Airframe {
    /// The airframe of an `FW_AIRFRAME` value (`None`: no such entry).
    #[must_use]
    pub fn from_code(code: i32) -> Option<&'static Self> {
        AIRFRAMES
            .iter()
            .find(|a| i32::from(a.code) == code && a.actuators.len() <= MAX_ALLOC_ACTUATORS)
    }

    /// Number of motors.
    #[must_use]
    pub const fn motors(&self) -> usize {
        let mut n: usize = 0;
        let mut j: usize = 0;
        while j < self.actuators.len() {
            if matches!(self.actuators[j].role, Role::Motor) {
                n = n.saturating_add(1);
            }
            j = j.saturating_add(1);
        }
        n
    }

    /// Number of control surfaces (servos).
    #[must_use]
    pub const fn servos(&self) -> usize {
        self.actuators.len().saturating_sub(self.motors())
    }

    /// Whether some actuator yaws the plane (a rudder, a V-tail, a second
    /// motor off the centre line).
    #[must_use]
    pub fn has_yaw(&self) -> bool {
        self.actuators.iter().any(|a| a.yaw != 0.0)
    }

    /// The effectiveness matrix (ADR-0019): one column per actuator in
    /// table order. Roll, pitch and thrust are required; yaw only when an
    /// actuator gives it.
    #[must_use]
    pub fn effectiveness(&self) -> Effectiveness {
        let mut b = [[0.0; MAX_ALLOC_ACTUATORS]; crate::CTRL_AXES];
        for (j, a) in self.actuators.iter().take(MAX_ALLOC_ACTUATORS).enumerate() {
            b[Axis::Roll.row()][j] = a.roll;
            b[Axis::Pitch.row()][j] = a.pitch;
            b[Axis::Yaw.row()][j] = a.yaw;
            b[Axis::ForceX.row()][j] = a.thrust;
        }
        let yaw = if self.has_yaw() { Axis::Yaw.bit() } else { 0 };
        Effectiveness {
            b,
            actuators: self.actuators.len().min(MAX_ALLOC_ACTUATORS),
            required: Axis::Roll.bit() | Axis::Pitch.bit() | Axis::ForceX.bit() | yaw,
        }
    }

    /// For actuator `j` (table order): whether it is a motor, and its index
    /// among its kind (motor *k* or servo *k*, 0-based).
    #[must_use]
    pub fn slot(&self, j: usize) -> Option<(bool, usize)> {
        let a = self.actuators.get(j)?;
        let motor = a.role == Role::Motor;
        let k = self.actuators[..j]
            .iter()
            .filter(|b| (b.role == Role::Motor) == motor)
            .count();
        Some((motor, k))
    }
}

/// A plane's parameters for the vehicle plug-in: its airframe and the
/// reference body the estimator and the log read (a 1 kg foam plane; the
/// control path does not use them).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PlaneParams {
    /// The airframe (`FW_AIRFRAME`).
    pub airframe: &'static Airframe,
    /// Mass, kg.
    pub mass_kg: f32,
    /// Principal moments of inertia, kg·m².
    pub inertia_kgm2: core_types::Vec3,
}

impl PlaneParams {
    /// The reference plane on `airframe`.
    #[must_use]
    pub const fn reference_on(airframe: &'static Airframe) -> Self {
        Self {
            airframe,
            mass_kg: 1.0,
            inertia_kgm2: core_types::Vec3::new(0.02, 0.03, 0.05),
        }
    }

    /// The reference plane of an `FW_AIRFRAME` value; an unknown one is the
    /// conventional airframe.
    #[must_use]
    pub fn from_code(code: i32) -> Self {
        Self::reference_on(Airframe::from_code(code).unwrap_or(&CONVENTIONAL))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What actuator values `t` produce on roll, pitch, yaw and thrust.
    fn effect(a: &Airframe, t: &[f32]) -> [f32; 4] {
        let r = a.effectiveness().apply(t);
        [
            r[Axis::Roll.row()],
            r[Axis::Pitch.row()],
            r[Axis::Yaw.row()],
            r[Axis::ForceX.row()],
        ]
    }

    #[test]
    fn the_codes_index_the_table_and_conventional_is_the_default() {
        for (i, a) in AIRFRAMES.iter().enumerate() {
            assert_eq!(usize::from(a.code), i);
            assert_eq!(Airframe::from_code(i32::from(a.code)), Some(a));
            assert!(a.actuators.len() <= MAX_ALLOC_ACTUATORS, "{}", a.name);
            assert_eq!(a.motors(), 1, "{}", a.name);
        }
        assert_eq!(Airframe::from_code(99), None);
        assert_eq!(PlaneParams::from_code(99).airframe, &CONVENTIONAL);
        assert_eq!(PlaneParams::from_code(0).airframe.name, "conventional");
    }

    #[test]
    fn every_airframe_can_roll_pitch_and_push_and_yaws_only_with_a_yaw_surface() {
        for a in &AIRFRAMES {
            let e = a.effectiveness();
            let row = |ax: Axis| e.b[ax.row()][..e.actuators].iter().any(|&v| v != 0.0);
            assert!(
                row(Axis::Roll) && row(Axis::Pitch) && row(Axis::ForceX),
                "{}",
                a.name
            );
            assert_eq!(row(Axis::Yaw), a.has_yaw(), "{}", a.name);
            assert_eq!(e.required & Axis::Yaw.bit() != 0, a.has_yaw());
        }
        assert!(CONVENTIONAL.has_yaw() && V_TAIL.has_yaw() && !FLYING_WING.has_yaw());
    }

    #[test]
    fn the_left_surface_down_rolls_right_and_the_elevator_down_pitches_down() {
        // Conventional: left aileron down alone rolls right, nothing else.
        let [roll, pitch, yaw, thrust] = effect(&CONVENTIONAL, &[0.0, 1.0, 0.0, 0.0, 0.0]);
        assert!(roll > 0.0 && pitch == 0.0 && yaw == 0.0 && thrust == 0.0);
        // Both elevons down: pitch down, no roll.
        let [roll, pitch, ..] = effect(&FLYING_WING, &[0.0, 1.0, 1.0]);
        assert!(roll.abs() < 1e-6 && pitch < 0.0);
        // V-tail: both down pitch down without yaw; opposite yaw.
        let [_, pitch, yaw, _] = effect(&V_TAIL, &[0.0, 0.0, 0.0, 1.0, 1.0]);
        assert!(pitch < 0.0 && yaw.abs() < 1e-6);
        let [_, pitch, yaw, _] = effect(&V_TAIL, &[0.0, 0.0, 0.0, -1.0, 1.0]);
        assert!(pitch.abs() < 1e-6 && yaw > 0.0);
        // The motor pushes forward.
        assert_eq!(effect(&CONVENTIONAL, &[1.0])[3], 1.0);
    }

    #[test]
    fn slots_count_motors_and_servos_apart() {
        assert_eq!(CONVENTIONAL.slot(0), Some((true, 0)));
        assert_eq!(CONVENTIONAL.slot(1), Some((false, 0)));
        assert_eq!(CONVENTIONAL.slot(4), Some((false, 3)));
        assert_eq!(CONVENTIONAL.slot(5), None);
        assert_eq!((V_TAIL.motors(), V_TAIL.servos()), (1, 4));
        assert_eq!((FLYING_WING.motors(), FLYING_WING.servos()), (1, 2));
    }
}
