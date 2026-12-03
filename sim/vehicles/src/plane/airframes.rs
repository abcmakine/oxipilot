// SPDX-License-Identifier: BSD-3-Clause
//! The plant's plane layouts as data (ADR-0052 section 7 item 1): what each
//! servo output moves, as the core's airframe table (`core_vehicle::
//! airframe`) describes it, so a new layout is one entry here and no new
//! plant code.
//!
//! An entry lists the surfaces in servo order (servo *k* is the *k*-th
//! surface) with their roll, pitch and yaw effect per unit deflection, in
//! the core's convention: body FRD, a surface's +1 is its trailing edge
//! down (to the right for a rudder); the left aileron down rolls right
//! (+), the elevator down pitches down (-), the rudder right yaws right
//! (+). The plant scales the summed effect by its control coefficients
//! ([`super::PlaneParams`]). The codes are the core's `FW_AIRFRAME`
//! values; a test in `sim-runner` compares every entry with the core's.

/// One control surface: its roll, pitch and yaw effect per unit deflection.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SurfaceDef {
    /// Roll per unit deflection (a pair shares 1 as 0.5 each).
    pub roll: f32,
    /// Pitch per unit deflection.
    pub pitch: f32,
    /// Yaw per unit deflection.
    pub yaw: f32,
}

const fn s(roll: f32, pitch: f32, yaw: f32) -> SurfaceDef {
    SurfaceDef { roll, pitch, yaw }
}

/// A plane layout: its `FW_AIRFRAME` code, a name, its motors and its
/// surfaces in servo order.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PlaneAirframe {
    /// `FW_AIRFRAME` value.
    pub code: u8,
    /// Name.
    pub name: &'static str,
    /// Number of propeller motors (thrust along body x).
    pub motors: usize,
    /// The surfaces, servo 1 first.
    pub surfaces: &'static [SurfaceDef],
}

/// Conventional (code 0): left aileron, right aileron, elevator, rudder.
pub const CONVENTIONAL: PlaneAirframe = PlaneAirframe {
    code: 0,
    name: "conventional",
    motors: 1,
    surfaces: &[
        s(0.5, 0.0, 0.0),
        s(-0.5, 0.0, 0.0),
        s(0.0, -1.0, 0.0),
        s(0.0, 0.0, 1.0),
    ],
};

/// Flying wing (code 1): left elevon, right elevon; no yaw control.
pub const FLYING_WING: PlaneAirframe = PlaneAirframe {
    code: 1,
    name: "flying wing",
    motors: 1,
    surfaces: &[s(0.5, -0.5, 0.0), s(-0.5, -0.5, 0.0)],
};

/// V-tail (code 2): left aileron, right aileron, left V-tail, right V-tail.
pub const V_TAIL: PlaneAirframe = PlaneAirframe {
    code: 2,
    name: "V-tail",
    motors: 1,
    surfaces: &[
        s(0.5, 0.0, 0.0),
        s(-0.5, 0.0, 0.0),
        s(0.0, -0.5, -0.5),
        s(0.0, -0.5, 0.5),
    ],
};

/// Every layout, indexed by its code.
pub const AIRFRAMES: [PlaneAirframe; 3] = [CONVENTIONAL, FLYING_WING, V_TAIL];

impl PlaneAirframe {
    /// The layout of a code (`None`: no such entry).
    #[must_use]
    pub fn from_code(code: u8) -> Option<&'static Self> {
        AIRFRAMES.iter().find(|a| a.code == code)
    }

    /// The roll, pitch and yaw demand the deflections `servos` make (each
    /// clipped to `[-1, 1]`, `NaN` as 0; a missing servo is 0).
    #[must_use]
    pub fn deflection(&self, servos: &[f32]) -> [f32; 3] {
        let mut d = [0.0f32; 3];
        for (k, def) in self.surfaces.iter().enumerate() {
            let v = servos.get(k).copied().unwrap_or(0.0);
            let v = if v.is_nan() { 0.0 } else { v.clamp(-1.0, 1.0) };
            d[0] += def.roll * v;
            d[1] += def.pitch * v;
            d[2] += def.yaw * v;
        }
        d
    }
}
