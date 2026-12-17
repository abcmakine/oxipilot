// SPDX-License-Identifier: BSD-3-Clause
//! The vehicle description: multirotor and plane parameters.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::DofSpec;
use core_vehicle::{Airframe, MultirotorParams, PlaneParams, Vehicle};

wire_struct!(DofSpec {
    translational,
    rotational,
    holonomic,
    domain
});
wire_struct!(MultirotorParams {
    frame,
    mass_kg,
    inertia_kgm2,
    arm_m,
    max_thrust_n,
    yaw_moment_per_thrust_m,
    motor_tau_s,
    drag_ns_per_m
});

/// A plane (ADR-0052): its airframe's `FW_AIRFRAME` code, mass and
/// inertia. Tag 1 of [`Vehicle`]; a decoder from before it rejects the
/// tag, a build without the plane class too.
impl Wire for PlaneParams {
    fn put(&self, w: &mut Writer<'_>) {
        self.airframe.code.put(w);
        self.mass_kg.put(w);
        self.inertia_kgm2.put(w);
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        let code = u8::get(r)?;
        let airframe = Airframe::from_code(i32::from(code)).ok_or(DecodeError::BadTag(code))?;
        Ok(Self {
            airframe,
            mass_kg: Wire::get(r)?,
            inertia_kgm2: Wire::get(r)?,
        })
    }
}

impl Wire for Vehicle {
    fn put(&self, w: &mut Writer<'_>) {
        if let Some(p) = self.multirotor() {
            0u8.put(w);
            p.put(w);
        } else if let Some(p) = self.plane() {
            1u8.put(w);
            p.put(w);
        }
    }
    fn get(r: &mut Reader<'_>) -> Result<Self, DecodeError> {
        match u8::get(r)? {
            0 => Ok(Self::Multirotor(Wire::get(r)?)),
            1 => Vehicle::from_plane(Wire::get(r)?).ok_or(DecodeError::BadTag(1)),
            t => Err(DecodeError::BadTag(t)),
        }
    }
}
