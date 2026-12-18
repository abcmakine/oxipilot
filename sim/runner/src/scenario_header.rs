// SPDX-License-Identifier: BSD-3-Clause
//! A scenario's header: vehicle, plant errors, gusts, fence, battery, and
//! the simulation configuration and boot parameters made of it.

use std::collections::BTreeMap;

use core_types::{ComplianceConfig, FenceAction, GeofenceConfig, ParamValue};
use serde::Deserialize;
use sim_physics::V3;

use crate::{GustConfig, SimConfig};

use super::*;

/// The `[scenario]` section.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Header {
    /// Scenario name (shown in the report).
    pub name: String,
    /// Free-form description.
    #[serde(default)]
    pub description: String,
    /// Vehicle model.
    pub vehicle: Vehicle,
    /// Duration to simulate, s.
    pub duration_s: f32,
    /// Master seed.
    #[serde(default = "default_seed")]
    pub seed: u64,
    /// Initial height, m.
    #[serde(default)]
    pub initial_alt_m: f32,
    /// Mean wind, NED, m/s.
    #[serde(default)]
    pub wind_ned_mps: [f32; 3],
    /// Gusts on top of the mean wind, none if not given.
    #[serde(default)]
    pub gust: Option<GustDef>,
    /// The geofence (`[scenario.geofence]`); the SITL default (300 m
    /// radius, 120 m ceiling, Return) if not given.
    #[serde(default)]
    pub geofence: Option<FenceDef>,
    /// Control and physics rate, Hz; the runner default if not given.
    #[serde(default)]
    pub rate_hz: Option<f32>,
    /// A battery pack with a voltage monitor; none if not given (as on a
    /// board without a battery sensor).
    #[serde(default)]
    pub battery: Option<BatteryDef>,
    /// Errors put into the plant and the sensors (`[scenario.plant]`),
    /// none if not given: what a real small vehicle carries (ADR-0030).
    #[serde(default)]
    pub plant: Option<PlantErrors>,
    /// Parameters the core boots with, by name (the rest are defaults), as
    /// a board loads its stored table. Nothing about the plant's size
    /// reaches the core (ADR-0030).
    #[serde(default)]
    pub params: BTreeMap<String, f32>,
    /// Remote ID is required to arm, as in the firmware's default
    /// compliance (`ComplianceConfig::regulated`); default `false`, the
    /// SITL profile. The transmitter is silent until a `remote_id` event.
    #[serde(default)]
    pub remote_id_required: bool,
}

/// `[scenario.plant]`: the errors of a real vehicle, all optional. The core
/// is told none of them.
#[derive(Clone, Copy, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PlantErrors {
    /// Per-motor thrust multiplier, the frame table's order.
    pub thrust_scale: Option<[f32; 4]>,
    /// Centre of gravity from the motors' centre, body FRD, m.
    pub cg_offset_m: Option<[f32; 3]>,
    /// Floor slope the vehicle starts on, `[roll, pitch]`, degrees.
    pub floor_tilt_deg: Option<[f32; 2]>,
    /// Yaw moment per newton of thrust, m.
    pub yaw_per_thrust_m: Option<f32>,
    /// Motor time constant, s.
    pub motor_tau_s: Option<f32>,
    /// Viscous yaw friction of the floor, N·m·s (absent: the floor holds
    /// the yaw).
    pub yaw_friction_nms: Option<f32>,
    /// Fixed accelerometer offset, body, m/s².
    pub accel_offset_mps2: Option<[f32; 3]>,
    /// Propeller wash on the barometer: pressure rise on the floor per unit
    /// mean motor command, Pa (`BaroWash`; absent: none).
    pub baro_wash_pa: Option<f32>,
    /// Height where that rise has faded to zero, m (default 0.5).
    pub baro_wash_height_m: Option<f32>,
    /// Time constant of the wash behind the motor command, s (HL3; default
    /// 0: at once).
    pub baro_wash_tau_s: Option<f32>,
    /// Accelerometer shift per unit mean motor command, body, m/s² (HL3,
    /// `ImuVibration`).
    pub accel_vib_bias_mps2: Option<[f32; 3]>,
    /// Accelerometer noise 1σ per unit mean motor command, m/s² (HL3).
    pub accel_vib_noise_mps2: Option<f32>,
    /// Linear air drag, N/(m/s) (the 2 kg model's 0.1 makes wind nearly
    /// harmless; 0.5 is a realistic frame). Without `params` the core
    /// boots with it as `EKF_DRAG`, as from an airframe file.
    pub drag_ns_per_m: Option<f32>,
    /// Slowly wandering GNSS position error, 1σ per horizontal axis, m.
    pub gnss_drift_m: Option<f32>,
    /// Correlation time of that wander, s (default 60).
    pub gnss_drift_tau_s: Option<f32>,
}

/// `gust = { sigma_mps = 1.0, tau_s = 2.0 }`: seeded Gauss-Markov gusts
/// (`GustConfig`).
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GustDef {
    /// Horizontal standard deviation, m/s.
    pub sigma_mps: f32,
    /// Correlation time, s.
    pub tau_s: f32,
}

/// `[scenario.geofence]`: a cylinder around home.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FenceDef {
    /// Horizontal radius, m.
    pub radius_m: f32,
    /// Height ceiling above home, m.
    pub ceiling_m: f32,
    /// Buffer zone inside the boundary, m (default 5).
    #[serde(default = "default_margin")]
    pub margin_m: f32,
    /// Action on a breach in the air.
    pub action: FenceActionName,
}

const fn default_margin() -> f32 {
    5.0
}

/// `FenceAction` by name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FenceActionName {
    /// `FenceAction::Warn`.
    Warn,
    /// `FenceAction::Return`.
    Return,
    /// `FenceAction::Land`.
    Land,
}

impl FenceDef {
    pub(super) fn validate(&self) -> Result<(), String> {
        if finite_in(self.margin_m, 0.0, 100.0)
            && finite_in(self.radius_m, self.margin_m + 1.0, 100_000.0)
            && finite_in(self.ceiling_m, self.margin_m + 1.0, 10_000.0)
        {
            Ok(())
        } else {
            Err(
                "scenario.geofence: margin_m 0..100, radius_m and ceiling_m at least margin_m + 1"
                    .into(),
            )
        }
    }

    fn config(&self) -> GeofenceConfig {
        GeofenceConfig {
            enabled: true,
            max_radius_m: self.radius_m,
            max_alt_m: self.ceiling_m,
            margin_m: self.margin_m,
            action: match self.action {
                FenceActionName::Warn => FenceAction::Warn,
                FenceActionName::Return => FenceAction::Return,
                FenceActionName::Land => FenceAction::Land,
            },
        }
    }
}

impl PlantErrors {
    pub(super) fn validate(&self) -> Result<(), String> {
        let ok = self
            .thrust_scale
            .is_none_or(|t| t.iter().all(|v| finite_in(*v, 0.5, 1.5)))
            && self
                .cg_offset_m
                .is_none_or(|c| c.iter().all(|v| finite_in(*v, -0.05, 0.05)))
            && self
                .floor_tilt_deg
                .is_none_or(|f| f.iter().all(|v| finite_in(*v, -20.0, 20.0)))
            && self
                .yaw_per_thrust_m
                .is_none_or(|v| finite_in(v, -0.01, 0.01))
            && self.motor_tau_s.is_none_or(|v| finite_in(v, 0.005, 0.5))
            && self.yaw_friction_nms.is_none_or(|v| finite_in(v, 0.0, 1.0))
            && self
                .accel_offset_mps2
                .is_none_or(|a| a.iter().all(|v| finite_in(*v, -2.0, 2.0)))
            && self.baro_wash_pa.is_none_or(|v| finite_in(v, 0.0, 500.0))
            && self.baro_wash_tau_s.is_none_or(|v| finite_in(v, 0.0, 10.0))
            && self
                .accel_vib_bias_mps2
                .is_none_or(|c| c.iter().all(|v| finite_in(*v, -5.0, 5.0)))
            && self
                .accel_vib_noise_mps2
                .is_none_or(|v| finite_in(v, 0.0, 50.0))
            && self
                .baro_wash_height_m
                .is_none_or(|v| finite_in(v, 0.01, 10.0))
            && self.drag_ns_per_m.is_none_or(|v| finite_in(v, 0.0, 2.0))
            && self.gnss_drift_m.is_none_or(|v| finite_in(v, 0.0, 20.0))
            && self
                .gnss_drift_tau_s
                .is_none_or(|v| finite_in(v, 1.0, 3600.0));
        if ok {
            Ok(())
        } else {
            Err("scenario.plant: a value out of range (thrust_scale 0.5..1.5, cg_offset_m within 5 cm, floor_tilt_deg within 20, yaw_per_thrust_m within 0.01, motor_tau_s 0.005..0.5, yaw_friction_nms 0..1, accel_offset_mps2 within 2, baro_wash_pa 0..500, baro_wash_height_m 0.01..10, baro_wash_tau_s 0..10, accel_vib_bias_mps2 within 5, accel_vib_noise_mps2 0..50, drag_ns_per_m 0..2, gnss_drift_m 0..20, gnss_drift_tau_s 1..3600)".into())
        }
    }
}

/// `battery = { cells = 4, charge = 0.05 }`: the 4S 5 Ah model
/// (`BatteryParams::lipo_4s_5ah`) with these values changed.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BatteryDef {
    /// Cells in series.
    #[serde(default = "default_cells")]
    pub cells: u8,
    /// State of charge at the start, `[0, 1]`.
    #[serde(default = "default_charge")]
    pub charge: f32,
    /// Capacity, Ah.
    #[serde(default = "default_capacity")]
    pub capacity_ah: f32,
}

const fn default_cells() -> u8 {
    4
}
const fn default_charge() -> f32 {
    1.0
}
const fn default_capacity() -> f32 {
    5.0
}

const fn default_seed() -> u64 {
    1
}

/// Vehicle model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
pub enum Vehicle {
    /// 2 kg X-quad (`QuadParams::quad_x_2kg`).
    #[serde(rename = "quad_x_2kg")]
    QuadX2kg,
    /// 30 g brushed nano quad (`QuadParams::quad_nano`).
    #[serde(rename = "quad_nano")]
    QuadNano,
    /// 1 kg conventional trainer (`PlaneParams::trainer_1kg`), held still
    /// until a `launch` event throws it (ADR-0052 FW4). The quad's plant
    /// errors (`thrust_scale`, `cg_offset_m`, ...) and `motor_fault` do
    /// not reach a plane.
    #[serde(rename = "plane")]
    Plane,
    /// 0.8 kg flying wing (`PlaneParams::flying_wing_800g`), held until
    /// launched.
    #[serde(rename = "flying_wing")]
    FlyingWing,
}

impl Vehicle {
    /// The plane plant of a plane vehicle, `None` for a quad.
    #[must_use]
    pub const fn plane(self) -> Option<sim_vehicles::plane::PlaneParams> {
        match self {
            Self::QuadX2kg | Self::QuadNano => None,
            Self::Plane => Some(sim_vehicles::plane::PlaneParams::trainer_1kg()),
            Self::FlyingWing => Some(sim_vehicles::plane::PlaneParams::flying_wing_800g()),
        }
    }
}

impl Header {
    /// The core's parameter table at boot: the defaults with `params` set
    /// on them (a value is taken as the parameter's own type); `None`
    /// without `params`.
    ///
    /// # Errors
    ///
    /// An unknown name, a value that is not of the parameter's type (a
    /// fraction for an integer), or one the table refuses.
    pub fn boot_params(&self) -> Result<Option<core_autopilot::params::Params>, String> {
        use core_autopilot::params::{Params, Table};
        if self.params.is_empty() {
            return Ok(None);
        }
        let mut p = Params::DEFAULT;
        for (name, &v) in &self.params {
            let def = p
                .index_of(&core_types::ParamId::from_name(name))
                .and_then(|i| Params::DEFS.get(i))
                .map(|d| &d.param)
                .ok_or_else(|| format!("scenario.params: unknown parameter {name}"))?;
            #[allow(
                clippy::cast_possible_truncation,
                clippy::float_cmp,
                reason = "an exact integer is checked"
            )]
            let value = match def.default {
                ParamValue::F32(_) => ParamValue::F32(v),
                ParamValue::I32(_) if v == (v as i32) as f32 => ParamValue::I32(v as i32),
                ParamValue::Bool(_) if v == 0.0 || v == 1.0 => ParamValue::Bool(v == 1.0),
                _ => return Err(format!("scenario.params: {name} = {v} is not its type")),
            };
            p.set(&core_types::ParamId::from_name(name), value, false)
                .map_err(|e| format!("scenario.params: {name} = {v}: {e:?}"))?;
        }
        Ok(Some(p))
    }

    /// Runner configuration.
    #[must_use]
    pub fn sim_config(&self) -> SimConfig {
        let d = SimConfig::default();
        // Validated in `parse`; a run of an unvalidated header boots the
        // defaults.
        let params = self.boot_params().ok().flatten();
        let [n, e, dn] = self.wind_ned_mps;
        SimConfig {
            duration_s: self.duration_s,
            seed: self.seed,
            initial_alt_m: self.initial_alt_m,
            rate_hz: self.rate_hz.unwrap_or(d.rate_hz),
            env: sim_physics::Environment {
                wind_ned_mps: V3::new(n, e, dn),
                ground_yaw_friction_nms: self.plant.and_then(|p| p.yaw_friction_nms),
                ..d.env
            },
            quad: {
                let mut q = match self.vehicle {
                    // A plane flies its own plant; the quad stays idle.
                    Vehicle::QuadX2kg | Vehicle::Plane | Vehicle::FlyingWing => {
                        sim_vehicles::QuadParams::quad_x_2kg()
                    }
                    Vehicle::QuadNano => sim_vehicles::QuadParams::quad_nano(),
                };
                if let Some(p) = self.plant {
                    if let Some(t) = p.thrust_scale {
                        q.thrust_scale[..4].copy_from_slice(&t);
                    }
                    if let Some([x, y, z]) = p.cg_offset_m {
                        q.cg_offset_m = V3::new(x, y, z);
                    }
                    if let Some(k) = p.yaw_per_thrust_m {
                        q.yaw_torque_per_thrust_m = k;
                    }
                    if let Some(t) = p.motor_tau_s {
                        q.motor_tau_s = t;
                    }
                    if let Some(k) = p.drag_ns_per_m {
                        q.drag_ns_per_m = k;
                    }
                }
                q
            },
            gust: self.gust.map_or(d.gust, |g| GustConfig {
                sigma_mps: g.sigma_mps,
                tau_s: g.tau_s,
            }),
            compliance: ComplianceConfig {
                remote_id_required: self.remote_id_required,
                ..self.geofence.map_or(d.compliance, |f| ComplianceConfig {
                    geofence: f.config(),
                    ..ComplianceConfig::sitl()
                })
            },
            params,
            floor_tilt_rad: self
                .plant
                .and_then(|p| p.floor_tilt_deg)
                .map_or([0.0; 2], |[r, p]| [r.to_radians(), p.to_radians()]),
            baro_wash: crate::BaroWash {
                pa_per_cmd: self.plant.and_then(|p| p.baro_wash_pa).unwrap_or(0.0),
                height_m: self.plant.and_then(|p| p.baro_wash_height_m).unwrap_or(0.5),
                tau_s: self.plant.and_then(|p| p.baro_wash_tau_s).unwrap_or(0.0),
            },
            imu_vibration: crate::ImuVibration {
                bias_mps2_per_cmd: self
                    .plant
                    .and_then(|p| p.accel_vib_bias_mps2)
                    .map_or(V3::ZERO, |[x, y, z]| V3::new(x, y, z)),
                noise_mps2_per_cmd: self
                    .plant
                    .and_then(|p| p.accel_vib_noise_mps2)
                    .unwrap_or(0.0),
            },
            plane: self.vehicle.plane(),
            held: self.vehicle.plane().is_some(),
            battery: self.battery.map(|b| sim_vehicles::battery::BatteryParams {
                cells: b.cells,
                charge: b.charge,
                capacity_ah: b.capacity_ah,
                ..sim_vehicles::battery::BatteryParams::lipo_4s_5ah()
            }),
            ..d
        }
    }
}
