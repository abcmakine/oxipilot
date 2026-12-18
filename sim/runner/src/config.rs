// SPDX-License-Identifier: BSD-3-Clause
//! The run configuration: vehicle, sensors, vibration, gusts.

use core_types::ComplianceConfig;
use sim_physics::{Environment, V3};
use sim_sensors::GeoOrigin;
use sim_vehicles::QuadParams;

/// Run configuration.
#[derive(Clone, Copy, Debug)]
pub struct SimConfig {
    /// Duration to simulate, s.
    pub duration_s: f32,
    /// Master seed: the sensor noises and the core RNG are derived from it.
    pub seed: u64,
    /// Initial height, m.
    pub initial_alt_m: f32,
    /// Control and physics rate, Hz.
    pub rate_hz: f32,
    /// Local NED origin.
    pub origin: GeoOrigin,
    /// Environment.
    pub env: Environment,
    /// Vehicle.
    pub quad: QuadParams,
    /// Wind gusts (on top of the mean wind `env.wind_ned_mps`).
    pub gust: GustConfig,
    /// Compliance configuration of the autopilot (geofence, Remote ID).
    pub compliance: ComplianceConfig,
    /// The autopilot's `GYRO_LPF_HZ` at boot; `None`: the default.
    pub gyro_lpf_hz: Option<f32>,
    /// The parameter table the autopilot boots with, as a board loads it
    /// from storage (a restart: the table of an earlier run); `None`: the
    /// defaults. `gyro_lpf_hz` applies on top.
    pub params: Option<core_autopilot::params::Params>,
    /// The battery pack and its voltage monitor (10 Hz samples to the
    /// core); `None` (default): no battery sensor, as on a board without
    /// one.
    pub battery: Option<sim_vehicles::battery::BatteryParams>,
    /// Slope of the floor the vehicle starts on, `[roll, pitch]` rad: the
    /// body starts with this attitude and the plant's ground holds it
    /// there until the thrust lifts it (the ground model has no tipping and
    /// no sliding). Level by default.
    pub floor_tilt_rad: [f32; 2],
    /// Propeller wash on the barometer near the ground; off by default.
    pub baro_wash: BaroWash,
    /// Motor vibration on the accelerometer; off by default.
    pub imu_vibration: ImuVibration,
    /// A plane plant in place of the quad (ADR-0052 FW4); `None`
    /// (default): the quad of `quad`.
    pub plane: Option<sim_vehicles::plane::PlaneParams>,
    /// The body starts held still at its initial height (a hand, a
    /// launcher) until [`Sim::launch`]; off by default.
    pub held: bool,
    /// Speed along the body's nose at the start, m/s (a plane thrown at
    /// once); 0 by default.
    pub initial_speed_mps: f32,
}

/// Motor vibration on the accelerometer (HL3): what a soft-mounted IMU on
/// brushed motors shows and an ideal one does not. Per unit mean motor
/// command (so nothing at rest, where a gyro and accelerometer calibration
/// or the estimator's start see none of it): a steady shift of the
/// specific force, body frame, m/s² (rectification: an asymmetric
/// vibration, a sensor nonlinearity, aliasing into the sampled band all
/// leave a mean that is not there at rest), and white noise of that 1σ,
/// m/s². Zero (default): off.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct ImuVibration {
    /// Specific-force shift per unit mean motor command, body FRD, m/s².
    pub bias_mps2_per_cmd: V3,
    /// Noise 1σ per unit mean motor command, m/s².
    pub noise_mps2_per_cmd: f32,
}

/// Propeller wash on the barometer near the ground (HL1): a static
/// pressure rise of `pa_per_cmd` × the mean motor command, full on the
/// floor and fading linearly to nothing at `height_m` above it. The
/// barometer then reads low, more so with more thrust. Fitted to one bench
/// observation only (Crazyflie 2.1+, 2026-11-19, weighted down on a desk,
/// ADR-0024 6.7): +2.5 Pa at idle (8 %), +10..14 Pa at 25..29 %, which a
/// line through zero at 44 Pa per unit command meets within about 1 Pa.
/// The height fade is not measured: 0.5 m is where PX4 and ArduPilot
/// expect ground effect on the barometer (`EKF2_GND_MAX_HGT`,
/// `GNDEFF_ALT`). Zero `pa_per_cmd` (default): off.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct BaroWash {
    /// Pressure rise on the floor per unit mean motor command, Pa.
    pub pa_per_cmd: f32,
    /// Height above the floor where the rise has faded to zero, m.
    pub height_m: f32,
    /// The wash follows the mean motor command with this time constant, s
    /// (HL3: the air in and around the board takes time to build up and
    /// to clear; 0: at once, HL1's model).
    pub tau_s: f32,
}

impl BaroWash {
    /// The pressure rise for a mean motor command `cmd` at `height_m`
    /// above the floor, Pa.
    #[must_use]
    pub fn rise_pa(&self, cmd: f32, height_m: f32) -> f32 {
        if self.pa_per_cmd <= 0.0 || self.height_m <= 0.0 || !cmd.is_finite() {
            return 0.0;
        }
        let fade = (1.0 - height_m.max(0.0) / self.height_m).max(0.0);
        self.pa_per_cmd * cmd.max(0.0) * fade
    }
}

/// Gust model: a first-order Gauss-Markov process per axis.
///
/// `x_{k+1} = a·x_k + σ·√(1−a²)·n_k`, `a = e^{−dt/τ}`: stationary standard
/// deviation `σ`, correlation time `τ`. The vertical axis uses half the horizontal σ.
/// It is seeded (derived from the run seed), hence deterministic.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct GustConfig {
    /// Horizontal gust standard deviation, m/s (0: no gusts).
    pub sigma_mps: f32,
    /// Correlation time, s.
    pub tau_s: f32,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            duration_s: 10.0,
            seed: 1,
            initial_alt_m: 0.0,
            rate_hz: 1000.0,
            origin: GeoOrigin::default(),
            env: Environment::default(),
            quad: QuadParams::quad_x_2kg(),
            gust: GustConfig::default(),
            compliance: ComplianceConfig::sitl(),
            gyro_lpf_hz: None,
            params: None,
            battery: None,
            floor_tilt_rad: [0.0; 2],
            baro_wash: BaroWash::default(),
            imu_vibration: ImuVibration::default(),
            plane: None,
            held: false,
            initial_speed_mps: 0.0,
        }
    }
}
