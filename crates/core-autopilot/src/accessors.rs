// SPDX-License-Identifier: BSD-3-Clause
//! Read-only access to the autopilot state: configuration, mode, health,
//! the battery monitor, the estimator (telemetry, diagnostics, tests).

use super::*;

impl Autopilot {
    /// Initial configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.config
    }

    /// The normalised collective that holds the vehicle in a hover
    /// (`THR_HOVER`, 0.5 by default, learned in flight).
    #[must_use]
    pub const fn hover_thrust(&self) -> f32 {
        self.hover.get()
    }

    /// Current mode.
    #[must_use]
    pub const fn mode(&self) -> FlightMode {
        self.mode
    }

    /// Whether the IMU is lost: no usable sample for longer than the
    /// estimator integrates across (50 ms), as of the last step and its
    /// samples. `true` from the start until the first sample: health is
    /// evidence, not the absence of a fault. `Event::SensorTimeout` is
    /// raised once per loss: armed at 50 ms, disarmed at 1 s.
    #[must_use]
    pub const fn imu_lost(&self) -> bool {
        self.imu_lost
    }

    /// Number of accepted steps (that advanced time).
    #[must_use]
    pub const fn step_count(&self) -> u64 {
        self.steps
    }

    /// The battery monitor: filtered voltage, cells, level (telemetry).
    #[must_use]
    pub const fn battery(&self) -> &battery::Monitor {
        &self.battery
    }

    /// The estimator (read-only, for diagnostics and tests).
    #[must_use]
    pub const fn estimator(&self) -> &Estimator {
        &self.estimator
    }

    /// The attitude target of the last step's attitude loop; `None` when
    /// none ran (idle on the ground, rate-only control, disarmed). For
    /// diagnostics and the simulation's touchdown measurements (HL2).
    #[must_use]
    pub const fn attitude_setpoint(&self) -> Option<core_types::Quat> {
        self.att_ctrl.attitude_setpoint()
    }
}
