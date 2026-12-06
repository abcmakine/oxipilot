// SPDX-License-Identifier: BSD-3-Clause
//! The neural-network door's core side (ADR-0054 sections 4 and 11),
//! independent of the vehicle class: the observation vector's signal
//! table and its one fill function, the accessor the platform publishes
//! from, and the `NN` parameters. The ports are a class's own
//! (`multirotor/nn/`). Only in a build with the `nn` feature.

pub mod observation;
pub mod params;
pub mod signals;

pub use crate::multirotor::nn::boot::{self, NnOff, NnPlatform, NnRunner, port_mode, port_name};
pub use crate::multirotor::nn::{Tally, port_len};

use core_types::nn::{NnSnapshot, snapshot_flags as f};

use crate::Autopilot;
use observation::ObsSource;

impl Autopilot {
    /// The observation vector of the last step (ADR-0054 section 4), for
    /// the platform to publish after `step`; `None` with `NN_ENABLE` 0
    /// (nothing is filled). A function of the state, so it is not logged:
    /// replay rebuilds it from the replayed steps.
    #[must_use]
    pub fn nn_snapshot(&self) -> Option<NnSnapshot> {
        if self.params.nn.enable != 1 {
            return None;
        }
        Some(observation::fill(&self.nn_source()))
    }

    fn nn_source(&self) -> ObsSource {
        let t = self.last_t.unwrap_or(core_types::Timestamp::ZERO);
        let st = self.estimator.state(t);
        let armed = self.mode.allows_armed();
        let imu = !self.imu_lost;
        let mut bits = 0;
        for (on, b) in [
            (armed, f::ARMED),
            (self.landed, f::LANDED),
            (self.fs_since.is_some(), f::FAILSAFE),
            (self.overloaded, f::OVERLOADED),
        ] {
            if on {
                bits |= b;
            }
        }
        let mut motors = [0.0; 8];
        for (m, a) in motors.iter_mut().zip(self.last_actuators.motors.iter()) {
            *m = *a;
        }
        let pos_known = self.nn.position_control && st.flags.horizontal_position_valid;
        #[allow(clippy::cast_possible_truncation, reason = "the step counter wraps")]
        let seq = self.steps as u32;
        ObsSource {
            seq,
            t_us: t.as_micros(),
            state_bits: bits,
            mode_code: self.mode.code(),
            att: st.flags.attitude_valid.then_some(st.att),
            rates_rps: imu.then_some(st.gyro_rps),
            rate_sp_rps: (armed && imu).then(|| self.att_ctrl.rate_setpoint_rps()),
            att_sp: self.att_ctrl.attitude_setpoint(),
            accel_mps2: imu.then_some(self.accel_mps2),
            pos_err_ne_m: pos_known.then(|| {
                [
                    self.pos_sp_ne[0] - st.pos_ned_m.x,
                    self.pos_sp_ne[1] - st.pos_ned_m.y,
                ]
            }),
            commands: armed.then_some((self.last_collective_sp, self.nn.last_torque)),
            motors,
            bat_v: self.battery.voltage_v(),
            bat_a: self.battery.current_a(),
            hover: Some(self.hover.get()),
        }
    }
}
