// SPDX-License-Identifier: BSD-3-Clause
//! The step's outputs: actuators, state, verdicts.

use super::codec::{DecodeError, Reader, Wire, Writer};
use core_types::{
    ActuatorSet, ComplianceVerdict, Outputs, SaturationFlags, State, StateFlags, Wrench,
};

wire_struct!(Wrench { force_n, torque_nm });
wire_struct!(SaturationFlags {
    roll,
    pitch,
    yaw,
    thrust_upper,
    thrust_lower
});
wire_struct!(ActuatorSet {
    motors,
    servos,
    motor_count,
    servo_count,
    saturation
});
wire_struct!(StateFlags {
    attitude_valid,
    horizontal_velocity_valid,
    horizontal_position_valid,
    vertical_valid,
    heading_valid,
    initialized
});
wire_struct!(State {
    t,
    pos_ned_m,
    vel_ned_mps,
    att,
    gyro_rps,
    gyro_bias_rps,
    accel_bias_mps2,
    wind_ned_mps,
    origin_lat_1e7,
    origin_lon_1e7,
    origin_alt_mm,
    flags
});
wire_struct!(ComplianceVerdict {
    t,
    geofence,
    remote_id,
    traffic_service,
    max_speed_mps,
    max_alt_m
});
#[cfg(not(feature = "nn"))]
wire_struct!(Outputs {
    actuators,
    state,
    mode,
    control_mode,
    demanded_wrench,
    compliance,
    events,
    step_duration,
    rate_sp_rps,
    height_m
});
// The ports' status is the record's optional tail (`crate::nn_tail`).
#[cfg(feature = "nn")]
wire_struct!(
    Outputs {
        actuators,
        state,
        mode,
        control_mode,
        demanded_wrench,
        compliance,
        events,
        step_duration,
        rate_sp_rps,
        height_m
    }..Outputs::default()
);
