// SPDX-License-Identifier: BSD-3-Clause
//! The autopilot built from its configuration: every state at rest.

use super::*;

impl Autopilot {
    /// New instance. The initial mode is always [`FlightMode::Disarmed`].
    #[must_use]
    pub fn new(config: Config) -> Self {
        let fixed_wing = config.vehicle.plane().is_some();
        Self {
            mode: FlightMode::Disarmed,
            last_t: None,
            regressed_steps: 0,
            steps: 0,
            estimator: Estimator::new(EstimatorConfig {
                // PX4: drag fusion off unless the user sets its coefficient
                // (ADR-0030); not from a vehicle model. Never on a fixed
                // wing: its model (the specific force in the body plane is
                // rotor drag) is a multirotor's, and on a plane in flight
                // it read the cruise as braking (DL-new).
                drag_coeff_per_s: if fixed_wing {
                    0.0
                } else {
                    drag_coeff(&config.params)
                },
                // Until a GNSS position gives the world magnetic model's
                // (ADR-0041 decision 5: the saved value).
                mag_declination_rad: config.params.estimator.mag_decl_deg
                    * (core::f32::consts::PI / 180.0),
                fixed_wing,
                ..EstimatorConfig::multirotor_default()
            }),
            att_ctrl: AttitudeController::new(
                AttitudeGains {
                    filter_hz: config.params.rate.gyro_lpf_hz,
                    d_filter_hz: config.params.rate.gyro_dlpf_hz,
                    ..AttitudeGains::multirotor_default()
                },
                config.loop_rate_hz,
            ),
            climb_ctrl: ClimbRateController::multirotor_default(),
            mixer: vehicle_mixer(&config.vehicle),
            unit: unit_vehicle(&config.vehicle),
            authority: authority(&Mixer::new(&unit_vehicle(&config.vehicle).effectiveness())),
            last_unallocated: Vec3::ZERO,
            last_collective: 0.0,
            last_collective_sp: 0.0,
            last_actuators: config.vehicle.safe_state(),
            #[cfg(feature = "plane")]
            plane: plane::PlaneState::new(),
            last_sat: SaturationFlags::default(),
            rc: None,
            rc_t: None,
            rc_lost: false,
            rc_fresh: false,
            rc_used: true,
            gcs_t: None,
            gcs_lost: false,
            takeoff_pending: false,
            yaw_sp: 0.0,
            landed: true,
            fs_since: None,
            fs_prior: FlightMode::Disarmed,
            fs_hold: false,
            landing_since: None,
            touchdown: 1.0,
            blind: None,
            last_height_m: None,
            stick_landing: false,
            near_ground: false,
            accel_clip_t: None,
            imu_ground: ground::GroundCue::new(),
            motion: liftoff::MotionCue::new(),
            imu_probe: false,
            landed_by_imu: false,
            low_thrust_s: 0.0,
            manual_low_s: 0.0,
            below_arming: false,
            switches: rc::Switches::new(),
            mode_pos: None,
            hover: hover::HoverThrust::new(stored_hover(&config.params)),
            hover_learned_s: 0.0,
            accel_z_mps2: f32::NAN,
            accel_mps2: Vec3::new(f32::NAN, f32::NAN, f32::NAN),
            takeoff_ramp: None,
            liftoff_since: None,
            ground_range: None,
            in_air: false,
            imu_lost: true,
            imu_reported: false,
            imu_future_said: false,
            first_t: None,
            imu_id: core_types::SensorId(0),
            gyro_cal: None,
            accel_cal: None,
            mag_cal: None,
            landed_alt_m: 0.0,
            idle_since: None,
            armed_at: None,
            hop: None,
            tilt_since: None,
            crash: multirotor::guards::crash::CrashGuards::new(),
            alt_sp: 0.0,
            vel_ctrl: HorizontalVelocityController::multirotor_default(),
            stick_acc: StickAccelerationXy::new(),
            pos_sp_ne: [0.0; 2],
            tilt_sat: false,
            nav: navigator::Navigator::new(multirotor::navigation::NAV_PROFILE),
            compliance: Compliance::new(config.compliance),
            params: config.params,
            mission: Mission::new(),
            fence_plan: core_compliance::FencePlan::new(),
            fence_step: StepResult::default(),
            fence_input: FenceInput::default(),
            fence_forced: false,
            brake_to_stop: false,
            mis_speed_lim_mps: 0.0,
            level_landing: false,
            outputs_held: false,
            overloaded: false,
            esc_rpm_ok_t: None,
            battery: battery::Monitor::new(),
            bat_handled: false,
            bat_emerg_handled: false,
            bat_forced: false,
            #[cfg(feature = "nn")]
            nn: multirotor::nn::Nn::new(),
            config,
        }
    }
}
