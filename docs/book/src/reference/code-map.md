# Code map: where is it decided?

One row per question; each points to the file and the function that
decides it. A bare `lib.rs`, `supervise.rs`, `failsafe.rs`,
`rc.rs`, `commands.rs`, `mission.rs`, `arming.rs`, `gyro.rs` or `mixer.rs` is
that file in `crates/core-autopilot/src`, a `multirotor/...` path is under
it (`Autopilot` methods split by topic; `lib.rs` keeps the types, the
constants, `new` and `step`; the vehicle-independent part at the root, the
multirotor-only part in `multirotor/`, the `step()` contract tests in
`tests/`, one file per topic); "firmware" means `crates/firmware/src`. The order
of a step is on [Life of a control step](../architecture/control-step.md).

## Flight decisions (the core)

| Question | Where |
|---|---|
| May it arm, and why not? | arming.rs `arm_reject_reason` (order of checks), commands.rs `handle_command` arm `Command::Arm` (what arming resets: home, controllers, `landed`) |
| May it change to mode X? | commands.rs `handle_command`, one arm per `Command::SetMode(..)`; the last, `SetMode(SafetyOverride)`, refuses `ModeUnsupportedForVehicle` |
| Disarm in the air? | commands.rs `handle_command` (`NotLanded` for ground station and onboard sources), commands.rs `is_stop_command`, `Command::EmergencyStop` |
| RC loss, attitude loss, IMU loss, position loss | supervise.rs `supervise`, failsafe.rs `enter_failsafe`, rc.rs `rc_ok`, `attitude_ok`, lib.rs `imu_lost`, `IMU_LOSS_CUT_US`; estimator `imu_silent` |
| What the failsafe does after the hold | supervise.rs `supervise` (end of `FS_HOLD_T`: `can_return` -> `enter_return`, else stays in SafetyOverride), multirotor/control.rs `control` branch `SafetyOverride` |
| Geofence breach and restore | `crates/core-compliance` `Compliance::evaluate`, `classify`; failsafe.rs `supervise_fence`, `fence_input_from` |
| Fence limits on climb and speed | `Compliance::limit_climb`, `Compliance::limit_velocity_ne`, `Compliance::ceiling_m` |
| Remote ID required? | `ComplianceConfig::regulated` / `sitl` / `bench` (`crates/core-types/src/compliance.rs`); verdict in `Compliance::evaluate` |
| Is it on the ground? (landing, take-off) | multirotor/landed.rs `update_landed`, `manual_takeoff_landing`, constants (lib.rs) `LANDING_CONFIRM`, `TOUCHDOWN_RAMP_S`, `STILL_CLIMB_MPS`, `TAKEOFF_RISE_M` |
| Crash protection | multirotor/guards/mod.rs `supervise_tilt` (`CRASH_AIR`), `crash_guards` (after the control step); multirotor/guards/crash.rs `CrashGuards::step` (runaway take-off, `CRASH_GND`) |
| Disarm after idling | multirotor/guards/mod.rs `update_idle_disarm` (`DISARM_IDLE_T`; 1 s `FAILSAFE_DISARM_AFTER` in Return and SafetyOverride) |
| The plane (ADR-0052): airframe table, Manual, output check | `core-vehicle` `airframe.rs` (`AIRFRAMES`, `Airframe::effectiveness`); plane/mod.rs `plane_control` (called at step 7 instead of `control`), plane/mix.rs `mix`, plane/outputs.rs `plane_outputs_valid`, plane/params.rs (`FW_*`, `FRAME_CLASS`, `plane_selected`); firmware install.rs `vehicle_for` |
| The transmitter's switches | rc.rs `rc_switches`, `kill_switch_on`, `rc_channel_us`, rc.rs `mode_switch_position`; `params::mode_from_code` |
| Stick mapping and channel clashes | rc.rs `stick` (`RC_MAP_*`); `params::rc_channels_valid` |
| Hover thrust (learned in flight, PX4's estimator) | `multirotor/hover.rs`; multirotor/landed.rs `learn_hover` at the top of `control`; stored at disarm in arming.rs `store_hover` (`THR_HOVER`), saved by the board in `crates/firmware/src/params.rs` `gain_save_task` |
| Rate loop (PX4's PID) and the mixer normalisation | `core-control` `AttitudeController::update_rate`; mixer.rs `authority`, the maybe-landed rule in multirotor/control.rs `control`, multirotor/flight.rs `takeoff_ramp_limit` |
| Expo in Manual | rc.rs `expo` (`ACRO_EXPO`, `ACRO_EXPO_Y`), used in the Manual branch of multirotor/control.rs `control` |
| Bench limits | multirotor/motors.rs `bench_scale` (`BENCH_MOTOR_MAX`), `BENCH_ARM_LIMIT` check at the top of `step`; profile chosen in firmware `main` from `BENCH_PROFILE` |
| Attitude and rate control | `crates/core-control` `AttitudeController::update`, `update_rate` (PX4's rate PID, ADR-0030); setpoints in multirotor/flight.rs `stick_attitude_setpoint`, `position_attitude_setpoint` |
| Height and position loops | `ClimbRateController::update`, `HorizontalVelocityController::update`, `tilt_from_accel`, `tilt_compensate`; multirotor/flight.rs `althold_climb_setpoint` |
| Return phases | failsafe.rs `enter_return`, `advance_return` (`RtlPhase`) |
| Land ("land here") | commands.rs `handle_command` arm `Command::Land` / `SetMode(Land)`, failsafe.rs `enter_land`; flown by the `SafetyOverride \| Land` branch of multirotor/control.rs `control` |
| Mission items | `crates/core-mission` `Mission::replace`, `local_target`; mission.rs `start_mission`, `begin_item`, `advance_mission` |
| Motor commands from torque and thrust | `crates/core-allocation` `Mixer::new`, `Mixer::allocate` (ADR-0019, ADR-0030) |
| Frame geometry | `crates/core-vehicle` `Frame::geometry`; simulator copy `sim_vehicles::frames` |
| Which output drives which motor | `params::motor_outputs`, `params::motor_outputs_valid` (arm check), `default_out` |
| Battery monitor (voltage filter, cells, levels) | `crates/core-autopilot/src/battery.rs` (`Monitor`, `count_cells`); in `step` phase 3c, arming `BatteryLow`, action `supervise_battery`; board read `crates/firmware/src/battery.rs`, `crates/platform-embassy/src/f4/adc.rs`; sim pack `sim/vehicles/src/battery.rs` |
| Gyro calibration | gyro.rs `GyroCal` (`GYRO_CAL_*` in lib.rs), commands.rs `handle_command` `CalibrateGyro`, end in `step` phase 2; `Estimator::set_gyro_bias` |
| Accelerometer calibration | `crates/core-autopilot/src/accel_cal.rs` `AccelCal::add`, `side_of`, `result`; commands.rs `accel_cal_progress`; `Estimator::set_accel_cal` |
| Compass calibration | `crates/core-autopilot/src/mag_cal.rs` `MagCal::add`, `result`, `solve6`; commands.rs `mag_cal_progress`; `Estimator::set_mag_cal`; firmware `notices.rs` (`MAG_OCTANT`, `MAG_CAL`) |
| GNSS and compass drivers | `crates/drivers/src/gnss/ubx.rs` (`Driver`), `ubx_setup.rs` (`Setup`), `crates/drivers/src/mag/` (`probe`); firmware `gnss.rs`, `mag.rs` |
| Estimator start-up, flags, reset | `crates/core-estimator/src/` `init.rs` (`accumulate_init`, `try_finish_init`), `state_view.rs` (`flags`), `health.rs`, `update` in `lib.rs` |
| Parameter checks | `crates/params` `Table::set` (`check`); commands.rs `apply_params` |
| Time going backwards | lib.rs `step` phase 1 (`TimeRegression`, `handle_commands` with `clock_fault`) |

## Platform decisions (the firmware)

| Question | Where |
|---|---|
| What goes to the ESCs | firmware `motors.rs` `Motors::update`, `disarmed_action`; `oxi_drivers::esc::dshot::esc_frames` (the one host-tested decision); wire `platform_embassy::dshot` |
| Motor test limits | firmware `commands.rs` `motor_test`; `motors.rs` `start_test`, `stop_test`, `TEST_MAX_MS`, `TEST_NOT_BEFORE_MS` |
| Spin direction commands | `motors.rs` `follow` (`MOT_REV`), `DIRECTION_FRAMES` / `DIRECTION_PERIOD` |
| MAVLink command to core command | firmware `commands.rs` `core_command`; SITL `MavlinkBridge::handle` |
| What the board's `COMMAND_ACK` says | firmware `commands.rs` `handle_command`, `Done::after` / `Done::seen` (arm, disarm, mode: 20 ms later from the outputs) |
| Which commands the firmware handles itself | firmware `commands.rs` `handle_command` (Save, reboot, hang test, motor test, beep, ESC identify) |
| ESC identification session and its interlocks | firmware `escid.rs` `try_start`, `session`, `held` / `after_step` (pin handover in `TIM6_DAC`); `oxi_esc::Client` (protocol), `oxi_esc::ident` (decoding, line text); wire `platform_embassy::onewire` (TIM7 tick) |
| Parameter protocol | firmware `params.rs` `request_set`, `value`, `index_of`, `count`; SITL `mavlink_link.rs` |
| Parameter store and save across a reset | `crates/params` `Table::encode` / `load`; firmware `params.rs` `boot`, `save`, `store_fault`; `oxi_params::store` `select`, `save`, `Carry` (two slots, ADR-0034); `platform_embassy::param_flash` `request_save`, `commit_pending`, `open` |
| Boot faults that block arming | firmware `boot.rs` `platform_fault`, `boot_fault`, `targets/stm32/mod.rs` `check_firmware`; `params::store_fault`; text `platform_fault_text` |
| Reset cause | `platform_embassy::watchdog::take_reset_cause`, firmware `core_reset`; core `ResetCause::is_fault` |
| Watchdog | `platform_embassy::watchdog::Iwdg`; fed at the end of `TIM6_DAC` |
| Overrun handling | firmware `targets/stm32/mod.rs` `TIM6_DAC` (`OVERRUNS`, `SKIP_NEXT`) |
| IMU axes to body frame | `oxi_board::image::mount_rotation`, `platform_embassy::board::rotate` |
| Serial port roles | firmware `ports.rs` `assign`; `oxi_board::ports::check`, `Role::protocol` |
| Which STATUSTEXT and when | firmware `notices.rs` `scan` (queue), `take`, `reason`; rotation in `link.rs` `mavlink_link` |
| Heartbeat state | firmware `telemetry.rs` `heartbeat`, `FlightMode::code`; `boot_fault` (also arming, boot STATUSTEXT, LED) |
| LED pattern | firmware `led.rs` `pattern` |
| VTX power and channel | firmware `vtx.rs`; `oxi_drivers::vtx` (`Levels::pick`, `BANDS_MHZ`) |
| What the OSD draws and where | `oxi_osd::render::render` (elements, warning order in firmware `osd.rs` `snapshot`); positions `oxi_osd::settings` (`DEFS`, `pack`) |
| OSD chip life (probe, re-init, standard) | firmware `osd.rs` `task`, `start`; `oxi_drivers::osd::max7456` (`check`, `flush`) |
| OSD settings over MAVLink (component 157) and their storage | firmware `link/parameters.rs` `handle_params`, `send_param`; `osd.rs` `request_set`, `value`, `boot`, `encode`; `platform_embassy::param_flash` (`stored_osd`, written at `MAX_LEN`, read where the slot's trailer places it) |

## Formats and tools

| Question | Where |
|---|---|
| Log format, schema version | `crates/log/src/lib.rs` (`SCHEMA_VERSION`, frame kinds, `LogHeader`), `wire/` (every field and tag, one file per topic), `block.rs` (`BLOCK`), `store.rs` (flights on block storage) |
| What the board logs (`LOG_MODE`) | firmware `log.rs` `Feed::step`, `encoder`, `run` |
| Replay verdict | `tools/replay/src/lib.rs` `replay` (`DEFAULT_TOL`, `NotReplayable`) |
| Board file schema and lint | `crates/board/src/board.rs`, `lint.rs` `lint`; `tools/boardlint` |
| Board image format | `crates/board/src/image.rs` (`OXB1`, `VERSION`), `image/base.rs` (`BoardImage::decode`), `image/build.rs` (`build`) |
| Firmware stamp | `crates/board/src/fwstamp.rs` (`verify`); `tools/fwstamp` |
| Control-step code gate | `tools/hotpath` (one baseline per board, `tools/hotpath/baseline/<board>.txt`, ADR-0026, ADR-0049) |
| Control loop load (1 s average, arming overload rule) | `crates/board/src/load.rs` (`LoadWindow`, `OVERLOAD_PERCENT`); used in `TIM6_DAC`, `crates/firmware/src/targets/stm32/mod.rs` |
| Driver enums | `crates/drivers/manifest.toml`, `crates/drivers/build/gen.rs` |
| Parameter reference page | `tools/paramgen` |
| Scenario format | `sim/runner/src/scenario.rs` (`Scenario`, reading), `scenario_assert.rs` (`Check`, `EventName`, `ModeName`), `scenario_events.rs`, `scenario_header.rs` |
| CI gates | `tools/ci/gates.sh` ([CI gates](gates.md)) |
