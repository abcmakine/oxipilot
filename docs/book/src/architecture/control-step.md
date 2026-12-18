# Life of a control step

Read this page first. It follows one control step from the timer that
starts it to the motors, the telemetry and the flight log, on the board
and in the simulator. Every name below is a real function, constant or
topic; the [code map](../reference/code-map.md) lists them by question.

The rule behind all of it: `Autopilot::step(t, &Inputs) -> Outputs`
(`crates/core-autopilot/src/lib.rs`) is the only entry into the core. It
reads no clock, does no I/O and allocates nothing. Whoever calls it owns
time, sensors and actuators ([Layers and the core contract](overview.md)).

![One control step on the board: sources, Inputs, the phases of
Autopilot::step, Outputs and what reads them](../diagrams/control-step.svg)

The diagram is the board's step, left to right. The TIM6 interrupt reads
the clock once (the red box: the only place time enters), reads the IMU
itself, and takes from each bus topic only a sample newer than the one it
handed over last step. Those become one `Inputs`. `Autopilot::step` runs
its phases in a fixed order: time check, sensor health and calibrations,
the InEKF, the compliance verdict, RC, parameters and commands,
supervision (failsafe), then the control chain of ADR-0030 (outer loop for
height and position, attitude P, PX4's rate PID) and the mixer of
ADR-0019. What comes out drives the motors, the flight log, the
STATUSTEXT notices and the output topics, and only then is the watchdog
fed.

*Text version:* t = now - t0 (once) -> IMU read + newest BARO, rc::FRAME,
gnss::FIX, mag::SAMPLE, battery::SAMPLE, bdshot::SAMPLE, COMMANDS,
params::CHANGES, flags -> Inputs -> step: 1 time, 2 sensors, 3 InEKF, 3b
compliance, 4-5 RC/params/commands, 6 supervise, 7 outer loop -> attitude
P -> rate PID -> Mixer::allocate -> Outputs -> Motors::update,
log::Feed::step, notices::scan, OUTPUTS/EVENT_OUTPUTS, params::TABLE,
wdg.feed().

## On the board: one TIM6 interrupt

```text
 TIM6 update, loop_hz (1 kHz default), priority 0x10          (crates/firmware/src/targets/stm32/mod.rs, TIM6_DAC)
 |
 |  HANG_TEST set?  -> spin forever (bench watchdog test)
 |  SKIP_NEXT set?  -> return (this period was given to I/O after an overrun)
 |
 |  t = embassy_time::Instant::now() - t0_us            (the only clock read)
 |
 |  IMU    imu.read(t) over SPI  -> platform_embassy::board::rotate (chip -> FRD)
 |  baro   BARO topic, newest sample if new           <- baro_task (I/O, every 31 ms)
 |  params params::CHANGES, up to 4, stamped t        <- PARAM_SET   (mavlink_link)
 |  cmds   COMMANDS, up to 4 per step, stamped t      <- COMMAND_LONG (mavlink_link)
 |  bat    battery::SAMPLE, newest if new, stamped t  <- battery task (ADC) or syslink
 |  rc     rc::FRAME, newest frame if new, stamped t  <- rc::task (CRSF, DMA), links
 |  gnss   gnss::FIX, newest if new                   <- gnss task
 |  mag    mag::SAMPLE, newest if new                 <- mag task
 |  rpm    bdshot::SAMPLE, newest if new, stamped t   <- bdshot task (MOT_BIDIR 1)
 |  flags  GCS_HEARTBEATS changed, escid::held || power_hold, load window
 |              |
 |              v
 |        Inputs { imu, baro, esc_rpm, battery, gnss, mag, rc, params,
 |                 commands, motor_outputs_held, system_overloaded,
 |                 gcs_heartbeat, ..empty }
 |              |
 |              v
 |   o = Autopilot::step(t, &inputs)                  (the core, see below)
 |              |
 |              +--> log::Feed::step(t, &inputs, &o)  -> RING / StepQueue -> encoder, writer
 |              +--> notices::scan(&o)                -> STATUSTEXT at once (mavlink_link)
 |              +--> escid::after_step(armed)         ESC link session owns the pins? (ADR-0018)
 |              +--> Motors::update(&o, ...)          -> esc_frames -> DShot on the pins (not while it does)
 |              +--> OUTPUTS.publish(o)               -> heartbeat, ATTITUDE, LED, VTX, log
 |              +--> params::TABLE.publish            (after a change, else every 250 steps)
 |              +--> wdg.feed()                       (IWDG, 50 ms nominal)
 |
 |  step time from the DWT cycle counter -> LOOP_LAST_US, LOOP_MAX_US,
 |  BARO_STEP_MAX_US / PLAIN_STEP_MAX_US
 |  TIM6 update flag already set again? -> OVERRUNS += 1, SKIP_NEXT = true
 v
```

Details that matter when you change this path:

- **Who owns the state.** `CTRL` (an `IsrCell` around `Ctrl`) holds the
  `Autopilot`, the IMU driver, the watchdog, the motors, the log feed and
  the two subscribers. `main` writes it once before `start_loop_timer`;
  from then on only `TIM6_DAC` touches it, so there is no critical
  section around `step` ([Timing](timing.md)).
- **Time.** `t0_us` is taken when `Ctrl` is built; every input of the
  step carries the same `t`. The barometer sample keeps the time its task
  stamped (`Timestamp` from the same `t0_us`).
- **Only new data enters.** Every topic input (baro, RC, battery, GNSS,
  compass, ESC rpm) is compared with the `published()` count already
  handed over (`baro_seen`, `rc_seen`, `battery_seen`, ...); a
  step without a new frame passes `None`, which the core reads as "no
  frame this step", not as a lost link.
- **Commands per step.** The firmware drains up to the core's
  `MAX_COMMANDS_PER_STEP` (4) commands per step (its local array is sized
  by that constant); a command is a few comparisons in `handle_command`,
  so there is no timing reason to take fewer. Anything left waits in the
  `COMMANDS` topic for the next step; the topic holds 4 and drops the
  oldest when full.
- **What runs after `step`** never changes the core's decision: the log
  copies, `notices::scan` queues the step's arm refusals, refused
  commands, mode changes and calibration events (8 deep, oldest dropped),
  `motors.rs` turns
  `Outputs::actuators` into DShot frames (the core's command is the only
  throttle source; see [Drivers](../subsystems/drivers.md#esc-output-dshot)).
- **The watchdog** is fed only after a completed step. A step that never
  returns resets the board ([Firmware boot](../subsystems/firmware-boot.md#watchdog)).

## Inside `Autopilot::step`

The phases are numbered in the source the same way. Each one is a method
of `Autopilot` unless a crate is named.

```text
 Outputs::safe(t)                       motors at zero, mode Disarmed, no events
   |
 1 time        t < last_t ?  -> TimeRegression; reject_params; handle_commands(clock_fault)
   |                            actuators held (armed) or safe; return
   |           the TIME_REANCHOR_STEPS-th (20) such step in a row: TimeRegression,
   |                            kept times after t pulled back to t (the estimator,
   |                            compliance and plane timers too, DL471), step accepted
   |                            (a forward jump of the clock: clock.rs)
   |           bench profile armed for BENCH_ARM_LIMIT -> set_mode(Disarmed)
 2 sensors     each IMU sample: plausible -> imu_ok_t, GyroCal::add, AccelCal::add
   |                            (accel_cal_progress); else SensorRejected
   |           gyro calibration window over (or armed) -> set_gyro_bias, GyroCalibration
   |           armed during compass calibration -> MagCalibration { Cancelled };
   |           each compass sample: MagCal::add (mag_cal_progress)
   |           Estimator::set_mag_cal(MAG_OFF_*, MAG_SCALE_*)
   |           armed during accel calibration -> AccelCalibration { ok: false }
   |           Estimator::set_accel_cal(ACC_OFF_*, ACC_SCALE_*)
 3 estimate    Estimator::set_ground_hint; Estimator::update -> EstimatorDiverged { reason, count },
   |           PositionReset, HeadingReset, CompassInconsistent; out.state = Estimator::state(t)
 3b comply     fence_input_from; Compliance::evaluate -> out.compliance; RemoteIdFailed
 4 rc          keep the newest RcInput and its time
 5 inputs      apply_params; upload_mission; handle_commands; rc_switches (fresh frame only)
 6 supervise   RC loss/restore, failsafe hold, attitude/gyro/position loss, home, fence
 6b nn ports   (feature `nn`, NN_ENABLE 1) Inputs::nn_result -> each port -> out.nn
 7 control     rate gains, hover thrust, mode branch, landing, idle disarm,
   |           rate PID, touchdown ramp, Mixer::allocate, bench_scale, sanitize
   v
 out.mode = self.mode; return out
```

### 1. Time

A time earlier than the previous step is a clock fault: the state does
not advance, every parameter change of the step is refused
(`reject_params`, `ParamRejected`), and `handle_commands` with
`clock_fault = true` runs only the stop commands (`Disarm`,
`SetMode(Disarmed)`, `EmergencyStop`, see `is_stop_command`); every other
command is refused with `ClockFault`. Armed, the actuators keep the last
command for that step instead of cutting the motors.

Otherwise `last_t` and the step count advance, and the bench profile's
time limit is applied ([bench profile](../subsystems/compliance.md#bench-profile)).

### 2. Sensor health and calibrations

Each IMU sample is checked with `ImuSample::is_plausible`. A plausible
one updates `imu_ok_t` (the gyro health that Manual mode needs) and feeds
a running gyro or accelerometer calibration with the **raw** reading; an
implausible one raises `SensorRejected` and never reaches the
estimator. The calibrations are the multi-step commands of
[this guide](../guides/multi-step-command.md).

The accelerometer calibration parameters are handed to the estimator on
every step, so a change (by a parameter set or by a finished
calibration) is in effect from the next sample.

### 3. Estimation

`Estimator::update` (`crates/core-estimator/src/lib.rs`; the sensor
fusions in `fusion.rs`) runs, in order:
the IMU propagation for every sample (`on_imu` -> `nav::propagate`, the
covariance every `cov_every_n_imu` samples in `flush_cov`), then the
magnetometer, barometer and GNSS fusions, the pseudo-measurements
(`fuse_pseudo`), and a health check that resets a diverged filter. The
ground hint (`set_ground_hint`) allows the zero-velocity pseudo
measurement only while disarmed or landed. See
[Estimator](../subsystems/estimator.md).

### 3b. Compliance

`Compliance::evaluate` (`crates/core-compliance`) takes where the vehicle
is relative to home and the Remote ID report, and gives this step's
verdict before any command is looked at, so an arm in this step sees the
current fence. See [Compliance](../subsystems/compliance.md).

### 4-5. RC, parameters, mission, commands, switches

The order is deliberate: RC first, so an arm in this step sees the
current throttle; parameters before commands, so a command sees the new
values.

- `apply_params`: at most `MAX_PARAM_UPDATES_PER_STEP` (4) changes; each
  goes through `Table::set` on the core's `Params` (name, exact type, finite, range,
  disarmed-only) and a refusal is `ParamRejected`.
- `upload_mission`: replaces the stored mission atomically
  (`MissionAccepted` / `MissionRejected`).
- `handle_commands` -> `handle_command` for each `StampedCommand`; more
  than 4 in one step gives one extra `CommandRejected { OutOfRange }`.
- `rc_switches`: the kill, arm, Return and mode switches, only on a step
  with a fresh RC frame; they act by calling `handle_command` with
  `CommandSource::Rc`, so a switch gets exactly the checks a ground
  station command gets ([Modes](../subsystems/modes-and-failsafe.md#from-the-transmitter-adr-0015)).

### 6. Supervision

`supervise` runs only while armed: RC loss and restore, the end of the
failsafe hold (`FS_HOLD_T`), loss of attitude, loss of the gyro in
Manual, home capture on the ground, loss of position in Return, Mission
and PositionHold, loss of the vertical estimate in AltHold, and the
geofence (`supervise_fence`). Every transition goes through `set_mode`,
which raises `ModeChanged`.

### 6b. Neural-network ports (feature `nn`)

Only in a build with `core-autopilot`'s `nn` feature (no board image
today: without it this phase, `Inputs::nn_result` and `Outputs::nn` do
not exist and the step's code is unchanged), and at run time only with
`NN_ENABLE` 1. Each port (`multirotor/nn/`) takes this step's result if
it is its own, checks it (model hash, length, age, finite, ood), and
computes its term (clamp, slew, blend, decay, latch); its status goes in
`out.nn`. Phase 7 then adds each acting term at one line of the loop it
acts on, before the allocator. After phase 7 the step keeps the torque
and control mode the observation vector needs;
`Autopilot::nn_snapshot()` builds the vector on demand. See
[Connect a neural network](../guides/add-neural-network.md).

### 7. Control and allocation

`control` first sets the rate gains from the parameters, passes the
mixer's unallocated demand back to the rate loop, updates the hover thrust
estimate (`learn_hover`) and freezes the rate integrators while the vehicle
is maybe landed (ADR-0030), then takes one branch per mode:

| Mode | Setpoint | Thrust | Landing input |
|---|---|---|---|
| Manual | body rates from the sticks with `expo` (`AttitudeController::update_rate`) | stick, no tilt compensation | `manual_takeoff_landing` |
| Stabilize | `stick_attitude_setpoint`; `yaw_rate_only` (always in Stabilize and AltHold, DL70): `yaw_sp` follows the measured heading and `AttitudeController::update_yaw_rate` takes the yaw rate from the stick alone | stick, `tilt_compensate` | `manual_takeoff_landing` |
| AltHold | `stick_attitude_setpoint`, yaw as Stabilize | `althold_climb_setpoint` -> `ClimbRateController` | climb setpoint sign |
| PositionHold | `position_attitude_setpoint` (sticks) | as AltHold | climb setpoint sign |
| Return | `advance_return`, `position_attitude_setpoint` | to `rtl_alt_m`, then `land_descent_mps` | descending phase |
| Mission | `advance_mission`, `position_attitude_setpoint` | to the item's height | a Land item |
| SafetyOverride | level or hold position; rate damping without attitude | hold, then `land_descent_mps`; 90 % hover without height | after the hold, with a height estimate |
| Land | the SafetyOverride branch: hold position, else level; the sticks nudge it while RC is there | `land_descent_mps` (no hold) | always (it needs a height estimate) |
| Disarmed | - | - | the safe output, controllers reset |

Each armed branch calls `update_landed` and `update_idle_disarm`. After
the branch: a suspected touchdown scales the automatic thrust down
(`touchdown`), `Mixer::allocate` (`crates/core-allocation`, the
mixer built in `Autopilot::new`, ADR-0019) turns collective thrust and
normalised torque into motor commands with the saturation order roll/pitch,
collective, yaw and the airmode of `AIRMODE` (`ActuatorSaturated`
when torque saturates), the bench profile squeezes them (`bench_scale`), and
`ActuatorSet::sanitize` removes every non-finite value. See
[Control](../subsystems/control.md) and
[landing detection](../subsystems/modes-and-failsafe.md#landing-detection).

### What comes out

`Outputs` carries the actuator commands, the estimate (`State`), the
mode, the control layer actually in use (`ControlMode`), the demanded
wrench, the compliance verdict and up to `MAX_EVENTS_PER_STEP` (8)
events. A ninth event is not dropped silently: `EventQueue::dropped`
counts it, and the scenario check `dropped_events` can assert on it.
`step_duration` stays `None`: the core cannot measure itself without a
clock.

## In the simulator: one `Sim::step`

`sim/runner/src/sim.rs` runs the same core in lockstep with a physics
model, as fast as the host allows:

```text
 Sim::step
   t_us = k * period_us                      (time is a counter, not a clock)
   gust (Gauss-Markov, seeded)  -> wind
   SensorSuite::sample(t_us, body, env)      (sim-sensors, seeded noise)
     -> to_imu / to_baro / to_gnss / to_mag  (sim types -> core types)
   RC frame every 20 ms when set_rc gave sticks
   pending commands, parameters, mission     (send_command, set_param, upload_mission)
   -> Inputs { imu, baro, gnss, mag, rc, commands, params, remote_id, mission }
   core hung (hang_core)?  -> hold last outputs; virtual watchdog may restart the core
   else o = Autopilot::step(t, &inputs); watchdog.feed; log (BlockWriter) if set
   motor commands -> QuadX::update -> sim_physics::step
   -> StepRecord { truth, imu, outputs, touchdown }
```

The simulator gives the core only the frame (`MultirotorParams::reference_on`),
not the simulated vehicle's mass or motors, exactly as the firmware does.
`mavlink_link` (UDP to a ground station) and `external`
(`oxi-simlink`, JSBSim) wrap the same `step`. `replay` rebuilds the core
from a log header and feeds it the logged `Inputs`; see
[Input-complete log and replay](../subsystems/log-and-replay.md).

## After the step: who reads `Outputs`

| Reader | Context | What it takes |
|---|---|---|
| `motors::Motors::update` | control interrupt | `actuators.motors`, armed flag |
| `log::Feed::step` | control interrupt | inputs and outputs (copied, encoded later) |
| `notices::scan` | control interrupt | arm refusals, refused commands, mode changes, calibration events (queued for `mavlink_link`) |
| `mavlink_link` | I/O executor, ~25 Hz | `OUTPUTS.latest()`: ATTITUDE, HEARTBEAT mode and armed flag |
| `led::task` | I/O executor | mode for the LED pattern |
| `vtx::task` | I/O executor | armed flag (power and pit mode) |
| `log::run` (normal mode) | thread mode | outputs at 25 Hz |

## Around the step: tasks and topics

![Tasks, the control interrupt and bus topics on the F405, from
crates/firmware/tasks.toml](../diagrams/tasks-topics.svg)

The step does not talk to the I/O tasks directly: everything goes through
`oxi-bus` topics, declared with their publishers and readers in the task
manifest `crates/firmware/tasks.toml` (ADR-0031). On the F405 there are
three execution contexts on one core: the control interrupt (TIM6, the
`[control]` entry of the manifest), the I/O interrupt executor with
sixteen tasks (its root is `mavlink_usb`), and the thread-mode executor
with the log writer alone. The table lists the sixteen topics: the
control interrupt publishes three (blue rows), reads eight (amber rows),
and five pass between I/O tasks only. Today every topic is the `Local`
lane: one core, one image, the MCU file's default placement. How the
bus and the placement work in detail: [Timing](timing.md#the-bus-between-tasks).

*Text version:* control publishes outputs (read by log_encoder,
hover_save, led, osd, vtx, links), event_outputs (log_encoder),
params_table (hover_save, battery, osd, vtx, mag, links). Control reads
commands and param_changes (from the links), rc_frame (rc, links), baro
(baro), battery (battery, syslink), gnss_fix (gnss), mag (mag), esc_rpm
(bdshot). I/O only: gnss_raw and gnss_status (gnss), rc_device (rc),
vtx_status (vtx) to the links; osd_table (links) to osd and the links.
"links" are `mavlink_usb` and `radio_link`.

The ground-station side of this loop is the next page:
[Life of a ground-station command](ground-command.md).
