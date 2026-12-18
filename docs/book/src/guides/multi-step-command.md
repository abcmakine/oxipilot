# Add a core command that runs over many steps

One `step()` cannot wait, so a command that takes time (a calibration, a
take-off) only **starts** something; the core carries it across the
following steps and reports the end with an event. The two calibrations
are the worked examples: the gyro calibration (`GyroCal` in
`crates/core-autopilot/src/lib.rs`) and the six-side accelerometer
calibration (`AccelCal` in `crates/core-autopilot/src/accel_cal.rs`);
the compass calibration (`MagCal` in `mag_cal.rs`) follows the same
pattern with compass samples.
How they reach the core from the ground:
[Life of a ground-station command](../architecture/ground-command.md#gyro-calibration).

## The pattern

```text
 step k       Command::CalibrateX  -> handle_command: preconditions
                                      ok:  self.x_cal = Some(XCal::new(t))
                                      no:  CommandRejected { reason }
 step k+1..   phase 2 of step:        if let Some(c) = self.x_cal.as_mut() { c.add(...) }
              every exit condition:   armed? timed out? enough data?
 step k+n     end:                    self.x_cal = None; apply the result (or not);
                                      Event::XCalibration { ok }
```

Rules the two calibrations follow, and a new command should too:

1. **State is a field of `Autopilot`**, an `Option<...>` that is `Some`
   while it runs: no global, no allocation, `Copy` data (the whole
   `Autopilot` is `Clone` and two instances must run side by side).
2. **Preconditions refuse with a reason** in `handle_command`: both
   calibrations need `FlightMode::Disarmed` (`NotDisarmed`), refuse a
   second start (`AlreadyInState`), and the gyro calibration waits for the
   estimator's own start-up (`EstimatorNotReady`).
3. **Feed it in the step's phase order.** The calibrations take raw IMU
   samples in phase 2 (sensor health), only plausible ones, before the
   estimator runs; the estimator then uses the result from the same or
   the next step.
4. **Every way out ends it with exactly one event.** The gyro
   calibration ends after `GYRO_CAL_T` or at once when the vehicle arms;
   the accelerometer calibration ends with six sides, with an implausible
   result, when armed, or after `accel_cal::TIMEOUT` (60 s) without a new
   side. An arm in between must never leave a half result in effect.
5. **Time comes from `t`**, never from a counter of steps: the loop rate
   is a `Config` value and steps can be skipped after an overrun.
6. **Progress is an event too** when a person must act on it
   (`AccelCalSide { side, done }`: which side was measured, a bit per side
   so far).
7. **Decide where the result lives.**
   - Not stored: the gyro bias goes to `Estimator::set_gyro_bias` and is
     measured again at every boot.
   - Stored: the accelerometer result is written into the parameter table
     (`params::set_vec3` into `ACC_OFF_*`, `ACC_SCALE_*`), in effect at
     once, kept by the next Save. The core never writes flash; Save is the
     user's step.
8. **Replay reproduces it** without special code: the command and every
   sample are inputs in the log, and the result is computed again. Do not
   read anything that is not in `Inputs` or `Config`.

## Steps for a new one

1. A `Command` variant in `crates/core-types/src/command.rs` and its wire
   tag in `crates/log/src/wire/command.rs` (next free number, `SCHEMA_VERSION` up).
2. The result event(s) in `Event`, with severity, wire tags, scenario
   names and, if the pilot must see them, a notice
   ([Add an event or a reject reason](add-event-or-reason.md)).
3. The state type: a small struct with `new(t)` and `add(...)` returning
   what happened (as `accel_cal::Progress`: nothing, progress, finished,
   timed out), in its own module when it is more than a few lines.
4. `handle_command` arm with the preconditions; the per-step feed and the
   exit checks in `step`, next to the existing calibrations.
5. The MAVLink mapping: `core_command` in `crates/firmware/src/commands.rs`
   (exact parameter values) and `MavlinkBridge::handle` in
   `sim/runner/src/mavlink_link.rs` ([Add a MAVLink message or command](add-mavlink.md)).
6. Tests in the topic's `crates/core-autopilot/src/tests/<topic>.rs`
   (the calibrations' in `tests/calibration.rs`): it finishes with good
   data, it refuses each precondition, every exit raises exactly one end
   event and leaves nothing changed, and arming in the middle ends it.
7. The procedure for the user on the subsystem page
   ([Estimator](../subsystems/estimator.md) holds the calibrations).

## Gates that catch a miss

| Miss | Caught by |
|---|---|
| Wire tags, severity, scenario names | build (exhaustive matches) |
| An exit without an event, a result left after arming | only the behaviour tests of step 6 |
| Reading something outside `Inputs` | `forbidden` catches clocks, globals, allocation and `f64`; replay in `jsbsim` catches the rest when the flight uses it |
